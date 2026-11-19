#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_random.h"
#include "esp_timer.h"

/* Independent neck random business; proven V6 GPIO/PWM setup retained.
 * Old source: D:/xiaoquan-master/components/qmsd_motor/
 *   qmsd_motor_expression.c: yaw950..1750, pitch1450..1750.
 *   include/qmsd_motor.h: boot1350/1650.
 * The old direction-specific yaw return1270 is NOT used as a second center.
 * Old single-axis limits are reference values, not verified combined clearance.
 * Key GPIO12 active HIGH: hold3s to run; release to arm hold5s shutdown.
 * Shutdown commands center, waits1500ms, stops PWM and servo supply.
 * Logical standby keeps GPIO21 HIGH so S3 can detect the next press.
 */
#define NECK_RANDOM_MODE 1
#define KEY_POWER_MODE 1
#define BOARD_POWER_WAKEUP_PIN 12
#define POWER_ON_HOLD_MS 3000
#define POWER_OFF_HOLD_MS 5000
#define KEY_RELEASE_MS 30
#define HOME_SETTLE_MS 1500
#define SERVO_COUNT 2
#define BOARD_POWER_EN_PIN 21
#define BOARD_POWER_PWM_PIN 11
#define YAW_CENTER_US 1350
#define PITCH_CENTER_US 1650
#define YAW_OLD_MIN_US 950
#define YAW_OLD_MAX_US 1750
#define PITCH_OLD_MIN_US 1450
#define PITCH_OLD_MAX_US 1750
#define LIMIT_MARGIN_US 20
#define YAW_MIN_US (YAW_OLD_MIN_US + LIMIT_MARGIN_US)
#define YAW_MAX_US (YAW_OLD_MAX_US - LIMIT_MARGIN_US)
#define PITCH_MIN_US (PITCH_OLD_MIN_US + LIMIT_MARGIN_US)
#define PITCH_MAX_US (PITCH_OLD_MAX_US - LIMIT_MARGIN_US)
#define YAW_SPEED_US_S 220
#define PITCH_SPEED_US_S 90
#define UPDATE_MS 20
#define PWM_HZ 50
#define PWM_BITS 14
/* Action amplitudes are per-side permille of the existing safe envelope. */
#define STROKE_AMP_MIN 550
#define STROKE_AMP_MAX 780
#define ACCENT_MIN 0
#define ACCENT_MAX 120
#define LONG_HOLD_AMP 700
#define TEMPO_MIN_PCT 80
#define TEMPO_MAX_PCT 100
#define MOVE_MIN_MS 1100
_Static_assert(STROKE_AMP_MAX+ACCENT_MAX<=900,"stroke headroom");
static const char *TAG="NECK_SMOOTH_TRIAL";
static const gpio_num_t servo_pins[SERVO_COUNT]={13,14};
static const ledc_channel_t servo_channels[SERVO_COUNT]={LEDC_CHANNEL_0,LEDC_CHANNEL_1};
typedef struct { int yaw; int pitch; } position_t;
static uint32_t random_state;

/* xorshift32; seeded once from hardware RNG, not cryptographic. */
static uint32_t random_next(void) {
    uint32_t x=random_state;
    x^=x<<13; x^=x>>17; x^=x<<5;
    random_state=x;
    return x;
}
static uint32_t random_range(uint32_t lo,uint32_t hi) {
    uint32_t n=hi-lo+1;
    uint32_t threshold=(uint32_t)(-n)%n;
    uint32_t x;
    do { x=random_next(); } while(x<threshold);
    return lo+x%n;
}
static int clamp(int x,int lo,int hi) { return x<lo?lo:x>hi?hi:x; }
static int yaw_span(int offset) {
    return offset<0?YAW_CENTER_US-YAW_MIN_US:YAW_MAX_US-YAW_CENTER_US;
}
static int pitch_span(int offset) {
    return offset<0?PITCH_CENTER_US-PITCH_MIN_US:PITCH_MAX_US-PITCH_CENTER_US;
}
/* Convex diamond: |yaw|/side_span + |pitch|/side_span <= 1.
 * Applies to BOTH targets and every intermediate output. It shrinks the
 * rectangle corners, but is NOT a substitute for mechanical calibration. */
static position_t constrain(position_t p) {
    p.yaw=clamp(p.yaw,YAW_MIN_US,YAW_MAX_US);
    p.pitch=clamp(p.pitch,PITCH_MIN_US,PITCH_MAX_US);
    int y=p.yaw-YAW_CENTER_US, t=p.pitch-PITCH_CENTER_US;
    float load=(float)abs(y)/yaw_span(y)+(float)abs(t)/pitch_span(t);
    if(load>1.0f) {
        p.yaw=YAW_CENTER_US+(int)(y/load);
        p.pitch=PITCH_CENTER_US+(int)(t/load);
    }
    return p;
}
static uint32_t duty_for(int pulse_us) {
    return ((uint32_t)pulse_us*(1U<<PWM_BITS)+10000U)/20000U;
}
static void output(position_t p,int report) {
    p=constrain(p);
    int pulses[2]={p.yaw,p.pitch};
    for(int i=0;i<SERVO_COUNT;i++) {
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE,servo_channels[i],duty_for(pulses[i])));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE,servo_channels[i]));
        if(report) {
            ESP_LOGI(TAG,"GPIO%d pulse_us=%d duty_set=%lu duty_read=%lu hz=%lu",
                servo_pins[i],pulses[i],(unsigned long)duty_for(pulses[i]),
                (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE,servo_channels[i]),
                (unsigned long)ledc_get_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0));
        }
    }
}
static position_t random_target(position_t current,unsigned *hold_ms) {
    /* Give each stroke one intent and a small answering motion on the other axis. */
    const bool yaw_leads=random_range(0,3)!=0;
    const int offset=yaw_leads?current.yaw-YAW_CENTER_US:current.pitch-PITCH_CENTER_US;
    const int span=yaw_leads?yaw_span(offset):pitch_span(offset);
    /* From a reached extreme of the leading axis, sweep through center to the other side. */
    const int sign=abs(offset)*2>=span?(offset<0?1:-1):(random_range(0,1)?1:-1);
    const int amp=random_range(STROKE_AMP_MIN,STROKE_AMP_MAX);
    const int accent_sign=random_range(0,1)?1:-1;
    const int accent=random_range(ACCENT_MIN,ACCENT_MAX);
    position_t p={YAW_CENTER_US,PITCH_CENTER_US};
    if(yaw_leads) {
        p.yaw+=sign*yaw_span(sign)*amp/1000;
        p.pitch+=accent_sign*pitch_span(accent_sign)*accent/1000;
    } else {
        p.pitch+=sign*pitch_span(sign)*amp/1000;
        p.yaw+=accent_sign*yaw_span(accent_sign)*accent/1000;
    }
    /* Long dwell is a rare accent, not a rule tied to the mechanical end stop. */
    if(amp>=LONG_HOLD_AMP && random_range(0,3)==0) *hold_ms=random_range(450,900);
    else *hold_ms=random_range(0,1)?random_range(80,180):0;
    return constrain(p);
}
/* All motion writes and key servicing run in the same FreeRTOS main task. */
static bool shutdown_armed;
static int64_t released_since=-1;
static int64_t off_pressed_since=-1;
static bool stop_requested(void) {
    int64_t now=esp_timer_get_time();
    bool pressed=gpio_get_level(BOARD_POWER_WAKEUP_PIN)!=0;
    if(!shutdown_armed) {
        if(!pressed) {
            if(released_since<0) released_since=now;
            if(now-released_since>=KEY_RELEASE_MS*1000LL) {
                shutdown_armed=true;
                ESP_LOGI(TAG,"KEY release confirmed; hold5s shutdown armed");
            }
        } else released_since=-1;
        return false;
    }
    if(!pressed) { off_pressed_since=-1; return false; }
    if(off_pressed_since<0) off_pressed_since=now;
    return now-off_pressed_since>=POWER_OFF_HOLD_MS*1000LL;
}
static bool run_wait(unsigned ms) {
    int64_t end=esp_timer_get_time()+ms*1000LL;
    for(;;) {
        if(stop_requested()) return false;
        if(esp_timer_get_time()>=end) return true;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
static void wait_for_start(void) {
    ESP_LOGI(TAG,"STANDBY: GPIO11=0 PWM OFF; GPIO21 held HIGH; hold GPIO12 for3s");
    int64_t pressed_since=-1,next_log=0;
    int last=-1;
    for(;;) {
        int64_t now=esp_timer_get_time();
        int key=gpio_get_level(BOARD_POWER_WAKEUP_PIN);
        if(key) { if(pressed_since<0) pressed_since=now; }
        else pressed_since=-1;
        if(key!=last || now>=next_log) {
            ESP_LOGI(TAG,"KEY standby GPIO12=%d held_ms=%lld",key,
                (long long)(pressed_since<0?0:(now-pressed_since)/1000));
            last=key; next_log=now+1000000;
        }
        if(key && now-pressed_since>=POWER_ON_HOLD_MS*1000LL) {
            shutdown_armed=false; released_since=-1; off_pressed_since=-1;
            ESP_LOGI(TAG,"KEY hold3s accepted; starting PWM (no release gate)");
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
static int move_duration(position_t from,position_t to) {
    /* Quintic peak derivative=1.875. Pick one speed scale, never change it mid-stroke. */
    const int tempo=random_range(TEMPO_MIN_PCT,TEMPO_MAX_PCT);
    const int yaw_cap_pct=YAW_SPEED_US_S*tempo;
    const int pitch_cap_pct=PITCH_SPEED_US_S*tempo;
    const int y=(abs(to.yaw-from.yaw)*187500+yaw_cap_pct-1)/yaw_cap_pct;
    const int p=(abs(to.pitch-from.pitch)*187500+pitch_cap_pct-1)/pitch_cap_pct;
    int duration=MOVE_MIN_MS;
    if(duration<y) duration=y;
    if(duration<p) duration=p;
    return duration;
}
static bool move_to(position_t from,position_t to,int duration_ms) {
    int64_t start=esp_timer_get_time();
    TickType_t wake=xTaskGetTickCount();
    for(;;) {
        if(stop_requested()) return false;
        float t=(esp_timer_get_time()-start)/(duration_ms*1000.0f);
        if(t>=1.0f) break;
        float e=t*t*t*(10.0f+t*(-15.0f+6.0f*t));
        position_t p={from.yaw+(int)lroundf((to.yaw-from.yaw)*e),
                      from.pitch+(int)lroundf((to.pitch-from.pitch)*e)};
        output(p,0);
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(UPDATE_MS));
    }
    if(stop_requested()) return false;
    output(to,1);
    return true;
}
static void start_pwm(void) {
    ledc_timer_config_t timer={.speed_mode=LEDC_LOW_SPEED_MODE,
        .duty_resolution=LEDC_TIMER_14_BIT,.timer_num=LEDC_TIMER_0,
        .freq_hz=PWM_HZ,.clk_cfg=LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    const int centers[2]={YAW_CENTER_US,PITCH_CENTER_US};
    for(int i=0;i<SERVO_COUNT;i++) {
        ledc_channel_config_t channel={.gpio_num=servo_pins[i],.speed_mode=LEDC_LOW_SPEED_MODE,
            .channel=servo_channels[i],.timer_sel=LEDC_TIMER_0,.duty=duty_for(centers[i])};
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_PWM_PIN,1));
    ESP_LOGI(TAG,"RUNNING: servo power ON, yaw GPIO13/ch0 pitch GPIO14/ch1");
}
static void home_and_standby(void) {
    position_t center={YAW_CENTER_US,PITCH_CENTER_US};
    /* Immediate command, not position feedback; allow motor to physically settle. */
    output(center,1);
    ESP_LOGW(TAG,"KEY hold5s: random interrupted; center command=%d,%d; settle_ms=%d",
        center.yaw,center.pitch,HOME_SETTLE_MS);
    vTaskDelay(pdMS_TO_TICKS(HOME_SETTLE_MS));
    for(int i=0;i<SERVO_COUNT;i++) {
        ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE,servo_channels[i],0));
    }
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_PWM_PIN,0));
    ESP_LOGI(TAG,"STANDBY: PWM stopped; servo power OFF; MCU kept ON");
    /* Do not count the shutdown press again as a new startup press. */
    int64_t release_start=-1;
    for(;;) {
        int64_t now=esp_timer_get_time();
        if(!gpio_get_level(BOARD_POWER_WAKEUP_PIN)) {
            if(release_start<0) release_start=now;
            if(now-release_start>=KEY_RELEASE_MS*1000LL) return;
        } else release_start=-1;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
void app_main(void) {
    _Static_assert(YAW_MIN_US<YAW_CENTER_US && YAW_CENTER_US<YAW_MAX_US,"yaw limits");
    _Static_assert(PITCH_MIN_US<PITCH_CENTER_US && PITCH_CENTER_US<PITCH_MAX_US,"pitch limits");
    ESP_LOGW(TAG,"KEY_MODE3s/5s reset_reason=%d yaw=%d..%d pitch=%d..%d center=%d,%d",
        (int)esp_reset_reason(),YAW_MIN_US,YAW_MAX_US,PITCH_MIN_US,PITCH_MAX_US,YAW_CENTER_US,PITCH_CENTER_US);
    gpio_config_t key={.pin_bit_mask=1ULL<<BOARD_POWER_WAKEUP_PIN,.mode=GPIO_MODE_INPUT,
        .pull_up_en=GPIO_PULLUP_DISABLE,.pull_down_en=GPIO_PULLDOWN_DISABLE,.intr_type=GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&key)); /* External pulldown, active HIGH. */
    const int low_pins[]={BOARD_POWER_PWM_PIN,13,14};
    for(int i=0;i<3;i++) {
        ESP_ERROR_CHECK(gpio_set_level(low_pins[i],0));
        ESP_ERROR_CHECK(gpio_set_direction(low_pins[i],GPIO_MODE_OUTPUT));
    }
    ESP_ERROR_CHECK(gpio_hold_dis(BOARD_POWER_EN_PIN));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_EN_PIN,1));
    ESP_ERROR_CHECK(gpio_set_direction(BOARD_POWER_EN_PIN,GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_hold_en(BOARD_POWER_EN_PIN));
    random_state=esp_random();
    if(!random_state) random_state=0x9e3779b9U;
    for(;;) {
        wait_for_start();
        start_pwm();
        position_t current={YAW_CENTER_US,PITCH_CENTER_US};
        output(current,1);
        bool running=run_wait(600);
        while(running) {
            unsigned hold_ms;
            position_t target=random_target(current,&hold_ms);
            int duration=move_duration(current,target);
            ESP_LOGI(TAG,"stroke from=%d,%d target=%d,%d duration_ms=%d hold_ms=%u",
                current.yaw,current.pitch,target.yaw,target.pitch,duration,hold_ms);
            if(!move_to(current,target,duration)) break;
            current=target; /* Last commanded position, NOT actual feedback. */
            running=run_wait(hold_ms);
        }
        home_and_standby();
    }
}
