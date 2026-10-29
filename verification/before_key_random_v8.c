#include <stdint.h>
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
 * Autostart, key bypassed. Disconnect battery AND USB to stop.
 */
#define NECK_RANDOM_MODE 1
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
static const char *TAG="NECK_RANDOM_V7";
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
static position_t random_target(position_t current) {
    static const int dx[8]={-1,1,0,0,-1,1,-1,1};
    static const int dy[8]={0,0,-1,1,-1,-1,1,1};
    for(int attempt=0;attempt<16;attempt++) {
        position_t p={YAW_CENTER_US,PITCH_CENTER_US};
        if(random_range(0,5)!=0) { /* about one in six candidates is center */
            int dir=random_range(0,7);
            int ys=dx[dir]?random_range(350,1000):0;
            int ps=dy[dir]?random_range(350,1000):0;
            if(dx[dir] && dy[dir]) {
                ys=random_range(350,650); ps=random_range(350,650);
                int sum=ys+ps;
                if(sum>1000) { ys=ys*1000/sum; ps=ps*1000/sum; }
            }
            p.yaw+=dx[dir]*yaw_span(dx[dir])*ys/1000;
            p.pitch+=dy[dir]*pitch_span(dy[dir])*ps/1000;
        }
        p=constrain(p);
        /* Avoid an invisible repeat at the same location. */
        if(abs(p.yaw-current.yaw)>=40 || abs(p.pitch-current.pitch)>=20) return p;
    }
    position_t fallback={current.yaw>=YAW_CENTER_US?YAW_MIN_US:YAW_MAX_US,PITCH_CENTER_US};
    return fallback;
}
static int move_duration(position_t from,position_t to) {
    /* Quintic smoothstep peak derivative=1.875; obey per-axis speed caps. */
    int y=(abs(to.yaw-from.yaw)*1875+YAW_SPEED_US_S-1)/YAW_SPEED_US_S;
    int p=(abs(to.pitch-from.pitch)*1875+PITCH_SPEED_US_S-1)/PITCH_SPEED_US_S;
    int duration=random_range(1500,2800);
    if(duration<y) duration=y;
    if(duration<p) duration=p;
    return duration;
}
static void move_to(position_t from,position_t to,int duration_ms) {
    int64_t start=esp_timer_get_time();
    TickType_t wake=xTaskGetTickCount();
    for(;;) {
        float t=(esp_timer_get_time()-start)/(duration_ms*1000.0f);
        if(t>=1.0f) break;
        float e=t*t*t*(10.0f+t*(-15.0f+6.0f*t));
        position_t p={from.yaw+(int)lroundf((to.yaw-from.yaw)*e),
                      from.pitch+(int)lroundf((to.pitch-from.pitch)*e)};
        output(p,0);
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(UPDATE_MS));
    }
    output(to,1);
}
void app_main(void) {
    _Static_assert(YAW_MIN_US<YAW_CENTER_US && YAW_CENTER_US<YAW_MAX_US,"yaw limits");
    _Static_assert(PITCH_MIN_US<PITCH_CENTER_US && PITCH_CENTER_US<PITCH_MAX_US,"pitch limits");
    ESP_LOGW(TAG,"AUTOSTART reset_reason=%d yaw=%d..%d pitch=%d..%d center=%d,%d; key bypassed",
        (int)esp_reset_reason(),YAW_MIN_US,YAW_MAX_US,PITCH_MIN_US,PITCH_MAX_US,YAW_CENTER_US,PITCH_CENTER_US);
    const int low_pins[]={BOARD_POWER_PWM_PIN,13,14};
    for(int i=0;i<3;i++) {
        ESP_ERROR_CHECK(gpio_set_level(low_pins[i],0));
        ESP_ERROR_CHECK(gpio_set_direction(low_pins[i],GPIO_MODE_OUTPUT));
    }
    ESP_ERROR_CHECK(gpio_hold_dis(BOARD_POWER_EN_PIN));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_EN_PIN,1));
    ESP_ERROR_CHECK(gpio_set_direction(BOARD_POWER_EN_PIN,GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_hold_en(BOARD_POWER_EN_PIN));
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
    position_t current={YAW_CENTER_US,PITCH_CENTER_US};
    output(current,1);
    random_state=esp_random();
    if(!random_state) random_state=0x9e3779b9U;
    vTaskDelay(pdMS_TO_TICKS(600));
    for(;;) {
        position_t target=random_target(current);
        int duration=move_duration(current,target);
        ESP_LOGI(TAG,"move from=%d,%d target=%d,%d duration_ms=%d",
            current.yaw,current.pitch,target.yaw,target.pitch,duration);
        move_to(current,target,duration);
        current=target; /* Last commanded position, NOT actual feedback. */
        vTaskDelay(pdMS_TO_TICKS(random_range(400,1400)));
    }
}
