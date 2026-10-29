#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_random.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"

/* Conservative commissioning envelope; NOT mechanically verified limits.
 * Old assembly: yaw has direction-dependent centers 1270/1350.
 * 1310 is a provisional compromise, requiring physical calibration.
 * Positive pulse direction must be checked on the assembled neck.
 */
#define RANDOM_ENABLED 1
/* Diagnostic mode: boot starts motion; key is ignored, disconnect power to stop. */
#define AUTO_START_DIAGNOSTIC 1
#define YAW_CENTER 1310
#define PITCH_CENTER 1650
#define YAW_MIN 1150
#define YAW_MAX 1470
#define PITCH_MIN 1580
#define PITCH_MAX 1720
#define PWM_HZ 50
#define UPDATE_MS 20
#define MAX_SPEED_US_S 100
static const char *TAG = "neck";
/* Pin names/levels taken from the original custom_board and main.c.
 * GPIO21 stays latched during boot standby, as in the original firmware.
 * This is logical standby, NOT a guaranteed zero-current battery OFF state.
 */
#define BOARD_POWER_WAKEUP_PIN 12
#define BOARD_POWER_EN_PIN 21
#define BOARD_POWER_PWM_PIN 11
#define POWER_ON_HOLD_MS 2500
#define POWER_OFF_HOLD_MS 3000
static int64_t off_press_start = -1;
static void wait_button_release(void) {
    int released_ms=0;
    int64_t next_log=0;
    while(released_ms<30) {
        int64_t now=esp_timer_get_time();
        if(now>=next_log) {
            ESP_LOGI(TAG,"KEY_DIAG release-wait GPIO12=%d",gpio_get_level(BOARD_POWER_WAKEUP_PIN));
            next_log=now+1000000;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        released_ms=gpio_get_level(BOARD_POWER_WAKEUP_PIN)?0:released_ms+10;
    }
}
static void wait_for_power_on(void) {
    ESP_LOGI(TAG,"Standby: servo power OFF, PWM OFF; hold key 2.5s then release");
    int64_t press_start=-1;
    int last_key=-1;
    int64_t next_log=0;
    for (;;) {
        int64_t now=esp_timer_get_time();
        int key=gpio_get_level(BOARD_POWER_WAKEUP_PIN);
        if(key) {
            if(press_start<0) press_start=now;
        } else press_start=-1;
        if(key!=last_key || now>=next_log) {
            ESP_LOGI(TAG,"KEY_DIAG standby GPIO12=%d held_ms=%lld need_ms=%d",
                key,(long long)(press_start<0?0:(now-press_start)/1000),POWER_ON_HOLD_MS);
            last_key=key; next_log=now+1000000;
        }
        if(key && now-press_start >= POWER_ON_HOLD_MS*1000LL) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ESP_LOGI(TAG,"KEY_DIAG hold accepted; reclaiming GPIO21 latch");
    /* Reclaim the latch if USB kept the MCU alive after a previous shutdown. */
    ESP_ERROR_CHECK(gpio_hold_dis(BOARD_POWER_EN_PIN));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_EN_PIN,1));
    ESP_ERROR_CHECK(gpio_hold_en(BOARD_POWER_EN_PIN));
    ESP_LOGI(TAG,"KEY_DIAG latch ready; waiting for key release");
    wait_button_release(); /* Startup hold must not count as an OFF press. */
    off_press_start=-1;
    ESP_LOGI(TAG,"Power-on authorized");
}
/* Called from the SAME task that writes PWM: no shutdown/write race.
 * Polls even during startup hold, motion and dwell. */
static bool service_delay(unsigned ms) {
    int64_t end=esp_timer_get_time()+ms*1000LL;
    for (;;) {
        int64_t now=esp_timer_get_time();
        if(!AUTO_START_DIAGNOSTIC && gpio_get_level(BOARD_POWER_WAKEUP_PIN)) {
            if(off_press_start<0) off_press_start=now;
            if(now-off_press_start >= POWER_OFF_HOLD_MS*1000LL) return false;
        } else off_press_start=-1;
        if(now>=end) return true;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
static void shutdown_outputs(void) {
    for(int i=0;i<2;i++) ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE,i,0));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_PWM_PIN,0));
    ESP_ERROR_CHECK(gpio_hold_dis(BOARD_POWER_EN_PIN));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_EN_PIN,0));
    ESP_LOGI(TAG,"Shutdown: PWM OFF, servo power OFF, board latch released");
    /* If USB/key still supplies the MCU, do not reboot or restart motion. */
    wait_button_release();
}
static void power_gpio_init(void) {
    gpio_config_t input={.pin_bit_mask=1ULL<<BOARD_POWER_WAKEUP_PIN,
        .mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_DISABLE,
        .pull_down_en=GPIO_PULLDOWN_DISABLE,.intr_type=GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&input)); /* External pulldown, active HIGH. */
    /* Preload LOW before enabling outputs; no PWM before authorization. */
    const int low_pins[3]={BOARD_POWER_PWM_PIN,13,14};
    for(int i=0;i<3;i++) {
        ESP_ERROR_CHECK(gpio_set_level(low_pins[i],0));
        ESP_ERROR_CHECK(gpio_set_direction(low_pins[i],GPIO_MODE_OUTPUT));
    }
    ESP_ERROR_CHECK(gpio_hold_dis(BOARD_POWER_EN_PIN));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_EN_PIN,1));
    ESP_ERROR_CHECK(gpio_set_direction(BOARD_POWER_EN_PIN,GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_hold_en(BOARD_POWER_EN_PIN));
}
static uint32_t rng(uint32_t lo, uint32_t hi) {
    return lo + esp_random() % (hi - lo + 1);
}
static int bound(int p, int lo, int hi) { return p < lo ? lo : p > hi ? hi : p; }
static void output(int yaw, int pitch) {
    const int p[2] = {bound(yaw,YAW_MIN,YAW_MAX),bound(pitch,PITCH_MIN,PITCH_MAX)};
    for (int i=0;i<2;i++) {
        /* 14-bit hardware PWM: ~1.22 us resolution at 50 Hz. */
        uint32_t duty = ((uint32_t)p[i]*16384U+10000U)/20000U;
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE,i,duty));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE,i));
    }
}
static void neck_task(void *arg) {
    (void)arg;
    int yaw=YAW_CENTER, pitch=PITCH_CENTER;
    output(yaw,pitch);
    ESP_LOGW(TAG,"Provisional calibration: center=%d,%d; startup_hold_ms=%d",yaw,pitch,AUTO_START_DIAGNOSTIC?0:5000);
    if (!AUTO_START_DIAGNOSTIC && !service_delay(5000)) return;
    for (;;) {
        if (!RANDOM_ENABLED) { if (!service_delay(1000)) return; continue; }
        int ty=YAW_CENTER,tp=PITCH_CENTER;
        if (rng(0,4)!=0) { /* 20 percent chance of returning to center */
            int dir=rng(0,7); /* left/right/up/down + four diagonals */
            static const int dx[8]={-1,1,0,0,-1,1,-1,1};
            static const int dy[8]={0,0,-1,1,-1,-1,1,1};
            int ay=(int)rng(80,160),ap=(int)rng(35,70);
            if(dx[dir] && dy[dir]) { ay=ay*7/10; ap=ap*7/10; }
            ty+=dx[dir]*ay; tp+=dy[dir]*ap;
        }
        ty=bound(ty,YAW_MIN,YAW_MAX); tp=bound(tp,PITCH_MIN,PITCH_MAX);
        int delta=abs(ty-yaw)>abs(tp-pitch)?abs(ty-yaw):abs(tp-pitch);
        /* Quintic smoothstep has peak derivative 1.875. */
        int duration=(int)rng(1800,3200);
        int required=(delta*1875+MAX_SPEED_US_S-1)/MAX_SPEED_US_S;
        if(duration<required) duration=required;
        ESP_LOGI(TAG,"from=%d,%d target=%d,%d duration=%dms",yaw,pitch,ty,tp,duration);
        int64_t start=esp_timer_get_time();
        for (;;) {
            float t=(esp_timer_get_time()-start)/(duration*1000.0f);
            if(t>=1.0f) break;
            float e=t*t*t*(10.0f+t*(-15.0f+6.0f*t));
            output(yaw+(int)lroundf((ty-yaw)*e),pitch+(int)lroundf((tp-pitch)*e));
            if (!service_delay(UPDATE_MS)) return;
        }
        output(ty,tp); yaw=ty; pitch=tp;
        if (!service_delay(rng(500,1800))) return;
    }
}
void app_main(void) {
    ESP_LOGW(TAG,"KEY_DIAG_V2 reset_reason=%d; GPIO12 key/21 latch/11 servo-power",(int)esp_reset_reason());
    _Static_assert(YAW_MIN<=YAW_CENTER && YAW_CENTER<=YAW_MAX,"yaw center");
    _Static_assert(PITCH_MIN<=PITCH_CENTER && PITCH_CENTER<=PITCH_MAX,"pitch center");
    ESP_LOGW(TAG,"Amplitude V4 yaw=[%d,%d] pitch=[%d,%d] us; limits NOT mechanically verified",YAW_MIN,YAW_MAX,PITCH_MIN,PITCH_MAX);
    power_gpio_init();
    for (;;) {
    if (!AUTO_START_DIAGNOSTIC) wait_for_power_on();
    else ESP_LOGW(TAG,"AMPLITUDE_V4: key bypassed; immediate motion; disconnect power to stop");
    ledc_timer_config_t timer={.speed_mode=LEDC_LOW_SPEED_MODE,
        .duty_resolution=LEDC_TIMER_14_BIT,.timer_num=LEDC_TIMER_0,
        .freq_hz=PWM_HZ,.clk_cfg=LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    const int pins[2]={13,14}; const int centers[2]={YAW_CENTER,PITCH_CENTER};
    for(int i=0;i<2;i++) {
        ledc_channel_config_t ch={.gpio_num=pins[i],.speed_mode=LEDC_LOW_SPEED_MODE,
            .channel=i,.timer_sel=LEDC_TIMER_0,
            .duty=((uint32_t)centers[i]*16384U+10000U)/20000U};
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
    }
    /* Valid PWM is prepared while the servo supply is still disabled. */
    ESP_LOGI(TAG,"KEY_DIAG PWM configured; enabling GPIO11 servo power");
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_PWM_PIN,1));
    neck_task(NULL); /* app_main already runs in a FreeRTOS task. */
    shutdown_outputs();
    }
}
