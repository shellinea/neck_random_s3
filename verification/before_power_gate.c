#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_random.h"
#include "esp_log.h"
#include "esp_timer.h"

/* Conservative commissioning envelope; NOT mechanically verified limits.
 * Old assembly: yaw has direction-dependent centers 1270/1350.
 * 1310 is a provisional compromise, requiring physical calibration.
 * Positive pulse direction must be checked on the assembled neck.
 */
#define RANDOM_ENABLED 1
#define YAW_CENTER 1310
#define PITCH_CENTER 1650
#define YAW_MIN 1230
#define YAW_MAX 1390
#define PITCH_MIN 1610
#define PITCH_MAX 1690
#define PWM_HZ 50
#define UPDATE_MS 20
#define MAX_SPEED_US_S 100
static const char *TAG = "neck";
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
    ESP_LOGW(TAG,"Provisional calibration: center=%d,%d. Startup hold 5s",yaw,pitch);
    vTaskDelay(pdMS_TO_TICKS(5000));
    for (;;) {
        if (!RANDOM_ENABLED) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
        int ty=YAW_CENTER,tp=PITCH_CENTER;
        if (rng(0,4)!=0) { /* 20 percent chance of returning to center */
            int dir=rng(0,7); /* left/right/up/down + four diagonals */
            static const int dx[8]={-1,1,0,0,-1,1,-1,1};
            static const int dy[8]={0,0,-1,1,-1,-1,1,1};
            int ay=(int)rng(20,80),ap=(int)rng(10,40);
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
        TickType_t wake=xTaskGetTickCount();
        for (;;) {
            float t=(esp_timer_get_time()-start)/(duration*1000.0f);
            if(t>=1.0f) break;
            float e=t*t*t*(10.0f+t*(-15.0f+6.0f*t));
            output(yaw+(int)lroundf((ty-yaw)*e),pitch+(int)lroundf((tp-pitch)*e));
            vTaskDelayUntil(&wake,pdMS_TO_TICKS(UPDATE_MS));
        }
        output(ty,tp); yaw=ty; pitch=tp;
        vTaskDelay(pdMS_TO_TICKS(rng(500,1800)));
    }
}
void app_main(void) {
    _Static_assert(YAW_MIN<=YAW_CENTER && YAW_CENTER<=YAW_MAX,"yaw center");
    _Static_assert(PITCH_MIN<=PITCH_CENTER && PITCH_CENTER<=PITCH_MAX,"pitch center");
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
    if(xTaskCreate(neck_task,"neck",4096,NULL,5,NULL)!=pdPASS) {
        ESP_LOGE(TAG,"Task allocation failed; PWM remains at provisional center");
    }
}
