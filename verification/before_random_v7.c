#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_system.h"

/* BENCH TEST ONLY. Detach horn/linkage from the neck BEFORE flashing.
 * Full 500..2500 us is NOT safe for the assembled neck.
 * Autostart; key ignored. Disconnect battery AND USB to stop.
 * Both detached servos sweep together on independent channels (GPIO13/14).
 */
#define SERVO_SWEEP_BENCH 1
#define TEST_SERVO_GPIO 13
#define TEST_SERVO2_GPIO 14
#define SERVO_COUNT 2
#define BOARD_POWER_EN_PIN 21
#define BOARD_POWER_PWM_PIN 11
#define PULSE_MIN_US 500
#define PULSE_MAX_US 2500
#define PULSE_CENTER_US 1500
#define PULSE_STEP_US 5
#define STEP_MS 20
#define PWM_HZ 50
#define PWM_BITS 14
static const char *TAG="DUAL_SWEEP_V6";
static const gpio_num_t servo_pins[SERVO_COUNT]={TEST_SERVO_GPIO,TEST_SERVO2_GPIO};
static const ledc_channel_t servo_channels[SERVO_COUNT]={LEDC_CHANNEL_0,LEDC_CHANNEL_1};
static int current_us=PULSE_CENTER_US;

static uint32_t duty_for(int pulse_us) {
    return ((uint32_t)pulse_us*(1U<<PWM_BITS)+10000U)/20000U;
}
static void set_pulse(int pulse_us, int report) {
    for(int i=0;i<SERVO_COUNT;i++) {
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE,servo_channels[i],duty_for(pulse_us)));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE,servo_channels[i]));
        /* Register readback does NOT measure wire waveform or actual position. */
        if(report) {
            ESP_LOGI(TAG,"GPIO%d ch=%d pulse_us=%d approx_deg=%d duty_set=%lu duty_read=%lu hz=%lu",
                servo_pins[i],servo_channels[i],pulse_us,
                (pulse_us-PULSE_MIN_US)*180/(PULSE_MAX_US-PULSE_MIN_US),
                (unsigned long)duty_for(pulse_us),
                (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE,servo_channels[i]),
                (unsigned long)ledc_get_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0));
        }
    }
}
static void sweep_to(int target_us) {
    while(current_us!=target_us) {
        int next=current_us+(target_us>current_us?PULSE_STEP_US:-PULSE_STEP_US);
        if(target_us>current_us && next>target_us) next=target_us;
        if(target_us<current_us && next<target_us) next=target_us;
        current_us=next;
        set_pulse(current_us,current_us%100==0 || current_us==target_us);
        vTaskDelay(pdMS_TO_TICKS(STEP_MS));
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
}
void app_main(void) {
    _Static_assert(TEST_SERVO_GPIO==13 && TEST_SERVO2_GPIO==14 && SERVO_COUNT==2,"Two servo sockets");
    ESP_LOGW(TAG,"BENCH ONLY: detach BOTH neck linkages! reset_reason=%d GPIO13/ch0 GPIO14/ch1",(int)esp_reset_reason());
    /* Prepare both PWM channels while the common servo supply is disabled. */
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
    for(int i=0;i<SERVO_COUNT;i++) {
        ledc_channel_config_t channel={.gpio_num=servo_pins[i],.speed_mode=LEDC_LOW_SPEED_MODE,
            .channel=servo_channels[i],.timer_sel=LEDC_TIMER_0,.duty=duty_for(PULSE_CENTER_US)};
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_PWM_PIN,1));
    set_pulse(current_us,1);
    vTaskDelay(pdMS_TO_TICKS(1000));
    sweep_to(PULSE_MIN_US);
    for(;;) {
        sweep_to(PULSE_MAX_US);
        sweep_to(PULSE_MIN_US);
    }
}
