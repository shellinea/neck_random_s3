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
 * Test one servo at a time. Change TEST_SERVO_GPIO to 14 for the other socket.
 */
#define SERVO_SWEEP_BENCH 1
#define TEST_SERVO_GPIO 13
#define BOARD_POWER_EN_PIN 21
#define BOARD_POWER_PWM_PIN 11
#define PULSE_MIN_US 500
#define PULSE_MAX_US 2500
#define PULSE_CENTER_US 1500
#define PULSE_STEP_US 5
#define STEP_MS 20
#define PWM_HZ 50
#define PWM_BITS 14
static const char *TAG="SWEEP_V5";
static int current_us=PULSE_CENTER_US;

static uint32_t duty_for(int pulse_us) {
    return ((uint32_t)pulse_us*(1U<<PWM_BITS)+10000U)/20000U;
}
static void set_pulse(int pulse_us, int report) {
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0,duty_for(pulse_us)));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0));
    /* Readback proves register state, NOT the wire waveform or actual position. */
    if(report) {
        ESP_LOGI(TAG,"GPIO%d pulse_us=%d approx_deg=%d duty_set=%lu duty_read=%lu hz=%lu",
            TEST_SERVO_GPIO,pulse_us,(pulse_us-PULSE_MIN_US)*180/(PULSE_MAX_US-PULSE_MIN_US),
            (unsigned long)duty_for(pulse_us),
            (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0),
            (unsigned long)ledc_get_freq(LEDC_LOW_SPEED_MODE,LEDC_TIMER_0));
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
    _Static_assert(TEST_SERVO_GPIO==13 || TEST_SERVO_GPIO==14,"Use a servo socket");
    ESP_LOGW(TAG,"BENCH ONLY: detach neck linkage! reset_reason=%d test_GPIO=%d",(int)esp_reset_reason(),TEST_SERVO_GPIO);
    /* Keep the untested signal LOW, prepare PWM before enabling servo supply. */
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
    ledc_channel_config_t channel={.gpio_num=TEST_SERVO_GPIO,.speed_mode=LEDC_LOW_SPEED_MODE,
        .channel=LEDC_CHANNEL_0,.timer_sel=LEDC_TIMER_0,.duty=duty_for(PULSE_CENTER_US)};
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
    ESP_ERROR_CHECK(gpio_set_level(BOARD_POWER_PWM_PIN,1));
    set_pulse(current_us,1);
    vTaskDelay(pdMS_TO_TICKS(1000));
    sweep_to(PULSE_MIN_US);
    for(;;) {
        sweep_to(PULSE_MAX_US);
        sweep_to(PULSE_MIN_US);
    }
}
