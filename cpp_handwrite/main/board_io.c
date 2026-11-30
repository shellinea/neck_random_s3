#include "board_io.h"
#include "sdkconfig.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>

static const char *TAG = "NECK_MOTIFS";
static const gpio_num_t pins[] = {GPIO_NUM_13, GPIO_NUM_14};
static const ledc_channel_t channels[] = {LEDC_CHANNEL_0, LEDC_CHANNEL_1};
static int input_fd[] = {-1, -1};
#define STR_IMPL(x) #x
#define STR(x) STR_IMPL(x)

void board_init(void) {
    const gpio_config_t key = {.pin_bit_mask = 1ULL << GPIO_NUM_12, .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&key));
    const gpio_num_t low[] = {GPIO_NUM_11, GPIO_NUM_13, GPIO_NUM_14};
    for (unsigned i = 0; i < sizeof low / sizeof low[0]; ++i) {
        ESP_ERROR_CHECK(gpio_set_level(low[i], 0));
        ESP_ERROR_CHECK(gpio_set_direction(low[i], GPIO_MODE_OUTPUT));
    }
    ESP_ERROR_CHECK(gpio_hold_dis(GPIO_NUM_21));
    ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_21, 1));
    ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_21, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_hold_en(GPIO_NUM_21));
#if CONFIG_ESP_CONSOLE_UART
    input_fd[0] = open("/dev/uart/" STR(CONFIG_ESP_CONSOLE_UART_NUM), O_RDONLY | O_NONBLOCK);
#elif CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    input_fd[0] = open("/dev/usbserjtag", O_RDONLY | O_NONBLOCK);
#endif
#if CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    input_fd[1] = open("/dev/secondary", O_RDONLY | O_NONBLOCK);
#endif
    ESP_LOGI(TAG, "monitor input: primary=%d usb_secondary=%d", input_fd[0], input_fd[1]);
}

bool board_key_pressed(void) { return gpio_get_level(GPIO_NUM_12) != 0; }

static uint32_t duty(int pulse) { return ((uint32_t)pulse * (1U << 14) + 10000U) / 20000U; }

void board_start_pwm(int yaw, int pitch) {
    const ledc_timer_config_t timer = {.speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT, .timer_num = LEDC_TIMER_0,
        .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    const int initial[] = {yaw, pitch};
    for (unsigned i = 0; i < 2; ++i) {
        const ledc_channel_config_t channel = {.gpio_num = pins[i], .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = channels[i], .timer_sel = LEDC_TIMER_0, .duty = duty(initial[i])};
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
    ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_11, 1));
    ESP_LOGI(TAG, "RUNNING: servo power ON, yaw GPIO13/ch0 pitch GPIO14/ch1");
}

void board_write_us(int yaw, int pitch, bool report) {
    const int pulses[] = {yaw, pitch};
    for (unsigned i = 0; i < 2; ++i) {
        const uint32_t counts = duty(pulses[i]);
        ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, channels[i], counts));
        ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, channels[i]));
        if (report) ESP_LOGI(TAG, "GPIO%d pulse_us=%d duty_set=%lu duty_read=%lu hz=%lu",
            pins[i], pulses[i], (unsigned long)counts,
            (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE, channels[i]),
            (unsigned long)ledc_get_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0));
    }
}

void board_stop_pwm(void) {
    for (unsigned i = 0; i < 2; ++i)
        ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, channels[i], 0));
    ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_11, 0));
    ESP_LOGI(TAG, "STANDBY: PWM stopped; servo power OFF; MCU kept ON");
}

size_t board_read_input(unsigned char* data, size_t capacity) {
    size_t total = 0;
    for (unsigned i = 0; i < 2 && total < capacity; ++i) {
        if (input_fd[i] < 0) continue;
        const size_t remaining = capacity - total;
        const ssize_t n = read(input_fd[i], data + total, remaining < 16 ? remaining : 16);
        if (n > 0) total += (size_t)n;
    }
    return total;
}
