#include "esp_log.h"

// As the only entry point of a temporary ESP-IDF main component: no GPIO/PWM.
extern "C" void app_main() {
    ESP_LOGI("NECK_STEP05", "C++ app_main reached; actuators untouched");
}
