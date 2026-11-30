#pragma once
#include "board_io.h"

#ifdef NECK_THREADED_SERIAL
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <cstdint>
#include <cstdlib>
#include <type_traits>
#endif

namespace neck {
// By default it just forwards to the C driver in the control task.
class SerialInput {
public:
    SerialInput() = default;
    SerialInput(const SerialInput&) = delete;
    SerialInput& operator=(const SerialInput&) = delete;

    void start() {
#ifdef NECK_THREADED_SERIAL
        queue_ = xQueueCreateStatic(depth, sizeof(Item), bytes_, &queue_state_);
        if (!queue_ || !xTaskCreateStatic(entry, "neck_serial", sizeof(stack_), this,
                                        tskIDLE_PRIORITY + 1, stack_, &task_state_)) std::abort();
#endif
    }

    size_t read(unsigned char* out, size_t capacity) {
#ifdef NECK_THREADED_SERIAL
        size_t used = 0;
        const auto t = esp_timer_get_time();
        Item item{};
        for (unsigned i = 0; i < depth && used < capacity && xQueueReceive(queue_, &item, 0); ++i)
            if (t - item.arrived < 100000) out[used++] = item.byte;
        return used;
#else
        return board_read_input(out, capacity);
#endif
    }
private:
#ifdef NECK_THREADED_SERIAL
    struct Item { std::int64_t arrived; unsigned char byte; };
    static_assert(std::is_trivially_copyable_v<Item>);
    static constexpr unsigned depth = 64;
    static void entry(void* context) { static_cast<SerialInput*>(context)->produce(); }
    [[noreturn]] void produce() {
        unsigned char buffer[32];
        for (;;) {
            const auto count = board_read_input(buffer, sizeof buffer);
            const auto t = esp_timer_get_time();
            for (size_t i = 0; i < count; ++i) {
                const Item item{t, buffer[i]};
                // Full queue: drop newest. Never block the actuator task or write PWM here.
                (void)xQueueSend(queue_, &item, 0);
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    std::uint8_t bytes_[depth * sizeof(Item)]{};
    StackType_t stack_[3072 / sizeof(StackType_t)]{};
    StaticQueue_t queue_state_{};
    StaticTask_t task_state_{};
    QueueHandle_t queue_ = nullptr;
#endif
};
} // namespace neck
