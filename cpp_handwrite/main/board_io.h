#pragma once
#include <stdbool.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
void board_init(void);
bool board_key_pressed(void);
void board_start_pwm(int yaw, int pitch);
void board_write_us(int yaw, int pitch, bool report);
void board_stop_pwm(void);
size_t board_read_input(unsigned char* data, size_t capacity);
#ifdef __cplusplus
}
#endif
