#pragma once
#include <cstdint>
struct input_event { int64_t sec, usec; uint16_t type, code; int32_t value; };
#define EV_SYN 0
#define EV_KEY 1
#define EV_ABS 3
#define ABS_X 0
#define ABS_Y 1
#define ABS_Z 2
#define ABS_RX 3
#define ABS_RY 4
#define ABS_RZ 5
#define ABS_HAT0X 16
#define ABS_HAT0Y 17
#define ABS_CNT 64
