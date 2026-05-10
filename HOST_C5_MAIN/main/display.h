#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

bool display_init(void);
void display_set_brightness(int percent);

#ifdef __cplusplus
}
#endif
