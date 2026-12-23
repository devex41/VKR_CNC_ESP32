#pragma once
#include "esp_err.h"
typedef int gpio_num_t;
typedef enum { GPIO_FLOATING } gpio_pull_mode_t;
#define GPIO_IS_VALID_OUTPUT_GPIO(n) ((n) >= 0 && (n) < 34)
esp_err_t gpio_set_pull_mode(gpio_num_t pin, gpio_pull_mode_t mode);
