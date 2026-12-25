#pragma once
#include <stdint.h>
typedef struct {
  int intr_type,mode,pull_up_en,pull_down_en;
  uint64_t pin_bit_mask;
} gpio_config_t;
enum { GPIO_INTR_DISABLE,GPIO_MODE_OUTPUT,GPIO_PULLUP_DISABLE,GPIO_PULLDOWN_DISABLE };
int gpio_config(const gpio_config_t *);
int gpio_set_level(int,int);
