#pragma once
#include <stdio.h>
#define ESP_LOGI(tag, ...) do { if (0) fprintf(stderr, __VA_ARGS__); (void)(tag); } while (0)
#define ESP_LOGW ESP_LOGI
#define ESP_LOGE ESP_LOGI
#define ESP_LOGD ESP_LOGI
#define ESP_LOGV ESP_LOGI

enum { ESP_LOG_DEBUG };
void esp_log_level_set(const char *,int);
