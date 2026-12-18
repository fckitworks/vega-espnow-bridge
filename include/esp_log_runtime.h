#pragma once

/*
 * The Arduino core package is built with CONFIG_LOG_MAXIMUM_LEVEL=ERROR, so
 * the standard ESP_LOGI/W macros compile to no-ops in application files.
 * Route them through the precompiled esp_log_write() instead and control the
 * effective level at runtime via esp_log_level_set().
 */
#include "esp_log.h"

#undef ESP_LOGE
#undef ESP_LOGW
#undef ESP_LOGI
#undef ESP_LOGD

#define ESP_LOGE(tag, fmt, ...) esp_log_write(ESP_LOG_ERROR, tag, fmt "\n", ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) esp_log_write(ESP_LOG_WARN, tag, fmt "\n", ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) esp_log_write(ESP_LOG_INFO, tag, fmt "\n", ##__VA_ARGS__)
#define ESP_LOGD(tag, fmt, ...) esp_log_write(ESP_LOG_DEBUG, tag, fmt "\n", ##__VA_ARGS__)
