#pragma once
#include "Arduino.h"
using esp_err_t=int; constexpr int ESP_OK=0,ESP_ERR_INVALID_STATE=1;
struct esp_task_wdt_config_t{unsigned timeout_ms,idle_core_mask;bool trigger_panic;};
inline int esp_task_wdt_init(esp_task_wdt_config_t*){return ESP_OK;} inline int esp_task_wdt_init(unsigned,bool){return ESP_OK;} inline int esp_task_wdt_reconfigure(esp_task_wdt_config_t*){return ESP_OK;}
inline int esp_task_wdt_status(void*){return subscribed?ESP_OK:1;} inline int esp_task_wdt_add(void*){subscribed=true;fedAt=simMs;return ESP_OK;} inline int esp_task_wdt_reset(){fedAt=simMs;return ESP_OK;}
