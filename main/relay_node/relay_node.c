/*
 * Relay Node Module Implementation
 *
 * Relay node extends the mesh network while maintaining energy efficiency:
 * - Uses Light Sleep + Modem Power Save instead of Deep Sleep
 * - Maintains WiFi connection (allows child nodes)
 * - PIR detection via GPIO interrupt (not ULP)
 * - Captures and uploads photos on motion detection (same as leaf)
 * - CPU automatically enters Light Sleep between activities
 *
 * Key difference from Leaf Node:
 * - Leaf: Deep Sleep + ULP = loses mesh connection, ~50µA
 * - Relay: Light Sleep + Modem PS = maintains mesh, ~15-25mA
 */

#include "relay_node.h"

#include <inttypes.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_pm.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "http_upload.h"

#include "driver/rtc_io.h"
#include "esp_mesh_lite.h"
#include "esp_sleep.h"
#include "leaf_node/camera_driver.h"
#include "leaf_node/sd_storage.h"
#include "ulp_pir.h"

static const char *TAG = "relay_node";

/* Use Kconfig values or defaults */
#ifdef CONFIG_RELAY_PIR_GPIO
#define RELAY_PIR_GPIO CONFIG_RELAY_PIR_GPIO
#else
#define RELAY_PIR_GPIO 12
#endif

#ifdef CONFIG_RELAY_AWAKE_TIME_MS
#define RELAY_AWAKE_TIME_MS CONFIG_RELAY_AWAKE_TIME_MS
#else
#define RELAY_AWAKE_TIME_MS 60000
#endif

#ifdef CONFIG_RELAY_STATUS_INTERVAL_MS
#define RELAY_STATUS_INTERVAL_MS CONFIG_RELAY_STATUS_INTERVAL_MS
#else
#define RELAY_STATUS_INTERVAL_MS 30000
#endif

/* RTC memory to persist data across deep sleep */
static RTC_DATA_ATTR uint32_t s_motion_count = 0;
static RTC_DATA_ATTR uint32_t s_relay_boot_count = 0;

/* Module state */
static bool s_initialized = false;
static bool s_power_save_active = false;
static bool s_camera_ready = false;

/* Dynamic state machine definitions */
typedef enum { RELAY_STATE_STANDBY, RELAY_STATE_ACTIVE } relay_state_t;

typedef enum {
  RELAY_EVENT_PIR_TRIGGERED,
  RELAY_EVENT_CHILD_CONNECTED,
  RELAY_EVENT_CHILD_DISCONNECTED,
  RELAY_EVENT_STABILIZATION_TIMEOUT
} relay_event_t;

static relay_state_t s_relay_state = RELAY_STATE_STANDBY;
static QueueHandle_t s_event_queue = NULL;
static SemaphoreHandle_t s_net_ready_sem = NULL;
static TimerHandle_t s_stabilization_timer = NULL;
static esp_event_handler_instance_t s_relay_wifi_handler = NULL;
static esp_event_handler_instance_t s_relay_ip_handler = NULL;
static int64_t s_last_pir_time = 0;

/* Synchronization */
static TimerHandle_t s_status_timer = NULL;

/* Forward declarations */
static esp_err_t setup_power_management(void);
static void setup_pir_gpio_interrupt(void);
static void pir_isr_handler(void *arg);
static void status_timer_callback(TimerHandle_t timer);
static void stabilization_timer_callback(TimerHandle_t timer);
static void relay_main_task(void *arg);
static bool init_camera_once(void);
static void process_and_upload_photo(void);
static bool wait_for_network_ready(int max_wait_sec);
static void enter_deep_sleep(void);
static void relay_wifi_event_handler(void *arg, esp_event_base_t base,
                                     int32_t id, void *data);
static void relay_ip_event_handler(void *arg, esp_event_base_t base, int32_t id,
                                   void *data);

static void relay_wifi_event_handler(void *arg, esp_event_base_t base,
                                     int32_t id, void *data) {
  if (s_event_queue == NULL)
    return;

  relay_event_t event;
  if (id == WIFI_EVENT_AP_STACONNECTED) {
    event = RELAY_EVENT_CHILD_CONNECTED;
    xQueueSend(s_event_queue, &event, 0);
  } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
    event = RELAY_EVENT_CHILD_DISCONNECTED;
    xQueueSend(s_event_queue, &event, 0);
  }
}

static void relay_ip_event_handler(void *arg, esp_event_base_t base, int32_t id,
                                   void *data) {
  if (id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
    ESP_LOGI(TAG, "Got IP address: " IPSTR, IP2STR(&event->ip_info.ip));
    if (s_net_ready_sem) {
      xSemaphoreGive(s_net_ready_sem);
    }
  }
}

static void stabilization_timer_callback(TimerHandle_t timer) {
  if (s_event_queue) {
    relay_event_t event = RELAY_EVENT_STABILIZATION_TIMEOUT;
    xQueueSend(s_event_queue, &event, 0);
  }
}

esp_err_t relay_node_init(void) {
  if (s_initialized) {
    ESP_LOGW(TAG, "Relay node already initialized");
    return ESP_OK;
  }

  s_relay_boot_count++;
  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "  RELAY NODE INITIALIZATION (Boot #%" PRIu32 ")",
           s_relay_boot_count);
  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "This node uses dynamic state machine (Leaf <-> Relay)");
  ESP_LOGI(TAG, "PIR GPIO: %d | Awake time: %d ms", RELAY_PIR_GPIO,
           RELAY_AWAKE_TIME_MS);

  /* Check wake-up reason */
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  if (wakeup_reason == ESP_SLEEP_WAKEUP_ULP) {
    ESP_LOGI(TAG, "Woke up from ULP (PIR motion detected!)");
  }

  /* Create event queue */
  s_event_queue = xQueueCreate(10, sizeof(relay_event_t));
  if (s_event_queue == NULL) {
    ESP_LOGE(TAG, "Failed to create event queue");
    return ESP_ERR_NO_MEM;
  }

  /* Create network ready semaphore */
  s_net_ready_sem = xSemaphoreCreateBinary();
  if (s_net_ready_sem == NULL) {
    ESP_LOGE(TAG, "Failed to create net ready semaphore");
    return ESP_ERR_NO_MEM;
  }

  /* Configure SoftAP inactive time (like root node) */
  esp_err_t ret = esp_wifi_set_inactive_time(WIFI_IF_AP, 60);
  if (ret == ESP_OK) {
    ESP_LOGI(TAG, "SoftAP inactive timeout: 60 seconds");
  } else {
    ESP_LOGW(TAG, "Failed to set SoftAP inactive time: %s",
             esp_err_to_name(ret));
  }

  /* Also set STA inactive time for stability */
  ret = esp_wifi_set_inactive_time(WIFI_IF_STA, 60);
  if (ret == ESP_OK) {
    ESP_LOGI(TAG, "STA inactive timeout: 60 seconds");
  }

  /* Create status timer */
  s_status_timer =
      xTimerCreate("relay_status", pdMS_TO_TICKS(RELAY_STATUS_INTERVAL_MS),
                   pdTRUE, /* Auto-reload */
                   NULL, status_timer_callback);

  if (s_status_timer == NULL) {
    ESP_LOGE(TAG, "Failed to create status timer");
    return ESP_ERR_NO_MEM;
  }

  /* Create stabilization timer */
  s_stabilization_timer =
      xTimerCreate("relay_stabilization", pdMS_TO_TICKS(RELAY_AWAKE_TIME_MS),
                   pdFALSE, /* One-shot */
                   NULL, stabilization_timer_callback);

  if (s_stabilization_timer == NULL) {
    ESP_LOGE(TAG, "Failed to create stabilization timer");
    return ESP_ERR_NO_MEM;
  }

  /* Register event handlers */
  ret = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                            &relay_wifi_event_handler, NULL,
                                            &s_relay_wifi_handler);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to register WiFi handler: %s", esp_err_to_name(ret));
    return ret;
  }
  ret = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                            &relay_ip_event_handler, NULL,
                                            &s_relay_ip_handler);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to register IP handler: %s", esp_err_to_name(ret));
    return ret;
  }

  /* Initialize SD storage (optional - continues without if unavailable) */
  ret = sd_storage_init();
  if (ret != ESP_OK) {
    ESP_LOGW(TAG,
             "SD card not available - photos will only be uploaded via HTTP");
  }

  /* Initialize ULP PIR subsystem (for deep sleep monitoring) */
  ret = ulp_pir_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize ULP PIR: %s", esp_err_to_name(ret));
    return ret;
  }

  s_initialized = true;
  ESP_LOGI(TAG, "Relay node initialized successfully");

  return ESP_OK;
}

void relay_node_start(void) {
  if (!s_initialized) {
    ESP_LOGE(TAG, "Relay node not initialized!");
    return;
  }

  ESP_LOGI(TAG, "Starting relay node operation...");

  /* Setup PIR GPIO interrupt */
  setup_pir_gpio_interrupt();

  /* Initialize camera */
  if (!init_camera_once()) {
    ESP_LOGW(TAG, "Camera init failed - photos won't be captured");
  }

  /* Setup power management (Light Sleep + Modem PS) */
  esp_err_t ret = setup_power_management();
  if (ret != ESP_OK) {
    ESP_LOGW(TAG, "Power management setup failed, running without power save");
  }

  /* Start status timer */
  xTimerStart(s_status_timer, 0);

  /* Create main task */
  xTaskCreate(relay_main_task, "relay_main", 8192, NULL, 5, NULL);

  ESP_LOGI(
      TAG,
      "Relay node running. Waiting for PIR events and child connections...");
}

uint32_t relay_node_get_child_count(void) {
  wifi_sta_list_t sta_list = {0};
  esp_wifi_ap_get_sta_list(&sta_list);
  return sta_list.num;
}

bool relay_node_is_power_save_active(void) { return s_power_save_active; }

uint32_t relay_node_get_motion_count(void) { return s_motion_count; }

/* === Private Functions === */

/**
 * Initialize camera (only once)
 */
static bool init_camera_once(void) {
  if (s_camera_ready) {
    ESP_LOGI(TAG, "Camera already initialized");
    return true;
  }

  if (!camera_is_supported()) {
    ESP_LOGW(TAG, "Camera not supported on this board");
    return false;
  }

  if (camera_init() != ESP_OK) {
    ESP_LOGE(TAG, "Camera init failed");
    return false;
  }

  s_camera_ready = true;
  ESP_LOGI(TAG, "Camera initialized successfully");
  return true;
}

/**
 * Setup Power Management for Light Sleep + Modem Power Save
 */
static esp_err_t setup_power_management(void) {
  esp_err_t ret;

  ESP_LOGI(TAG, "Configuring Power Management...");

  ret = esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to set WiFi power save: %s", esp_err_to_name(ret));
    return ret;
  }
  ESP_LOGI(TAG, "WiFi Power Save: MIN_MODEM enabled");

#ifdef CONFIG_PM_ENABLE
  esp_pm_config_t pm_config = {
      .max_freq_mhz = 240, .min_freq_mhz = 80, .light_sleep_enable = false};

  ret = esp_pm_configure(&pm_config);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to configure PM: %s", esp_err_to_name(ret));
    return ret;
  }
  ESP_LOGI(TAG, "Dynamic Frequency Scaling: enabled (80-240 MHz). Light Sleep: "
                "disabled for UART stability");
  s_power_save_active = false;
#else
  ESP_LOGW(TAG, "CONFIG_PM_ENABLE not set - Power Management disabled");
  s_power_save_active = false;
#endif

  return ESP_OK;
}

/**
 * Setup PIR GPIO interrupt (normal GPIO, not RTC/ULP)
 */
static void setup_pir_gpio_interrupt(void) {
  ESP_LOGI(TAG, "Configuring PIR GPIO interrupt on GPIO%d...", RELAY_PIR_GPIO);

  // Release GPIO from RTC mode (just in case ULP was using it previously)
  rtc_gpio_deinit(RELAY_PIR_GPIO);

  gpio_config_t io_conf = {
      .pin_bit_mask = (1ULL << RELAY_PIR_GPIO),
      .mode = GPIO_MODE_INPUT,
      .pull_down_en = GPIO_PULLDOWN_ENABLE,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .intr_type = GPIO_INTR_POSEDGE, /* Rising edge = PIR detected */
  };
  gpio_config(&io_conf);

  /* Add ISR handler (service is installed globally in main.c) */
  gpio_isr_handler_add(RELAY_PIR_GPIO, pir_isr_handler, NULL);

  ESP_LOGI(TAG, "PIR GPIO interrupt ready on GPIO%d", RELAY_PIR_GPIO);
}

/**
 * PIR GPIO ISR Handler
 */
static void IRAM_ATTR pir_isr_handler(void *arg) {
  if (s_event_queue) {
    relay_event_t event = RELAY_EVENT_PIR_TRIGGERED;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(s_event_queue, &event, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken) {
      portYIELD_FROM_ISR();
    }
  }
}

/**
 * Main relay task - monitors PIR and handles events
 */
static void relay_main_task(void *arg) {
  ESP_LOGI(TAG, "Relay main task started. Boot #%" PRIu32, s_relay_boot_count);

  /* Check if woken by ULP PIR */
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_ULP) {
    ESP_LOGI(TAG, "Woken by ULP PIR! Processing motion event first.");
    s_motion_count++;

    // Wait for network ready before uploading photo
    if (wait_for_network_ready(30)) {
      process_and_upload_photo();
    } else {
      ESP_LOGE(TAG, "Could not upload photo: network timeout after wakeup.");
    }
  }

  /* Start stabilization timer initially */
  ESP_LOGI(TAG, "Starting stabilization timer (%d ms)...", RELAY_AWAKE_TIME_MS);
  xTimerStart(s_stabilization_timer, 0);
  s_relay_state = RELAY_STATE_STANDBY;

  relay_event_t event;
  while (1) {
    if (xQueueReceive(s_event_queue, &event, portMAX_DELAY) == pdTRUE) {
      switch (event) {
      case RELAY_EVENT_PIR_TRIGGERED: {
        int64_t now = esp_timer_get_time();
        if (now - s_last_pir_time > 5000000) { // 5s cooldown
          s_last_pir_time = now;
          s_motion_count++;
          ESP_LOGI(TAG, "========================================");
          ESP_LOGI(TAG, "  PIR MOTION DETECTED! (#%" PRIu32 ")",
                   s_motion_count);
          ESP_LOGI(TAG, "========================================");
          process_and_upload_photo();
        } else {
          ESP_LOGD(TAG, "PIR trigger ignored (cooldown)");
        }
        break;
      }

      case RELAY_EVENT_CHILD_CONNECTED: {
        uint32_t child_count = relay_node_get_child_count();
        ESP_LOGI(TAG, "Event: Child connected. Total children: %" PRIu32,
                 child_count);
        if (s_relay_state == RELAY_STATE_STANDBY) {
          ESP_LOGI(
              TAG,
              "Transition: STANDBY -> ACTIVE. Stopping stabilization timer.");
          xTimerStop(s_stabilization_timer, 0);
          s_relay_state = RELAY_STATE_ACTIVE;
        }
        break;
      }

      case RELAY_EVENT_CHILD_DISCONNECTED: {
        uint32_t child_count = relay_node_get_child_count();
        ESP_LOGI(TAG, "Event: Child disconnected. Remaining children: %" PRIu32,
                 child_count);
        if (s_relay_state == RELAY_STATE_ACTIVE && child_count == 0) {
          ESP_LOGI(
              TAG,
              "Transition: ACTIVE -> STANDBY. Starting stabilization timer.");
          xTimerStart(s_stabilization_timer, 0);
          s_relay_state = RELAY_STATE_STANDBY;
        }
        break;
      }

      case RELAY_EVENT_STABILIZATION_TIMEOUT:
        ESP_LOGI(TAG, "Event: Stabilization timeout!");
        if (s_relay_state == RELAY_STATE_STANDBY) {
          uint32_t child_count = relay_node_get_child_count();
          if (child_count == 0) {
            if (esp_mesh_lite_get_level() == 1) {
              ESP_LOGI(TAG, "Node is acting as ROOT (level 1). Staying awake "
                            "to coordinate network.");
              xTimerStart(s_stabilization_timer,
                          0); /* Check again after stabilization period */
            } else {
              ESP_LOGI(TAG, "No children connected. Entering Deep Sleep...");
              enter_deep_sleep();
            }
          } else {
            ESP_LOGW(TAG, "Timeout fired but children connected. Correcting "
                          "state to ACTIVE.");
            s_relay_state = RELAY_STATE_ACTIVE;
          }
        }
        break;
      }
    }
  }
}

/**
 * Capture photo, save to SD, and upload to server
 */
static void process_and_upload_photo(void) {
  ESP_LOGI(TAG, "Processing motion event #%" PRIu32 "...", s_motion_count);

  if (!s_camera_ready) {
    ESP_LOGW(TAG, "Camera not ready - skipping photo capture");
    return;
  }

  /* Capture photo (with warmup to let sensor auto-calibrate) */
  camera_fb_t *fb = camera_capture_photo_with_warmup();
  if (!fb) {
    ESP_LOGE(TAG, "Photo capture failed");
    return;
  }

  ESP_LOGI(TAG, "Photo captured: %zu bytes", fb->len);

  /* Save to SD card (if available) */
  if (sd_storage_is_available()) {
    char filename[64];
    esp_err_t sd_ret =
        sd_storage_save_photo(fb->buf, fb->len, filename, sizeof(filename));
    if (sd_ret == ESP_OK) {
      ESP_LOGI(TAG, "Photo saved to SD: %s", filename);
    } else {
      ESP_LOGW(TAG, "Failed to save photo to SD: %s", esp_err_to_name(sd_ret));
    }
  } else {
    ESP_LOGD(TAG, "SD card not available, skipping local save");
  }

  /* Upload to server using unified module */
  bool success = http_upload_photo(fb->buf, fb->len, "relay", s_motion_count);

  if (success) {
    ESP_LOGI(TAG, "Photo uploaded successfully!");
  } else {
    ESP_LOGE(TAG, "Photo upload failed!");
    if (sd_storage_is_available()) {
      ESP_LOGI(TAG, "Photo is still saved on SD card");
    }
  }

  camera_return_frame_buffer(fb);
}

/**
 * Wait for network ready (IP assigned) via semaphore
 */
static bool wait_for_network_ready(int max_wait_sec) {
  ESP_LOGI(TAG, "Waiting for network (IP address) via event/semaphore...");

  /* First check if we already have an IP address assigned */
  esp_netif_ip_info_t ip_info = {0};
  esp_netif_t *sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
  if (sta_netif && esp_netif_get_ip_info(sta_netif, &ip_info) == ESP_OK) {
    if (ip_info.ip.addr != 0) {
      ESP_LOGI(TAG, "Already have IP: " IPSTR, IP2STR(&ip_info.ip));
      vTaskDelay(pdMS_TO_TICKS(2000));
      return true;
    }
  }

  /* Wait for the semaphore */
  if (xSemaphoreTake(s_net_ready_sem, pdMS_TO_TICKS(max_wait_sec * 1000)) ==
      pdTRUE) {
    if (sta_netif && esp_netif_get_ip_info(sta_netif, &ip_info) == ESP_OK) {
      ESP_LOGI(TAG, "Network ready! IP: " IPSTR, IP2STR(&ip_info.ip));
    }

    ESP_LOGI(TAG, "Waiting 2 seconds to stabilize...");
    vTaskDelay(pdMS_TO_TICKS(2000));
    return true;
  }

  ESP_LOGE(TAG, "Network connection timeout after %d seconds", max_wait_sec);
  return false;
}

/**
 * Clean up resources and enter Deep Sleep with ULP monitoring
 */
static void enter_deep_sleep(void) {
  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "  ENTERING DEEP SLEEP (Relay Dynamic)");
  ESP_LOGI(TAG, "  ULP will monitor PIR on GPIO%d", RELAY_PIR_GPIO);
  ESP_LOGI(TAG, "========================================");

  /* Stop timers */
  if (s_status_timer) {
    xTimerStop(s_status_timer, 0);
  }
  if (s_stabilization_timer) {
    xTimerStop(s_stabilization_timer, 0);
  }

  /* Unregister handlers */
  if (s_relay_wifi_handler) {
    esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                          s_relay_wifi_handler);
    s_relay_wifi_handler = NULL;
  }
  if (s_relay_ip_handler) {
    esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                          s_relay_ip_handler);
    s_relay_ip_handler = NULL;
  }

  /* Deinitialize SD storage safely */
  sd_storage_deinit();

  /* Uninstall GPIO interrupt */
  gpio_isr_handler_remove(RELAY_PIR_GPIO);
  gpio_reset_pin(RELAY_PIR_GPIO);

  /* Delay to flush logs */
  vTaskDelay(pdMS_TO_TICKS(100));

  /* Enter deep sleep with ULP monitoring */
  ulp_pir_enter_deep_sleep();
}

/**
 * Periodic status timer callback
 */
static void status_timer_callback(TimerHandle_t timer) {
  uint8_t primary = 0;
  uint8_t sta_mac[6] = {0};
  wifi_ap_record_t ap_info = {0};
  wifi_second_chan_t second = 0;
  wifi_sta_list_t sta_list = {0};

  esp_wifi_sta_get_ap_info(&ap_info);
  esp_wifi_get_mac(ESP_IF_WIFI_STA, sta_mac);
  esp_wifi_ap_get_sta_list(&sta_list);
  esp_wifi_get_channel(&primary, &second);

  ESP_LOGI(TAG, "=== RELAY NODE STATUS ===");
  ESP_LOGI(TAG, "Channel: %d | Level: %d | Boot: %" PRIu32, primary,
           esp_mesh_lite_get_level(), s_relay_boot_count);
  ESP_LOGI(TAG, "State: %s",
           (s_relay_state == RELAY_STATE_STANDBY ? "STANDBY" : "ACTIVE"));
  ESP_LOGI(TAG, "Self MAC: " MACSTR, MAC2STR(sta_mac));

  if (ap_info.rssi != 0) {
    ESP_LOGI(TAG, "Parent BSSID: " MACSTR " | RSSI: %d dBm",
             MAC2STR(ap_info.bssid), ap_info.rssi);
  }

  ESP_LOGI(TAG, "Direct children: %d", sta_list.num);
  ESP_LOGI(TAG, "Motion events: %" PRIu32 " | Camera: %s", s_motion_count,
           s_camera_ready ? "OK" : "FAILED");
  ESP_LOGI(TAG, "Power save: %s", s_power_save_active ? "ACTIVE" : "DISABLED");
  ESP_LOGI(TAG, "Free heap: %" PRIu32 " bytes", esp_get_free_heap_size());

  /* List connected children */
  for (int i = 0; i < sta_list.num; i++) {
    ESP_LOGI(TAG, "  Child[%d]: " MACSTR, i, MAC2STR(sta_list.sta[i].mac));
  }

  ESP_LOGI(TAG, "=========================");
}
