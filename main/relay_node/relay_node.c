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
#include "http_upload.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_pm.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#include "esp_mesh_lite.h"
#include "leaf_node/camera_driver.h"
#include "leaf_node/sd_storage.h"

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



/* Module state */
static bool s_initialized = false;
static bool s_power_save_active = false;
static bool s_camera_ready = false;
static uint32_t s_motion_count = 0;

/* Synchronization */
static SemaphoreHandle_t s_pir_semaphore = NULL;
static TimerHandle_t s_status_timer = NULL;

/* Forward declarations */
static esp_err_t setup_power_management(void);
static void setup_pir_gpio_interrupt(void);
static void pir_isr_handler(void *arg);
static void status_timer_callback(TimerHandle_t timer);
static void relay_main_task(void *arg);
static bool init_camera_once(void);
static void process_and_upload_photo(void);

esp_err_t relay_node_init(void) {
  if (s_initialized) {
    ESP_LOGW(TAG, "Relay node already initialized");
    return ESP_OK;
  }

  ESP_LOGI(TAG, "==============================");
  ESP_LOGI(TAG, "  RELAY NODE INITIALIZATION");
  ESP_LOGI(TAG, "==============================");
  ESP_LOGI(TAG, "This node uses Light Sleep + Modem PS");
  ESP_LOGI(TAG, "It can have child nodes connected");
  ESP_LOGI(TAG, "It captures photos on PIR detection");

  /* Create PIR semaphore */
  s_pir_semaphore = xSemaphoreCreateBinary();
  if (s_pir_semaphore == NULL) {
    ESP_LOGE(TAG, "Failed to create PIR semaphore");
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

  /* Initialize SD storage (optional - continues without if unavailable) */
  ret = sd_storage_init();
  if (ret != ESP_OK) {
    ESP_LOGW(TAG,
             "SD card not available - photos will only be uploaded via HTTP");
  }

  s_initialized = true;
  ESP_LOGI(TAG, "Relay node initialized successfully");
  ESP_LOGI(TAG, "PIR GPIO: %d | Awake time: %d ms", RELAY_PIR_GPIO,
           RELAY_AWAKE_TIME_MS);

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

  /*
   * Enable WiFi Modem Power Save
   * WIFI_PS_MIN_MODEM is less aggressive but more stable
   * WIFI_PS_MAX_MODEM saves more power but can cause SA Query timeouts
   */
  ret = esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to set WiFi power save: %s", esp_err_to_name(ret));
    return ret;
  }
  ESP_LOGI(TAG, "WiFi Power Save: MIN_MODEM enabled");

#ifdef CONFIG_PM_ENABLE
  /*
   * Configure automatic Light Sleep
   * CPU will sleep between FreeRTOS tasks when idle
   */
  esp_pm_config_t pm_config = {
      .max_freq_mhz = 240, .min_freq_mhz = 80, .light_sleep_enable = true};

  ret = esp_pm_configure(&pm_config);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to configure PM: %s", esp_err_to_name(ret));
    return ret;
  }
  ESP_LOGI(TAG, "Light Sleep: enabled (80-240 MHz)");
  s_power_save_active = true;
#else
  ESP_LOGW(TAG, "CONFIG_PM_ENABLE not set - Light Sleep disabled");
  ESP_LOGW(TAG, "Add CONFIG_PM_ENABLE=y to sdkconfig for full power savings");
  s_power_save_active = false;
#endif

  return ESP_OK;
}

/**
 * Setup PIR GPIO interrupt (normal GPIO, not RTC/ULP)
 */
static void setup_pir_gpio_interrupt(void) {
  ESP_LOGI(TAG, "Configuring PIR GPIO interrupt on GPIO%d...", RELAY_PIR_GPIO);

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
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xSemaphoreGiveFromISR(s_pir_semaphore, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
 * Main relay task - monitors PIR and handles events
 */
static void relay_main_task(void *arg) {
  ESP_LOGI(TAG, "Relay main task started");

  while (1) {
    /*
     * Wait for PIR interrupt
     * During this wait, CPU will automatically enter Light Sleep
     * if CONFIG_PM_ENABLE is set
     */
    if (xSemaphoreTake(s_pir_semaphore, pdMS_TO_TICKS(RELAY_AWAKE_TIME_MS)) ==
        pdTRUE) {
      /* PIR detected! */
      s_motion_count++;
      ESP_LOGI(TAG, "========================================");
      ESP_LOGI(TAG, "  PIR MOTION DETECTED! (#%" PRIu32 ")", s_motion_count);
      ESP_LOGI(TAG, "========================================");

      /* Capture and upload photo */
      process_and_upload_photo();

      /* Small debounce delay */
      vTaskDelay(pdMS_TO_TICKS(2000));

      /* Clear any pending semaphore (debounce) */
      xSemaphoreTake(s_pir_semaphore, 0);
    }
    /* Timeout - just continue monitoring */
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
  ESP_LOGI(TAG, "Channel: %d | Level: %d", primary, esp_mesh_lite_get_level());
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
