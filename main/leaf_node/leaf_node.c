/*
 * Leaf Node Module Implementation
 *
 * Manages the leaf node lifecycle:
 * 1. Boot/wake-up from ULP (PIR detected motion)
 * 2. Connect to mesh network and get IP
 * 3. Initialize camera
 * 4. Wait for PIR GPIO interrupt (new detection)
 * 5. Capture photo and upload to HTTPS server
 * 6. Return to deep sleep with ULP monitoring
 */

#include "leaf_node.h"
#include "ulp_pir.h"

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "http_upload.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <string.h>

#include "camera_driver.h"
#include "esp_mesh_lite.h"
#include "sd_storage.h"

static const char *TAG = "leaf_node";

/* RTC memory to persist data across deep sleep */
static RTC_DATA_ATTR uint32_t s_boot_count = 0;
static RTC_DATA_ATTR uint32_t s_motion_events = 0;

static bool s_initialized = false;
static bool s_camera_ready = false;
static bool s_pir_isr_installed = false;

/* PIR GPIO interrupt */
static volatile bool s_pir_detected = false;
static SemaphoreHandle_t s_pir_semaphore = NULL;

/* Network ready synchronization */
static SemaphoreHandle_t s_net_ready_sem = NULL;
static esp_event_handler_instance_t s_ip_event_handler_instance = NULL;

static void leaf_ip_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
  if (id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
    ESP_LOGI(TAG, "Got IP address event: " IPSTR, IP2STR(&event->ip_info.ip));
    if (s_net_ready_sem) {
      xSemaphoreGive(s_net_ready_sem);
    }
  }
}

/* Forward declarations */
static bool wait_for_network_ready(int max_wait_sec);
static bool init_camera_once(void);
static void setup_pir_gpio_interrupt(void);
static bool wait_for_pir_interrupt(int timeout_ms);
static void process_and_upload_photo(void);
static void pir_isr_handler(void *arg);

esp_err_t leaf_node_init(void) {
  if (s_initialized) {
    ESP_LOGW(TAG, "Leaf node already initialized");
    return ESP_OK;
  }

  s_boot_count++;
  ESP_LOGI(TAG, "=== LEAF NODE BOOT #%" PRIu32 " ===", s_boot_count);

  /* Check wake-up reason */
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();

  switch (wakeup_reason) {
  case ESP_SLEEP_WAKEUP_ULP:
    ESP_LOGI(TAG, "Woke up from ULP (PIR motion detected!)");
    s_motion_events++;
    break;
  case ESP_SLEEP_WAKEUP_UNDEFINED:
    ESP_LOGI(TAG, "Fresh boot (power-on or reset)");
    break;
  default:
    ESP_LOGI(TAG, "Woke up from other source: %d", wakeup_reason);
    break;
  }

  /* Initialize ULP PIR subsystem (for deep sleep monitoring) */
  esp_err_t ret = ulp_pir_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize ULP PIR: %s", esp_err_to_name(ret));
    return ret;
  }

  /* Initialize SD storage (optional - continues without if unavailable) */
  ret = sd_storage_init();
  if (ret != ESP_OK) {
    ESP_LOGW(TAG,
             "SD card not available - photos will only be uploaded via HTTP");
  }

  /* Create semaphore for PIR interrupt */
  s_pir_semaphore = xSemaphoreCreateBinary();
  if (s_pir_semaphore == NULL) {
    ESP_LOGE(TAG, "Failed to create PIR semaphore");
    return ESP_ERR_NO_MEM;
  }

  /* Create semaphore for Network Ready notification */
  s_net_ready_sem = xSemaphoreCreateBinary();
  if (s_net_ready_sem == NULL) {
    ESP_LOGE(TAG, "Failed to create net ready semaphore");
    return ESP_ERR_NO_MEM;
  }

  /* Register local IP event handler to unblock wait_for_network_ready */
  ret = esp_event_handler_instance_register(
      IP_EVENT, IP_EVENT_STA_GOT_IP, &leaf_ip_event_handler, NULL, &s_ip_event_handler_instance);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to register IP event handler: %s", esp_err_to_name(ret));
    return ret;
  }

  s_initialized = true;
  ESP_LOGI(TAG, "Leaf node initialized. Total motion events: %" PRIu32,
           s_motion_events);

  return ESP_OK;
}

void leaf_node_start(void) {
  if (!s_initialized) {
    ESP_LOGE(TAG, "Leaf node not initialized!");
    return;
  }

  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "  LEAF NODE STARTING");
  ESP_LOGI(TAG, "  Boot #%" PRIu32 " | Motion events: %" PRIu32, s_boot_count,
           s_motion_events);
  ESP_LOGI(TAG, "========================================");

  /*
   * STEP 1: Wait for mesh connection and IP address
   */
  ESP_LOGI(TAG, "[STEP 1/5] Connecting to mesh network...");
  if (!wait_for_network_ready(30)) {
    ESP_LOGE(TAG, "Network connection failed! Going to sleep...");
    leaf_node_request_sleep();
    return;
  }
  ESP_LOGI(TAG, "[STEP 1/5] Network ready!");

  /*
   * STEP 2: Initialize camera
   */
  ESP_LOGI(TAG, "[STEP 2/5] Initializing camera...");
  if (!init_camera_once()) {
    ESP_LOGE(TAG, "Camera init failed! Going to sleep...");
    leaf_node_request_sleep();
    return;
  }
  ESP_LOGI(TAG, "[STEP 2/5] Camera ready!");

  /*
   * STEP 3: Setup PIR GPIO interrupt
   */
  ESP_LOGI(TAG, "[STEP 3/5] Setting up PIR GPIO interrupt on GPIO%d...",
           PIR_GPIO_NUM);
  setup_pir_gpio_interrupt();
  ESP_LOGI(TAG, "[STEP 3/5] PIR interrupt configured!");

  /*
   * STEP 4: Wait for PIR trigger or timeout
   */
  ESP_LOGI(TAG, "[STEP 4/5] Waiting for PIR motion detection (max %d ms)...",
           LEAF_AWAKE_TIME_MS);

  if (wait_for_pir_interrupt(LEAF_AWAKE_TIME_MS)) {
    /*
     * STEP 5: PIR detected - capture and upload
     */
    ESP_LOGI(TAG,
             "[STEP 5/5] Motion detected! Capturing and uploading photo...");
    process_and_upload_photo();
  } else {
    ESP_LOGI(TAG,
             "[STEP 5/5] No motion detected during timeout, skipping photo.");
  }

  /* Go to deep sleep */
  ESP_LOGI(TAG, "All done! Entering deep sleep...");
  leaf_node_request_sleep();
}

bool leaf_node_check_wakeup_reason(void) { return ulp_pir_was_triggered(); }

void leaf_node_request_sleep(void) {
  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "  ENTERING DEEP SLEEP");
  ESP_LOGI(TAG, "  ULP will monitor PIR on GPIO%d", PIR_GPIO_NUM);
  ESP_LOGI(TAG, "========================================");

  /* Safely unmount SD card before sleep to prevent FAT corruption */
  sd_storage_deinit();

  /* Unregister local IP event handler if registered */
  if (s_ip_event_handler_instance) {
    esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, s_ip_event_handler_instance);
    s_ip_event_handler_instance = NULL;
  }

  /* Remove GPIO interrupt before switching to RTC mode if it was installed */
  if (s_pir_isr_installed) {
    gpio_isr_handler_remove(PIR_GPIO_NUM);
    s_pir_isr_installed = false;
  }
  gpio_reset_pin(PIR_GPIO_NUM);

  /* Add small delay to allow logs to flush */
  vTaskDelay(pdMS_TO_TICKS(100));

  ulp_pir_enter_deep_sleep();
  /* Never returns */
}

uint32_t leaf_node_get_motion_count(void) { return s_motion_events; }

/* === Private Functions === */

/**
 * Wait for mesh connection and IP address using semaphore/event
 * Returns true if connected, false if timeout
 */
static bool wait_for_network_ready(int max_wait_sec) {
  ESP_LOGI(TAG, "Waiting for network (IP address) via event/semaphore...");

  /* First check if we already have an IP address assigned (e.g. if event fired early) */
  esp_netif_ip_info_t ip_info = {0};
  esp_netif_t *sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
  if (sta_netif && esp_netif_get_ip_info(sta_netif, &ip_info) == ESP_OK) {
    if (ip_info.ip.addr != 0) {
      ESP_LOGI(TAG, "Already have IP: " IPSTR, IP2STR(&ip_info.ip));
      /* Stabilize and return true */
      vTaskDelay(pdMS_TO_TICKS(2000));
      return true;
    }
  }

  /* Wait for the semaphore */
  if (xSemaphoreTake(s_net_ready_sem, pdMS_TO_TICKS(max_wait_sec * 1000)) == pdTRUE) {
    if (sta_netif && esp_netif_get_ip_info(sta_netif, &ip_info) == ESP_OK) {
      ESP_LOGI(TAG, "Network ready! IP: " IPSTR, IP2STR(&ip_info.ip));
    }
    
    /* Small delay to stabilize */
    ESP_LOGI(TAG, "Waiting 2 seconds to stabilize...");
    vTaskDelay(pdMS_TO_TICKS(2000));
    return true;
  }

  ESP_LOGE(TAG, "Network connection timeout after %d seconds", max_wait_sec);
  return false;
}

/**
 * Initialize camera (only once per boot)
 */
static bool init_camera_once(void) {
  if (s_camera_ready) {
    ESP_LOGI(TAG, "  Camera already initialized");
    return true;
  }

  if (!camera_is_supported()) {
    ESP_LOGW(TAG, "  Camera not supported on this board");
    return false;
  }

  if (camera_init() != ESP_OK) {
    ESP_LOGE(TAG, "  Camera init failed");
    return false;
  }

  s_camera_ready = true;
  ESP_LOGI(TAG, "  Camera initialized successfully");
  return true;
}

/**
 * Setup GPIO interrupt for PIR sensor
 * Note: Must release RTC GPIO first since ULP was using it
 */
static void setup_pir_gpio_interrupt(void) {
  /* Release GPIO from RTC mode (ULP was using it) */
  rtc_gpio_deinit(PIR_GPIO_NUM);

  /* Configure as normal GPIO input with interrupt */
  gpio_config_t io_conf = {
      .pin_bit_mask = (1ULL << PIR_GPIO_NUM),
      .mode = GPIO_MODE_INPUT,
      .pull_down_en = GPIO_PULLDOWN_ENABLE,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .intr_type =
          GPIO_INTR_POSEDGE, /* Trigger on rising edge (PIR goes HIGH) */
  };
  gpio_config(&io_conf);

  /* Add GPIO ISR handler (service is installed globally in main.c) */
  gpio_isr_handler_add(PIR_GPIO_NUM, pir_isr_handler, NULL);
  s_pir_isr_installed = true;

  /* Clear any pending interrupts */
  s_pir_detected = false;
  xSemaphoreTake(s_pir_semaphore, 0); /* Clear semaphore if set */

  ESP_LOGI(TAG, "  PIR GPIO interrupt ready on GPIO%d", PIR_GPIO_NUM);
}

/**
 * Wait for PIR interrupt with timeout
 * Returns true if PIR triggered, false if timeout
 */
static bool wait_for_pir_interrupt(int timeout_ms) {
  ESP_LOGI(TAG, "  Monitoring PIR... (timeout: %d ms)", timeout_ms);

  /* Check if PIR is already HIGH */
  if (gpio_get_level(PIR_GPIO_NUM) == 1) {
    ESP_LOGI(TAG, "  PIR already HIGH at start!");
    return true;
  }

  /* Wait for interrupt or timeout */
  if (xSemaphoreTake(s_pir_semaphore, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
    ESP_LOGI(TAG, "  *** PIR INTERRUPT DETECTED! ***");
    return true;
  }

  ESP_LOGI(TAG, "  PIR timeout after %d ms", timeout_ms);
  return false;
}

/**
 * PIR GPIO ISR Handler - called on rising edge
 */
static void IRAM_ATTR pir_isr_handler(void *arg) {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  s_pir_detected = true;
  xSemaphoreGiveFromISR(s_pir_semaphore, &xHigherPriorityTaskWoken);
  if (xHigherPriorityTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

/**
 * Capture photo, save to SD, and upload to server
 */
static void process_and_upload_photo(void) {
  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "  MOTION EVENT #%" PRIu32, s_motion_events);
  ESP_LOGI(TAG, "========================================");

  /* Capture photo (with warmup to let sensor auto-calibrate after sleep) */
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

  /* Upload to HTTP/HTTPS server using unified module */
  bool success = http_upload_photo(fb->buf, fb->len, "img", s_motion_events);

  if (success) {
    /* Photo uploaded successfully! */
    ESP_LOGI(TAG, "Photo uploaded successfully!");
  } else {
    ESP_LOGE(TAG, "Photo upload failed!");
    if (sd_storage_is_available()) {
      ESP_LOGI(TAG, "Photo is still saved on SD card");
    }
  }

  camera_return_frame_buffer(fb);
}
