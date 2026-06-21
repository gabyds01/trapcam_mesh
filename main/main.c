/*
 * SPDX-FileCopyrightText: 2022-2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include <inttypes.h>

#include "esp_wifi.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

#include "esp_bridge.h"
#include "esp_mesh_lite.h"

/* Node-specific modules */
#include "leaf_node/leaf_node.h"
#include "relay_node/relay_node.h"
#include "root_node/root_node.h"

static const char *TAG = "mesh_main";

static esp_err_t esp_storage_init(void) {
  esp_err_t ret = nvs_flash_init();

  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    // NVS partition was truncated and needs to be erased
    // Retry nvs_flash_init
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }

  return ret;
}

static void wifi_init(void) {
  // Station
  wifi_config_t wifi_config = {
      .sta =
          {
              .ssid = CONFIG_ROUTER_SSID,
              .password = CONFIG_ROUTER_PASSWORD,
          },
  };
  esp_bridge_wifi_set_config(WIFI_IF_STA, &wifi_config);

  // Softap
  wifi_config_t wifi_softap_config = {
      .ap =
          {
              .ssid = CONFIG_BRIDGE_SOFTAP_SSID,
              .password = CONFIG_BRIDGE_SOFTAP_PASSWORD,
          },
  };
  esp_bridge_wifi_set_config(WIFI_IF_AP, &wifi_softap_config);
}

void app_wifi_set_softap_info(void) {
  char softap_ssid[33];
  char softap_psw[64];
  uint8_t softap_mac[6];
  size_t ssid_size = sizeof(softap_ssid);
  size_t psw_size = sizeof(softap_psw);
  esp_wifi_get_mac(WIFI_IF_AP, softap_mac);
  memset(softap_ssid, 0x0, sizeof(softap_ssid));
  memset(softap_psw, 0x0, sizeof(softap_psw));

  if (esp_mesh_lite_get_softap_ssid_from_nvs(softap_ssid, &ssid_size) ==
      ESP_OK) {
    ESP_LOGI(TAG, "Get ssid from nvs: %s", softap_ssid);
  } else {
#ifdef CONFIG_BRIDGE_SOFTAP_SSID_END_WITH_THE_MAC
    snprintf(softap_ssid, sizeof(softap_ssid), "%.25s_%02x%02x%02x",
             CONFIG_BRIDGE_SOFTAP_SSID, softap_mac[3], softap_mac[4],
             softap_mac[5]);
#else
    snprintf(softap_ssid, sizeof(softap_ssid), "%.32s",
             CONFIG_BRIDGE_SOFTAP_SSID);
#endif
    ESP_LOGI(TAG, "Get ssid from nvs failed, set ssid: %s", softap_ssid);
  }

  if (esp_mesh_lite_get_softap_psw_from_nvs(softap_psw, &psw_size) == ESP_OK) {
    ESP_LOGI(TAG, "Get psw from nvs: [HIDDEN]");
  } else {
    strlcpy(softap_psw, CONFIG_BRIDGE_SOFTAP_PASSWORD, sizeof(softap_psw));
    ESP_LOGI(TAG, "Get psw from nvs failed, set psw: [HIDDEN]");
  }

  esp_mesh_lite_set_softap_info(softap_ssid, softap_psw);
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
  switch (id) {
    case WIFI_EVENT_STA_CONNECTED:
      ESP_LOGI(TAG, "WIFI_EVENT: Connected to parent node");
      break;
    case WIFI_EVENT_STA_DISCONNECTED:
      ESP_LOGW(TAG, "WIFI_EVENT: Disconnected from parent node");
      break;
    case WIFI_EVENT_AP_STACONNECTED: {
      wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *)data;
      ESP_LOGI(TAG, "WIFI_EVENT: Child node joined SoftAP: " MACSTR " (aid: %d)",
               MAC2STR(event->mac), event->aid);
      break;
    }
    case WIFI_EVENT_AP_STADISCONNECTED: {
      wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)data;
      ESP_LOGI(TAG, "WIFI_EVENT: Child node left SoftAP: " MACSTR " (aid: %d)",
               MAC2STR(event->mac), event->aid);
      break;
    }
    default:
      break;
  }
}

static void ip_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
  switch (id) {
    case IP_EVENT_STA_GOT_IP: {
      ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
      ESP_LOGI(TAG, "IP_EVENT: Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
      break;
    }
    case IP_EVENT_STA_LOST_IP:
      ESP_LOGW(TAG, "IP_EVENT: Lost IP address");
      break;
    case IP_EVENT_AP_STAIPASSIGNED:
      ESP_LOGI(TAG, "IP_EVENT: Assigned IP to a child node");
      break;
    default:
      break;
  }
}

static void mesh_lite_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
  switch (id) {
    case ESP_MESH_LITE_EVENT_CORE_STARTED:
      ESP_LOGI(TAG, "MESH_LITE_EVENT: Mesh Lite core started");
      break;
    case ESP_MESH_LITE_EVENT_CORE_ROUTER_INFO_CHANGED:
      ESP_LOGI(TAG, "MESH_LITE_EVENT: Router info changed (new parent/network topology)");
      break;
    case ESP_MESH_LITE_EVENT_CORE_INHERITED_NET_SEGMENT_CHANGED:
      ESP_LOGI(TAG, "MESH_LITE_EVENT: Inherited network segment changed");
      break;
#if CONFIG_MESH_LITE_NODE_INFO_REPORT
    case ESP_MESH_LITE_EVENT_NODE_JOIN: {
      esp_mesh_lite_node_info_t *node = (esp_mesh_lite_node_info_t *)data;
      ESP_LOGI(TAG, "MESH_LITE_EVENT: Node Joined Mesh - Level: %d, MAC: " MACSTR ", IP: " IPSTR,
               node->level, MAC2STR(node->mac_addr), IP2STR((esp_ip4_addr_t *)&node->ip_addr));
      break;
    }
    case ESP_MESH_LITE_EVENT_NODE_LEAVE: {
      esp_mesh_lite_node_info_t *node = (esp_mesh_lite_node_info_t *)data;
      ESP_LOGI(TAG, "MESH_LITE_EVENT: Node Left Mesh - MAC: " MACSTR, MAC2STR(node->mac_addr));
      break;
    }
    case ESP_MESH_LITE_EVENT_NODE_CHANGE: {
      esp_mesh_lite_node_info_t *node = (esp_mesh_lite_node_info_t *)data;
      ESP_LOGI(TAG, "MESH_LITE_EVENT: Node Changed - Level: %d, MAC: " MACSTR ", IP: " IPSTR,
               node->level, MAC2STR(node->mac_addr), IP2STR((esp_ip4_addr_t *)&node->ip_addr));
      break;
    }
#endif
    default:
      break;
  }
}

void app_main(void) {
  /**
   * @brief Set the log level for serial port printing.
   */
  esp_log_level_set("*", ESP_LOG_INFO);

  esp_storage_init();

  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());

  /* Initialize the GPIO ISR service globally */
  esp_err_t err = gpio_install_isr_service(0);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(TAG, "Failed to initialize GPIO ISR service: %s", esp_err_to_name(err));
  }

  ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
  ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, ESP_EVENT_ANY_ID, &ip_event_handler, NULL, NULL));
  ESP_ERROR_CHECK(esp_event_handler_instance_register(ESP_MESH_LITE_EVENT, ESP_EVENT_ANY_ID, &mesh_lite_event_handler, NULL, NULL));

  esp_bridge_create_all_netif();

  wifi_init();

  esp_mesh_lite_config_t mesh_lite_config = ESP_MESH_LITE_DEFAULT_INIT();
  esp_mesh_lite_init(&mesh_lite_config);

  // Configure RSSI threshold list for selecting parent nodes
  static const esp_mesh_lite_rssi_threshold_list_t rssi_level[] = {
      {-35, 0, 20},
      {-55, -35, 15},
      {-75, -55, 10},
      {-120, -75, 5},
  };
  esp_mesh_lite_set_rssi_threshold((esp_mesh_lite_rssi_threshold_list_t *)rssi_level, sizeof(rssi_level) / sizeof(esp_mesh_lite_rssi_threshold_list_t), -85);

  // Configure fusion parameters
  esp_mesh_lite_fusion_config_t fusion_config = {
      .fusion_rssi_threshold = -85,
      .fusion_start_time_sec = 60,
      .fusion_frequency_sec = 120,
  };
  esp_mesh_lite_set_fusion_config(&fusion_config);

  // Configure node role based on Kconfig
#if defined(CONFIG_MESH_ROOT)
  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "  NODE TYPE: ROOT");
  ESP_LOGI(TAG, "  - Will connect to router");
  ESP_LOGI(TAG, "  - Maintains mesh network 24/7");
  ESP_LOGI(TAG, "  - NEVER enters sleep mode");
  ESP_LOGI(TAG, "========================================");
  /* Initialize root node module */
  ESP_ERROR_CHECK(root_node_init());

#elif defined(CONFIG_MESH_RELAY)
  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "  NODE TYPE: RELAY");
  ESP_LOGI(TAG, "  - Network extender (allows children)");
  ESP_LOGI(TAG, "  - Uses Light Sleep + Modem Power Save");
  ESP_LOGI(TAG, "  - PIR via GPIO interrupt");
  ESP_LOGI(TAG, "========================================");
  /* Note: NOT calling esp_mesh_lite_set_leaf_node(true) - allows children */

  /* Initialize relay node module */
  ESP_ERROR_CHECK(relay_node_init());

#else /* CONFIG_MESH_LEAF (default) */
  ESP_LOGI(TAG, "========================================");
  ESP_LOGI(TAG, "  NODE TYPE: LEAF");
  ESP_LOGI(TAG, "  - Connects to mesh via root/parent");
  ESP_LOGI(TAG, "  - Uses ULP for low-power PIR monitoring");
  ESP_LOGI(TAG, "  - Enters deep sleep when idle");
  ESP_LOGI(TAG, "========================================");
  esp_mesh_lite_set_disallowed_level(1);
  esp_mesh_lite_set_leaf_node(true); /* Disable SoftAP to save RAM and power */

  /* Tune reconnection for leaf's short wake window (~30s) */
  esp_mesh_lite_set_wifi_reconnect_interval(
      2,  /* retry_connect_parent_interval: 2s (default 5s) */
      3,  /* retry_connect_parent_count: 3 attempts (default 2) */
      5   /* reconnect_interval: scan every 5s (default 10s) */
  );

  /* Initialize leaf node module (sets up ULP) */
  ESP_ERROR_CHECK(leaf_node_init());
#endif

  app_wifi_set_softap_info();

  esp_mesh_lite_start();

  /* Set maximum TX power (84 represents 20 dBm, the maximum supported by ESP32) */
  esp_wifi_set_max_tx_power(84);

  ESP_LOGI(TAG, "Mesh network started successfully (TX power set to max)");

  /* Start node-specific operation */
#if defined(CONFIG_MESH_ROOT)
  root_node_start();
#elif defined(CONFIG_MESH_RELAY)
  relay_node_start();
#else
  leaf_node_start();
#endif
}