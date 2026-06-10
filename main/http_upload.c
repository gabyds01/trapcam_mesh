#include "http_upload.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_mac.h"
#include <string.h>
#include <inttypes.h>

static const char *TAG = "http_upload";

/* Server Configuration — values from Kconfig menuconfig */
#ifdef CONFIG_USE_HTTPS_UPLOAD
#define USE_HTTPS_UPLOAD 1
#else
#define USE_HTTPS_UPLOAD 0
#endif

#if USE_HTTPS_UPLOAD
#define UPLOAD_SERVER_URL CONFIG_HTTPS_SERVER_URL
#else
#define UPLOAD_SERVER_URL                                                       \
  "http://" CONFIG_HTTP_SERVER_IP ":" CONFIG_HTTP_SERVER_PORT "/upload/"
#endif

#define HTTP_TIMEOUT_MS CONFIG_HTTP_TIMEOUT_MS

/* Let's Encrypt ISRG Root X1 certificate (valid until 2035) */
static const char *letsencrypt_root_ca =
    "-----BEGIN CERTIFICATE-----\n"
    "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\n"
    "-----END CERTIFICATE-----\n";

bool http_upload_photo(const uint8_t *image_data, size_t image_size, const char *prefix, uint32_t event_count) {
  const char *upload_url = UPLOAD_SERVER_URL;
  ESP_LOGI(TAG, "Uploading %zu bytes via %s to %s", image_size, USE_HTTPS_UPLOAD ? "HTTPS" : "HTTP", upload_url);

  /* Get device MAC for unique filename */
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);

  /* Generate filename */
  char filename[64];
  snprintf(filename, sizeof(filename),
           "%s_%02x%02x%02x%02x%02x%02x_%" PRIu32 ".jpg", prefix, mac[0], mac[1],
           mac[2], mac[3], mac[4], mac[5], event_count);

  /* Multipart form data boundary */
  const char *boundary = "----ESP32CamBoundary";

  /* Build form start and end */
  char form_start[256];
  char form_end[64];

  snprintf(form_start, sizeof(form_start),
           "--%s\r\n"
           "Content-Disposition: form-data; name=\"image\"; filename=\"%s\"\r\n"
           "Content-Type: image/jpeg\r\n\r\n",
           boundary, filename);

  snprintf(form_end, sizeof(form_end), "\r\n--%s--\r\n", boundary);

  /* Calculate total content length */
  int content_length = strlen(form_start) + image_size + strlen(form_end);

  /* Configure HTTP client - use certificate only for HTTPS */
  esp_http_client_config_t config = {
      .url = upload_url,
      .method = HTTP_METHOD_POST,
      .timeout_ms = HTTP_TIMEOUT_MS,
#if USE_HTTPS_UPLOAD
      .cert_pem = letsencrypt_root_ca,
#endif
  };

  esp_http_client_handle_t client = esp_http_client_init(&config);
  if (client == NULL) {
    ESP_LOGE(TAG, "Failed to initialize HTTP client");
    return false;
  }

  /* Set Content-Type header with boundary */
  char content_type[128];
  snprintf(content_type, sizeof(content_type),
           "multipart/form-data; boundary=%s", boundary);
  esp_http_client_set_header(client, "Content-Type", content_type);

  bool success = false;

  /* Open connection with known Content-Length */
  esp_err_t err = esp_http_client_open(client, content_length);
  if (err == ESP_OK) {
    ESP_LOGI(TAG, "HTTP connection opened, sending data...");

    /* Send in parts - streaming without duplicating memory */
    int written = 0;

    /* Send form start */
    written = esp_http_client_write(client, form_start, strlen(form_start));
    if (written < 0) {
      ESP_LOGE(TAG, "Failed to write form_start");
      goto cleanup;
    }

    /* Send image data */
    written =
        esp_http_client_write(client, (const char *)image_data, image_size);
    if (written < 0) {
      ESP_LOGE(TAG, "Failed to write image data");
      goto cleanup;
    }
    ESP_LOGI(TAG, "Sent %d bytes of image data", written);

    /* Send form end */
    written = esp_http_client_write(client, form_end, strlen(form_end));
    if (written < 0) {
      ESP_LOGE(TAG, "Failed to write form_end");
      goto cleanup;
    }

    /* Get response */
    esp_http_client_fetch_headers(client);
    int status_code = esp_http_client_get_status_code(client);

    ESP_LOGI(TAG, "HTTP response status: %d", status_code);

    if (status_code >= 200 && status_code < 300) {
      success = true;
    } else {
      ESP_LOGW(TAG, "Server returned error status: %d", status_code);
    }
  } else {
    ESP_LOGE(TAG, "Failed to open HTTP connection: %s", esp_err_to_name(err));
  }

cleanup:
  esp_http_client_close(client);
  esp_http_client_cleanup(client);

  return success;
}
