#ifndef HTTP_UPLOAD_H
#define HTTP_UPLOAD_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Upload a captured photo to the configured HTTP/HTTPS server
 * 
 * @param image_data Pointer to the JPEG image data buffer
 * @param image_size Size of the image in bytes
 * @param prefix Unique prefix for the filename (e.g. "img", "relay", "root")
 * @param event_count Counter of the motion events on the node
 * @return true if the photo was uploaded successfully, false otherwise
 */
bool http_upload_photo(const uint8_t *image_data, size_t image_size, const char *prefix, uint32_t event_count);

#ifdef __cplusplus
}
#endif

#endif // HTTP_UPLOAD_H
