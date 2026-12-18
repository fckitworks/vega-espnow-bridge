#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Convert a NUL-terminated CP1251 string field to UTF-8.
 * Stops at NUL or src_len, trims trailing spaces, replaces undefined bytes
 * with '?'. Returns number of bytes written (excluding NUL).
 */
size_t cp1251_to_utf8(const uint8_t *src, size_t src_len, char *dst, size_t dst_cap);

#ifdef __cplusplus
}
#endif
