#include "cp1251.h"

/* CP1251 0x80..0xBF -> Unicode. 0xC0..0xFF map linearly to U+0410..U+044F. */
static const uint16_t k_cp1251_80_bf[64] = {
    0x0402, 0x0403, 0x201A, 0x0453, 0x201E, 0x2026, 0x2020, 0x2021,
    0x20AC, 0x2030, 0x0409, 0x2039, 0x040A, 0x040C, 0x040B, 0x040F,
    0x0452, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014,
    0x0098, 0x2122, 0x0459, 0x203A, 0x045A, 0x045C, 0x045B, 0x045F,
    0x00A0, 0x040E, 0x045E, 0x0408, 0x00A4, 0x0490, 0x00A6, 0x00A7,
    0x0401, 0x00A9, 0x0404, 0x00AB, 0x00AC, 0x00AD, 0x00AE, 0x0407,
    0x00B0, 0x00B1, 0x0406, 0x0456, 0x0491, 0x00B5, 0x00B6, 0x00B7,
    0x0451, 0x2116, 0x0454, 0x00BB, 0x0458, 0x0405, 0x0455, 0x0457,
};

static size_t append_utf8(char *dst, size_t cap, size_t at, uint16_t cp)
{
    if (cp < 0x80) {
        if (at + 1 < cap) dst[at++] = (char)cp;
    } else if (cp < 0x800) {
        if (at + 2 < cap) {
            dst[at++] = (char)(0xC0 | (cp >> 6));
            dst[at++] = (char)(0x80 | (cp & 0x3F));
        }
    } else {
        if (at + 3 < cap) {
            dst[at++] = (char)(0xE0 | (cp >> 12));
            dst[at++] = (char)(0x80 | ((cp >> 6) & 0x3F));
            dst[at++] = (char)(0x80 | (cp & 0x3F));
        }
    }
    return at;
}

size_t cp1251_to_utf8(const uint8_t *src, size_t src_len, char *dst, size_t dst_cap)
{
    if (!dst || dst_cap == 0) {
        return 0;
    }
    if (!src) {
        dst[0] = '\0';
        return 0;
    }
    size_t n = 0;
    while (n < src_len && src[n] != 0) {
        ++n;
    }
    while (n > 0 && src[n - 1] == ' ') {
        --n;
    }
    size_t at = 0;
    for (size_t i = 0; i < n; ++i) {
        uint8_t b = src[i];
        if (b < 0x80) {
            at = append_utf8(dst, dst_cap, at, b);
        } else if (b < 0xC0) {
            at = append_utf8(dst, dst_cap, at, k_cp1251_80_bf[b - 0x80]);
        } else {
            at = append_utf8(dst, dst_cap, at, (uint16_t)(0x0410 + (b - 0xC0)));
        }
    }
    dst[at] = '\0';
    return at;
}
