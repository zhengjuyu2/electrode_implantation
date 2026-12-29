#include <stddef.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "bsp_board.h"
#include "bsp_i2c.h"
#include "bsp_oled.h"
#include "bsp_oled_font.h"

#define OLED_ADDRESS    0x3Cu
#define OLED_CHUNK_SIZE 16u
#define OLED_TIMEOUT_MS 5u
#define OLED_BUFFER_SIZE (BSP_OLED_WIDTH * BSP_OLED_HEIGHT / 8u)

static uint8_t s_buffer[OLED_BUFFER_SIZE];
static uint8_t s_transfer[OLED_BUFFER_SIZE];
static uint16_t s_offset;
static uint8_t s_initialized;
static uint8_t s_busy;
static uint8_t s_display_pending;

int bsp_oled_init(void)
{
    static const uint8_t commands[] = {
        0x00u, 0xFDu, 0x12u, 0xAEu, 0xD5u, 0xA0u, 0xA8u, 0x3Fu,
        0xD3u, 0x00u, 0x40u, 0xA1u, 0xC8u, 0xDAu, 0x12u,
        0x81u, 0x7Fu, 0xD9u, 0x82u, 0xDBu, 0x34u, 0xA4u, 0xA6u
    };
    int result;
    if (s_initialized) {
        return BSP_OK;
    }
    bsp_delay_ms(200u);
    result = bsp_i2c_probe(OLED_ADDRESS, OLED_TIMEOUT_MS);
    if (result != BSP_OK) {
        return result;
    }
    result = bsp_i2c_write(OLED_ADDRESS, commands, sizeof(commands), OLED_TIMEOUT_MS);
    if (result != BSP_OK) {
        return result;
    }
    memset(s_buffer, 0, sizeof(s_buffer));
    s_initialized = 1u;
    s_display_pending = 1u;
    return bsp_oled_flush();
}

int bsp_oled_clear(void)
{
    if (!s_initialized) {
        return BSP_ENODEV;
    }
    memset(s_buffer, 0, sizeof(s_buffer));
    return BSP_OK;
}

int bsp_oled_pixel(int x, int y, int on)
{
    uint16_t offset;
    uint8_t mask;
    if (x < 0 || x >= (int)BSP_OLED_WIDTH || y < 0 || y >= (int)BSP_OLED_HEIGHT) {
        return BSP_EINVAL;
    }
    if (!s_initialized) {
        return BSP_ENODEV;
    }
    offset = (uint16_t)((y / 8) * BSP_OLED_WIDTH + x);
    mask = (uint8_t)(1u << (y % 8));
    if (on) {
        s_buffer[offset] |= mask;
    } else {
        s_buffer[offset] &= (uint8_t)~mask;
    }
    return BSP_OK;
}

int bsp_oled_text(int x, int y, const char *text)
{
    int origin_x = x;
    unsigned char character;
    uint8_t column;
    uint8_t row;
    const uint8_t *glyph;
    if (text == NULL || x < 0 || x > (int)BSP_OLED_WIDTH - 6 ||
        y < 0 || y > (int)BSP_OLED_HEIGHT - 12) {
        return BSP_EINVAL;
    }
    if (!s_initialized) {
        return BSP_ENODEV;
    }
    while (*text != '\0') {
        character = (unsigned char)*text++;
        if (character == '\n') {
            x = origin_x;
            y += 12;
            continue;
        }
        if (x > (int)BSP_OLED_WIDTH - 6 || y > (int)BSP_OLED_HEIGHT - 12) {
            return BSP_EINVAL;
        }
        if (character < 32u || character > 126u) {
            character = '?';
        }
        glyph = s_font[character - 32u];
        for (column = 0u; column < 6u; column++) {
            for (row = 0u; row < 12u; row++) {
                (void)bsp_oled_pixel(x + column, y + row,
                    glyph[column + (row / 8u) * 6u] & (1u << (row % 8u)));
            }
        }
        x += 6;
    }
    return BSP_OK;
}

int bsp_oled_printf(int x, int y, const char *fmt, ...)
{
    char text[128];
    int length;
    va_list arguments;
    if (fmt == NULL) {
        return BSP_EINVAL;
    }
    va_start(arguments, fmt);
    length = vsnprintf(text, sizeof(text), fmt, arguments);
    va_end(arguments);
    if (length < 0 || length >= (int)sizeof(text)) {
        return BSP_EINVAL;
    }
    return bsp_oled_text(x, y, text);
}

int bsp_oled_flush(void)
{
    if (!s_initialized) {
        return BSP_ENODEV;
    }
    if (s_busy) {
        return BSP_EBUSY;
    }
    memcpy(s_transfer, s_buffer, sizeof(s_transfer));
    s_offset = 0u;
    s_busy = 1u;
    return BSP_OK;
}

int bsp_oled_step(void)
{
    uint8_t packet[7u + OLED_CHUNK_SIZE];
    static const uint8_t display_on[] = {0x00u, 0xAFu};
    uint8_t column;
    int result;
    if (!s_initialized) {
        return BSP_ENODEV;
    }
    if (!s_busy) {
        return BSP_OK;
    }
    if (s_offset < OLED_BUFFER_SIZE) {
        column = (uint8_t)(s_offset % BSP_OLED_WIDTH);
        packet[0] = 0x80u;
        packet[1] = (uint8_t)(0xB0u + s_offset / BSP_OLED_WIDTH);
        packet[2] = 0x80u;
        packet[3] = column & 0x0Fu;
        packet[4] = 0x80u;
        packet[5] = (uint8_t)(0x10u | (column >> 4));
        packet[6] = 0x40u;
        memcpy(&packet[7], &s_transfer[s_offset], OLED_CHUNK_SIZE);
        result = bsp_i2c_write(OLED_ADDRESS, packet, sizeof(packet), OLED_TIMEOUT_MS);
        if (result != BSP_OK) {
            return result;
        }
        s_offset += OLED_CHUNK_SIZE;
        if (s_offset < OLED_BUFFER_SIZE || s_display_pending) {
            return BSP_EBUSY;
        }
    }
    if (s_display_pending) {
        result = bsp_i2c_write(OLED_ADDRESS, display_on, sizeof(display_on), OLED_TIMEOUT_MS);
        if (result != BSP_OK) {
            return result;
        }
        s_display_pending = 0u;
    }
    s_busy = 0u;
    return BSP_OK;
}

int bsp_oled_is_busy(void)
{
    return s_busy;
}
