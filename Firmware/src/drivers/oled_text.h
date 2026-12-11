/**
 * @file oled_text.h
 * @brief 128x64 I2C OLED (1.3" SH1106, or SSD1306) used as an 8 x 21 text
 *        screen with a 5x7 font. Non-blocking: the application writes into a
 *        text buffer and oled_service() sends at most ONE changed character
 *        cell per call (two short I2C transfers, about 0.9 ms).
 *
 * The display is optional: if nothing answers at 0x3C / 0x3D the module stays
 * idle and every call returns quickly.
 */
#ifndef OLED_TEXT_H
#define OLED_TEXT_H

#include <stdbool.h>
#include <stdint.h>

#define OLED_ROWS 8u
#define OLED_COLS 21u

/** Probe, send the init sequence (about 2 ms, blocking) and schedule a full
 *  redraw. @p type: OLED_TYPE_SH1106 / OLED_TYPE_SSD1306. */
bool oled_init(uint8_t type);
bool oled_present(void);
uint8_t oled_addr(void);

/** Blank the text buffer (the screen follows through oled_service()). */
void oled_clear(void);

/** Write @p text at (@p row, @p col), clipped to the row. */
void oled_print(uint8_t row, uint8_t col, const char *text, bool invert);

/** Fill the rest of @p row from @p col with spaces. */
void oled_clear_eol(uint8_t row, uint8_t col, bool invert);

/** Send one pending cell. Returns true if something was transferred. */
bool oled_service(void);

/** True while cells are still waiting to be sent. */
bool oled_dirty(void);

/** Text currently in the buffer for @p row (tests, documentation). */
void oled_get_row(uint8_t row, char out[OLED_COLS + 1u], bool *inverted);

/** Font access for tests: 5 column bytes (bit 0 = top) of an ASCII glyph. */
const uint8_t *oled_glyph(char c);

#endif /* OLED_TEXT_H */
