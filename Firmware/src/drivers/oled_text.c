/**
 * @file oled_text.c
 */
#include "drivers/oled_text.h"

#include <string.h>

#include "app/app_config.h"
#include "bsp/bsp_i2c.h"

#define CTRL_CMD          0x00u
#define CTRL_DATA         0x40u
#define CMD_PAGE          0xB0u
#define CMD_COL_LOW       0x00u
#define CMD_COL_HIGH      0x10u
#define GLYPH_W           5u
#define CELL_W            6u    /* glyph + 1 blank column */
#define LEFT_MARGIN       1u    /* 21 * 6 = 126 px, centred in 128 */
#define VISIBLE_W         128u
#define SH1106_RAM_W      132u
#define SH1106_OFFSET     2u    /* visible window starts at RAM column 2 */
#define INVERT_BIT        0x80u
#define CELL_UNKNOWN      0xFFu /* never a valid cell value: forces a redraw */
#define FIRST_CHAR        0x20
#define LAST_CHAR         0x7E
#define MARGIN_STEPS      (2u * OLED_ROWS)
#define MAX_ERRORS        10u
#define MARGIN_MAX_BYTES  8u

typedef struct {
    bool present;
    uint8_t addr;
    uint8_t offset;                      /**< RAM column of visible pixel 0 */
    uint8_t ram_w;
    uint8_t want[OLED_ROWS][OLED_COLS];
    uint8_t shown[OLED_ROWS][OLED_COLS];
    uint16_t scan;                       /**< next cell to examine */
    uint8_t margin_step;                 /**< < MARGIN_STEPS: margins still to clear */
    uint8_t errors;
} oled_t;

static oled_t s_oled;

/* Classic 5x7 font, ASCII 0x20..0x7E, one byte per column, bit 0 = top row. */
static const uint8_t k_font[(LAST_CHAR - FIRST_CHAR + 1)][GLYPH_W] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* ' ' */ {0x00, 0x00, 0x5F, 0x00, 0x00}, /* ! */
    {0x00, 0x07, 0x00, 0x07, 0x00}, /* " */   {0x14, 0x7F, 0x14, 0x7F, 0x14}, /* # */
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, /* $ */   {0x23, 0x13, 0x08, 0x64, 0x62}, /* % */
    {0x36, 0x49, 0x55, 0x22, 0x50}, /* & */   {0x00, 0x05, 0x03, 0x00, 0x00}, /* ' */
    {0x00, 0x1C, 0x22, 0x41, 0x00}, /* ( */   {0x00, 0x41, 0x22, 0x1C, 0x00}, /* ) */
    {0x14, 0x08, 0x3E, 0x08, 0x14}, /* * */   {0x08, 0x08, 0x3E, 0x08, 0x08}, /* + */
    {0x00, 0x50, 0x30, 0x00, 0x00}, /* , */   {0x08, 0x08, 0x08, 0x08, 0x08}, /* - */
    {0x00, 0x60, 0x60, 0x00, 0x00}, /* . */   {0x20, 0x10, 0x08, 0x04, 0x02}, /* / */
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0 */   {0x00, 0x42, 0x7F, 0x40, 0x00}, /* 1 */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* 2 */   {0x21, 0x41, 0x45, 0x4B, 0x31}, /* 3 */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* 4 */   {0x27, 0x45, 0x45, 0x45, 0x39}, /* 5 */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 6 */   {0x01, 0x71, 0x09, 0x05, 0x03}, /* 7 */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* 8 */   {0x06, 0x49, 0x49, 0x29, 0x1E}, /* 9 */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* : */   {0x00, 0x56, 0x36, 0x00, 0x00}, /* ; */
    {0x08, 0x14, 0x22, 0x41, 0x00}, /* < */   {0x14, 0x14, 0x14, 0x14, 0x14}, /* = */
    {0x00, 0x41, 0x22, 0x14, 0x08}, /* > */   {0x02, 0x01, 0x51, 0x09, 0x06}, /* ? */
    {0x32, 0x49, 0x79, 0x41, 0x3E}, /* @ */   {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* A */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* B */   {0x3E, 0x41, 0x41, 0x41, 0x22}, /* C */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* D */   {0x7F, 0x49, 0x49, 0x49, 0x41}, /* E */
    {0x7F, 0x09, 0x09, 0x09, 0x01}, /* F */   {0x3E, 0x41, 0x49, 0x49, 0x7A}, /* G */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* H */   {0x00, 0x41, 0x7F, 0x41, 0x00}, /* I */
    {0x20, 0x40, 0x41, 0x3F, 0x01}, /* J */   {0x7F, 0x08, 0x14, 0x22, 0x41}, /* K */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* L */   {0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* M */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* N */   {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* O */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* P */   {0x3E, 0x41, 0x51, 0x21, 0x5E}, /* Q */
    {0x7F, 0x09, 0x19, 0x29, 0x46}, /* R */   {0x46, 0x49, 0x49, 0x49, 0x31}, /* S */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* T */   {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* U */
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, /* V */   {0x3F, 0x40, 0x38, 0x40, 0x3F}, /* W */
    {0x63, 0x14, 0x08, 0x14, 0x63}, /* X */   {0x07, 0x08, 0x70, 0x08, 0x07}, /* Y */
    {0x61, 0x51, 0x49, 0x45, 0x43}, /* Z */   {0x00, 0x7F, 0x41, 0x41, 0x00}, /* [ */
    {0x02, 0x04, 0x08, 0x10, 0x20}, /* \ */   {0x00, 0x41, 0x41, 0x7F, 0x00}, /* ] */
    {0x04, 0x02, 0x01, 0x02, 0x04}, /* ^ */   {0x40, 0x40, 0x40, 0x40, 0x40}, /* _ */
    {0x00, 0x01, 0x02, 0x04, 0x00}, /* ` */   {0x20, 0x54, 0x54, 0x54, 0x78}, /* a */
    {0x7F, 0x48, 0x44, 0x44, 0x38}, /* b */   {0x38, 0x44, 0x44, 0x44, 0x20}, /* c */
    {0x38, 0x44, 0x44, 0x48, 0x7F}, /* d */   {0x38, 0x54, 0x54, 0x54, 0x18}, /* e */
    {0x08, 0x7E, 0x09, 0x01, 0x02}, /* f */   {0x0C, 0x52, 0x52, 0x52, 0x3E}, /* g */
    {0x7F, 0x08, 0x04, 0x04, 0x78}, /* h */   {0x00, 0x44, 0x7D, 0x40, 0x00}, /* i */
    {0x20, 0x40, 0x44, 0x3D, 0x00}, /* j */   {0x7F, 0x10, 0x28, 0x44, 0x00}, /* k */
    {0x00, 0x41, 0x7F, 0x40, 0x00}, /* l */   {0x7C, 0x04, 0x18, 0x04, 0x78}, /* m */
    {0x7C, 0x08, 0x04, 0x04, 0x78}, /* n */   {0x38, 0x44, 0x44, 0x44, 0x38}, /* o */
    {0x7C, 0x14, 0x14, 0x14, 0x08}, /* p */   {0x08, 0x14, 0x14, 0x18, 0x7C}, /* q */
    {0x7C, 0x08, 0x04, 0x04, 0x08}, /* r */   {0x48, 0x54, 0x54, 0x54, 0x20}, /* s */
    {0x04, 0x3F, 0x44, 0x40, 0x20}, /* t */   {0x3C, 0x40, 0x40, 0x20, 0x7C}, /* u */
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, /* v */   {0x3C, 0x40, 0x30, 0x40, 0x3C}, /* w */
    {0x44, 0x28, 0x10, 0x28, 0x44}, /* x */   {0x0C, 0x50, 0x50, 0x50, 0x3C}, /* y */
    {0x44, 0x64, 0x54, 0x4C, 0x44}, /* z */   {0x00, 0x08, 0x36, 0x41, 0x00}, /* { */
    {0x00, 0x00, 0x7F, 0x00, 0x00}, /* | */   {0x00, 0x41, 0x36, 0x08, 0x00}, /* } */
    {0x02, 0x01, 0x02, 0x04, 0x02}, /* ~ */
};

const uint8_t *oled_glyph(char c)
{
    if ((c < FIRST_CHAR) || (c > LAST_CHAR)) {
        c = '?';
    }
    return k_font[c - FIRST_CHAR];
}

static bool set_position(uint8_t page, uint8_t ram_col)
{
    const uint8_t cmd[4] = {CTRL_CMD, (uint8_t)(CMD_PAGE | page),
                            (uint8_t)(CMD_COL_LOW | (ram_col & 0x0Fu)),
                            (uint8_t)(CMD_COL_HIGH | (ram_col >> 4))};
    return bsp_i2c_write_raw(s_oled.addr, cmd, sizeof(cmd));
}

static bool send_init(uint8_t type)
{
    /* Common sequence; only the charge-pump command differs. */
    static const uint8_t k_head[] = {CTRL_CMD, 0xAEu,        /* display off */
                                     0xD5u, 0x80u,           /* clock divide */
                                     0xA8u, 0x3Fu,           /* multiplex 64 */
                                     0xD3u, 0x00u,           /* display offset */
                                     0x40u};                 /* start line 0 */
    static const uint8_t k_pump_sh1106[] = {CTRL_CMD, 0xADu, 0x8Bu};        /* DC-DC on */
    static const uint8_t k_pump_ssd1306[] = {CTRL_CMD, 0x8Du, 0x14u,        /* pump on */
                                             0x20u, 0x02u};                 /* page mode */
    static const uint8_t k_tail[] = {CTRL_CMD, 0xA1u,        /* segment remap */
                                     0xC8u,                  /* COM scan direction */
                                     0xDAu, 0x12u,           /* COM pins */
                                     0x81u, 0x9Fu,           /* contrast */
                                     0xD9u, 0x22u,           /* pre-charge */
                                     0xDBu, 0x35u,           /* VCOM deselect */
                                     0xA4u,                  /* follow RAM */
                                     0xA6u,                  /* not inverted */
                                     0xAFu};                 /* display on */
    bool ok = bsp_i2c_write_raw(s_oled.addr, k_head, sizeof(k_head));
    if (type == OLED_TYPE_SSD1306) {
        ok = ok && bsp_i2c_write_raw(s_oled.addr, k_pump_ssd1306, sizeof(k_pump_ssd1306));
    } else {
        ok = ok && bsp_i2c_write_raw(s_oled.addr, k_pump_sh1106, sizeof(k_pump_sh1106));
    }
    return ok && bsp_i2c_write_raw(s_oled.addr, k_tail, sizeof(k_tail));
}

bool oled_init(uint8_t type)
{
    s_oled.present = false;
    s_oled.errors = 0u;
    s_oled.scan = 0u;
    s_oled.margin_step = 0u;
    if (type == OLED_TYPE_SSD1306) {
        s_oled.offset = 0u;
        s_oled.ram_w = (uint8_t)VISIBLE_W;
    } else {
        s_oled.offset = (uint8_t)SH1106_OFFSET;
        s_oled.ram_w = (uint8_t)SH1106_RAM_W;
    }
    memset(s_oled.shown, CELL_UNKNOWN, sizeof(s_oled.shown));
    if (s_oled.want[0][0] == 0u) {
        oled_clear(); /* first call: buffer not initialised yet */
    }

    if (bsp_i2c_probe((uint8_t)OLED_ADDR_PRIMARY)) {
        s_oled.addr = (uint8_t)OLED_ADDR_PRIMARY;
    } else if (bsp_i2c_probe((uint8_t)OLED_ADDR_SECONDARY)) {
        s_oled.addr = (uint8_t)OLED_ADDR_SECONDARY;
    } else {
        s_oled.addr = 0u;
        return false;
    }
    s_oled.present = send_init(type);
    return s_oled.present;
}

bool oled_present(void)
{
    return s_oled.present;
}

uint8_t oled_addr(void)
{
    return s_oled.addr;
}

void oled_clear(void)
{
    memset(s_oled.want, ' ', sizeof(s_oled.want));
}

void oled_print(uint8_t row, uint8_t col, const char *text, bool invert)
{
    if (row >= OLED_ROWS) {
        return;
    }
    for (; (*text != '\0') && (col < OLED_COLS); ++text, ++col) {
        char c = *text;
        if ((c < FIRST_CHAR) || (c > LAST_CHAR)) {
            c = '?';
        }
        s_oled.want[row][col] = (uint8_t)((uint8_t)c | (invert ? INVERT_BIT : 0u));
    }
}

void oled_clear_eol(uint8_t row, uint8_t col, bool invert)
{
    if (row >= OLED_ROWS) {
        return;
    }
    for (; col < OLED_COLS; ++col) {
        s_oled.want[row][col] = (uint8_t)((uint8_t)' ' | (invert ? INVERT_BIT : 0u));
    }
}

/* Columns outside the 21 text cells (and the hidden SH1106 RAM columns) hold
 * random data after power-on: blank them once, one strip per call. */
static bool clear_margin(void)
{
    const uint8_t row = (uint8_t)(s_oled.margin_step / 2u);
    const bool right = (s_oled.margin_step % 2u) != 0u;
    const uint8_t text_start = (uint8_t)(s_oled.offset + LEFT_MARGIN);
    const uint8_t text_end = (uint8_t)(text_start + (OLED_COLS * CELL_W));
    const uint8_t start = right ? text_end : 0u;
    uint8_t len = right ? (uint8_t)(s_oled.ram_w - text_end) : text_start;
    if (len > MARGIN_MAX_BYTES) {
        len = (uint8_t)MARGIN_MAX_BYTES;
    }
    uint8_t data[1u + MARGIN_MAX_BYTES] = {CTRL_DATA};
    return set_position(row, start) && bsp_i2c_write_raw(s_oled.addr, data, (size_t)len + 1u);
}

static bool send_cell(uint8_t row, uint8_t col, uint8_t value)
{
    const uint8_t *g = oled_glyph((char)(value & (uint8_t)~INVERT_BIT));
    const uint8_t mask = ((value & INVERT_BIT) != 0u) ? 0xFFu : 0x00u;
    uint8_t data[1u + CELL_W];
    data[0] = CTRL_DATA;
    for (uint32_t i = 0u; i < GLYPH_W; ++i) {
        data[1u + i] = (uint8_t)(g[i] ^ mask);
    }
    data[1u + GLYPH_W] = mask; /* spacing column */
    const uint8_t ram_col = (uint8_t)(s_oled.offset + LEFT_MARGIN + (col * CELL_W));
    return set_position(row, ram_col) && bsp_i2c_write_raw(s_oled.addr, data, sizeof(data));
}

static void note_result(bool ok)
{
    if (ok) {
        s_oled.errors = 0u;
        return;
    }
    bsp_i2c_recover();
    if (++s_oled.errors >= MAX_ERRORS) {
        s_oled.present = false; /* unplugged: stop loading the bus */
    }
}

void oled_get_row(uint8_t row, char out[OLED_COLS + 1u], bool *inverted)
{
    *inverted = false;
    for (uint8_t col = 0u; col < OLED_COLS; ++col) {
        const uint8_t v = (row < OLED_ROWS) ? s_oled.want[row][col] : (uint8_t)' ';
        out[col] = (char)(v & (uint8_t)~INVERT_BIT);
        *inverted = *inverted || ((v & INVERT_BIT) != 0u);
    }
    out[OLED_COLS] = '\0';
}

bool oled_dirty(void)
{
    return s_oled.present &&
           ((s_oled.margin_step < MARGIN_STEPS) ||
            (memcmp(s_oled.want, s_oled.shown, sizeof(s_oled.want)) != 0));
}

bool oled_service(void)
{
    if (!s_oled.present) {
        return false;
    }
    if (s_oled.margin_step < MARGIN_STEPS) {
        const bool ok = clear_margin();
        if (ok) {
            s_oled.margin_step++;
        }
        note_result(ok);
        return true;
    }
    const uint16_t cells = (uint16_t)(OLED_ROWS * OLED_COLS);
    for (uint16_t n = 0u; n < cells; ++n) {
        const uint16_t idx = (uint16_t)((s_oled.scan + n) % cells);
        const uint8_t row = (uint8_t)(idx / OLED_COLS);
        const uint8_t col = (uint8_t)(idx % OLED_COLS);
        const uint8_t want = s_oled.want[row][col];
        if (want != s_oled.shown[row][col]) {
            const bool ok = send_cell(row, col, want);
            if (ok) {
                s_oled.shown[row][col] = want;
            }
            note_result(ok);
            s_oled.scan = (uint16_t)((idx + 1u) % cells);
            return true;
        }
    }
    return false;
}
