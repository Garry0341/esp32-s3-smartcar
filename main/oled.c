/**
 * @file oled.c
 * @brief SH1106 OLED 驱动（自写，不引第三方库），I2C 128x64
 *
 * I2C：SDA=GPIO14，SCL=GPIO15，地址 0x3C，400kHz。
 * 驱动方式：内部 128x8=1KB 显存缓冲，绘制函数只改缓冲，
 * oled_refresh() 用 SH1106 页寻址整屏刷出（8 页 × 128 字节）。
 * 页寻址写数据前发送 0xB0|page + 列地址 0x02/0x10（SH1106 GDDRAM 列偏移 2）。
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#include "esp_log.h"
#include "driver/i2c_master.h"

#include "config.h"
#include "oled.h"
#include "font_data.h"

static const char *TAG = "oled";

/* ==================== 常量 ==================== */
#define OLED_PAGES        (OLED_HEIGHT / 8)          /* 8 */
#define I2C_CLK_HZ        400000
#define I2C_TRANS_TIMEOUT 100                        /* ms */

/* ==================== 显存缓冲 ==================== */
static uint8_t s_fb[OLED_PAGES][OLED_WIDTH];        /* fb[page][column] */

/* ==================== I2C 句柄 ==================== */
static i2c_master_dev_handle_t s_dev = NULL;

/* ==================== ASCII 5x7 字模（0x20~0x7E） ==================== */
/* 每个字符 5 列字节，bit6=最上一行，bit0=最下一行 */
static const uint8_t s_font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /*   */
    {0x00,0x00,0x5F,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00}, /* " */
    {0x14,0x7F,0x14,0x7F,0x14}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* $ */
    {0x23,0x13,0x08,0x64,0x62}, /* % */
    {0x36,0x49,0x55,0x22,0x50}, /* & */
    {0x00,0x05,0x03,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00}, /* ) */
    {0x14,0x08,0x3E,0x08,0x14}, /* * */
    {0x08,0x08,0x3E,0x08,0x08}, /* + */
    {0x00,0x50,0x30,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08}, /* - */
    {0x00,0x60,0x60,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00}, /* : */
    {0x00,0x56,0x36,0x00,0x00}, /* ; */
    {0x08,0x14,0x22,0x41,0x00}, /* < */
    {0x14,0x14,0x14,0x14,0x14}, /* = */
    {0x00,0x41,0x22,0x14,0x08}, /* > */
    {0x02,0x01,0x51,0x09,0x06}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E}, /* @ */
    {0x7E,0x11,0x11,0x11,0x7E}, /* A */
    {0x7F,0x49,0x49,0x49,0x36}, /* B */
    {0x3E,0x41,0x41,0x41,0x22}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C}, /* D */
    {0x7F,0x49,0x49,0x49,0x41}, /* E */
    {0x7F,0x09,0x09,0x09,0x01}, /* F */
    {0x3E,0x41,0x49,0x49,0x7A}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F}, /* H */
    {0x00,0x41,0x7F,0x41,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01}, /* J */
    {0x7F,0x08,0x14,0x22,0x41}, /* K */
    {0x7F,0x40,0x40,0x40,0x40}, /* L */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E}, /* O */
    {0x7F,0x09,0x09,0x09,0x06}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46}, /* R */
    {0x46,0x49,0x49,0x49,0x31}, /* S */
    {0x01,0x01,0x7F,0x01,0x01}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F}, /* V */
    {0x3F,0x40,0x38,0x40,0x3F}, /* W */
    {0x63,0x14,0x08,0x14,0x63}, /* X */
    {0x07,0x08,0x70,0x08,0x07}, /* Y */
    {0x61,0x51,0x49,0x45,0x43}, /* Z */
    {0x00,0x7F,0x41,0x41,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20}, /* \ */
    {0x00,0x41,0x41,0x7F,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04}, /* ^ */
    {0x40,0x40,0x40,0x40,0x40}, /* _ */
    {0x00,0x01,0x02,0x04,0x00}, /* ` */
    {0x20,0x54,0x54,0x54,0x78}, /* a */
    {0x7F,0x48,0x44,0x44,0x38}, /* b */
    {0x38,0x44,0x44,0x44,0x20}, /* c */
    {0x38,0x44,0x44,0x48,0x7F}, /* d */
    {0x38,0x54,0x54,0x54,0x18}, /* e */
    {0x08,0x7E,0x09,0x01,0x02}, /* f */
    {0x0C,0x52,0x52,0x52,0x3E}, /* g */
    {0x7F,0x08,0x04,0x04,0x78}, /* h */
    {0x00,0x44,0x7D,0x40,0x00}, /* i */
    {0x20,0x40,0x44,0x3D,0x00}, /* j */
    {0x7F,0x10,0x28,0x44,0x00}, /* k */
    {0x00,0x41,0x7F,0x40,0x00}, /* l */
    {0x7C,0x04,0x18,0x04,0x78}, /* m */
    {0x7C,0x08,0x04,0x04,0x78}, /* n */
    {0x38,0x44,0x44,0x44,0x38}, /* o */
    {0x7C,0x14,0x14,0x14,0x08}, /* p */
    {0x08,0x14,0x14,0x18,0x7C}, /* q */
    {0x7C,0x08,0x04,0x04,0x08}, /* r */
    {0x48,0x54,0x54,0x54,0x20}, /* s */
    {0x04,0x3F,0x44,0x40,0x20}, /* t */
    {0x3C,0x40,0x40,0x20,0x7C}, /* u */
    {0x1C,0x20,0x40,0x20,0x1C}, /* v */
    {0x3C,0x40,0x30,0x40,0x3C}, /* w */
    {0x44,0x28,0x10,0x28,0x44}, /* x */
    {0x0C,0x50,0x50,0x50,0x3C}, /* y */
    {0x44,0x64,0x54,0x4C,0x44}, /* z */
    {0x00,0x08,0x36,0x41,0x00}, /* { */
    {0x00,0x00,0x7F,0x00,0x00}, /* | */
    {0x00,0x41,0x36,0x08,0x00}, /* } */
    {0x08,0x04,0x02,0x04,0x08}, /* ~ */
};

/* ==================== 底层绘制（只改缓冲） ==================== */

static void fb_set_pixel(int x, int y)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) {
        return;
    }
    s_fb[y / 8][x] |= (uint8_t)(1u << (y % 8));
}

/**
 * @brief 绘制 5x7 字符（1px 列间距由调用方控制）
 */
static void draw_char(int x, int y, unsigned char c)
{
    if (c < 0x20 || c > 0x7E) {
        c = '?';
    }
    const uint8_t *glyph = s_font5x7[c - 0x20];

    for (int col = 0; col < 5; col++) {
        uint8_t bits = glyph[col];
        for (int row = 0; row < 7; row++) {
            if (bits & (uint8_t)(0x40u >> row)) {
                fb_set_pixel(x + col, y + row);
            }
        }
    }
}

static void draw_str(int x, int y, const char *s)
{
    if (s == NULL) {
        return;
    }
    while (*s != '\0') {
        draw_char(x, y, (unsigned char)*s);
        x += 6;   /* 5 宽 + 1 间距 */
        s++;
    }
}

/**
 * @brief 清空一行（跨页清理：5x7 字可能跨两个 page，避免残留）
 */
static void clear_line_row(int y)
{
    if (y < 0 || y >= OLED_HEIGHT) {
        return;
    }
    int p0 = y / 8;
    int p1 = (y + 7) / 8;
    for (int p = p0; p <= p1; p++) {
        for (int x = 0; x < OLED_WIDTH; x++) {
            s_fb[p][x] = 0x00;
        }
    }
}

/* ==================== 16x16 中文 / 8x16 半宽字符（font_data.h 生成） ==================== */

static const cjk_glyph_t *cjk_lookup(uint32_t unicode)
{
    for (int i = 0; i < CJK_FONT_COUNT; i++) {
        if (s_cjk_font[i].unicode == unicode) {
            return &s_cjk_font[i];
        }
    }
    return NULL;
}

static const asc8_glyph_t *ascii8_lookup(uint8_t c)
{
    for (int i = 0; i < ASCII8_FONT_COUNT; i++) {
        if (s_ascii8_font[i].c == c) {
            return &s_ascii8_font[i];
        }
    }
    return NULL;
}

/** 绘制 16x16 汉字/符号；缺字画空框占位 */
static void draw_cjk16(int x, int y, uint32_t unicode)
{
    const cjk_glyph_t *g = cjk_lookup(unicode);
    if (g == NULL) {
        for (int row = 0; row < 16; row++) {
            fb_set_pixel(x, y + row);
            fb_set_pixel(x + 15, y + row);
        }
        for (int col = 0; col < 16; col++) {
            fb_set_pixel(x + col, y);
            fb_set_pixel(x + col, y + 15);
        }
        return;
    }
    for (int row = 0; row < 16; row++) {
        uint8_t hi = g->data[row * 2];
        uint8_t lo = g->data[row * 2 + 1];
        for (int col = 0; col < 8; col++) {
            if (hi & (uint8_t)(1u << (7 - col))) fb_set_pixel(x + col, y + row);
            if (lo & (uint8_t)(1u << (7 - col))) fb_set_pixel(x + 8 + col, y + row);
        }
    }
}

/** 绘制 8x16 半宽 ASCII（数字/符号） */
static void draw_ascii8(int x, int y, uint8_t c)
{
    const asc8_glyph_t *g = ascii8_lookup(c);
    if (g == NULL) return;
    for (int row = 0; row < 16; row++) {
        uint8_t b = g->data[row];
        for (int col = 0; col < 8; col++) {
            if (b & (uint8_t)(1u << (7 - col))) fb_set_pixel(x + col, y + row);
        }
    }
}

/** 按 UTF-8 绘制字符串：汉字/▶ 占 16px 宽，ASCII 占 8px 宽 */
static void draw_str_utf8(int x, int y, const char *s)
{
    if (s == NULL) return;
    while (*s != '\0') {
        unsigned char c = (unsigned char)*s;
        if (c < 0x80) {
            draw_ascii8(x, y, c);   /* 空格字模为空，等效留白 */
            x += 8;
            s++;
        } else if ((c & 0xF0) == 0xE0) {   /* 3 字节 UTF-8 → CJK */
            uint32_t uni = ((uint32_t)(c & 0x0F) << 12)
                         | ((uint32_t)(s[1] & 0x3F) << 6)
                         | ((uint32_t)(s[2] & 0x3F));
            draw_cjk16(x, y, uni);
            x += 16;
            s += 3;
        } else {
            s++;            /* 2/4 字节序列：不支持，跳过 */
            x += 8;
        }
    }
}

/** 计算 UTF-8 字符串在当前字体下的像素宽度（ASCII 8px，CJK 16px） */
static int txt_w(const char *s)
{
    int w = 0;
    if (s == NULL) return 0;
    while (*s != '\0') {
        unsigned char c = (unsigned char)*s;
        if (c < 0x80) {
            w += 8;
            s++;
        } else if ((c & 0xF0) == 0xE0) {   /* 3 字节 UTF-8 */
            w += 16;
            s += 3;
        } else {
            s++;
            w += 8;
        }
    }
    return w;
}

/** 绘制电池图标：外框 16×12 + 右侧极性帽，内部 1~4 格电量 */
static void draw_battery_icon(int x, int y, uint8_t level)
{
    if (level > 4) level = 4;

    /* 外框 */
    for (int i = 0; i < 16; i++) {
        fb_set_pixel(x + i, y);
        fb_set_pixel(x + i, y + 11);
    }
    for (int i = 0; i < 12; i++) {
        fb_set_pixel(x, y + i);
        fb_set_pixel(x + 15, y + i);
    }
    /* 极性帽 */
    for (int i = 0; i < 3; i++) {
        for (int j = 3; j <= 8; j++) {
            fb_set_pixel(x + 16 + i, y + j);
        }
    }
    /* 电量格：3px 宽 × 8px 高，间隔 1px */
    for (uint8_t i = 0; i < level; i++) {
        for (int dx = 0; dx < 3; dx++) {
            for (int dy = 2; dy <= 9; dy++) {
                fb_set_pixel(x + 2 + 4 * (int)i + dx, y + dy);
            }
        }
    }
}

/** 绘制 4×4 按键指示方块：按下实心，未按空心 */
static void draw_key_block(int x, int y, bool pressed)
{
    if (pressed) {
        for (int dx = 0; dx < 4; dx++) {
            for (int dy = 0; dy < 4; dy++) {
                fb_set_pixel(x + dx, y + dy);
            }
        }
    } else {
        for (int dx = 0; dx < 4; dx++) {
            fb_set_pixel(x + dx, y);
            fb_set_pixel(x + dx, y + 3);
        }
        for (int dy = 0; dy < 4; dy++) {
            fb_set_pixel(x, y + dy);
            fb_set_pixel(x + 3, y + dy);
        }
    }
}

/* ==================== I2C 写入 ==================== */

static void write_cmd(uint8_t cmd)
{
    if (s_dev == NULL) {
        ESP_LOGE(TAG, "write_cmd: device not initialized");
        return;
    }
    uint8_t buf[2] = { 0x00, cmd };   /* 控制字节 0x00 = 命令 */
    esp_err_t err = i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TRANS_TIMEOUT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "write_cmd 0x%02X failed: %s", cmd, esp_err_to_name(err));
    }
}

/**
 * @brief 页寻址写一页数据（128 字节，列地址偏移 2）
 */
static void write_page_data(uint8_t page, const uint8_t *data)
{
    write_cmd((uint8_t)(0xB0 | (page & 0x07)));  /* 设置页地址 */
    write_cmd(0x02);                             /* 低列地址 = 2（SH1106 列偏移） */
    write_cmd(0x10);                             /* 高列地址 = 0 */

    uint8_t buf[OLED_WIDTH + 1];
    buf[0] = 0x40;                               /* 控制字节 0x40 = 数据 */
    memcpy(&buf[1], data, OLED_WIDTH);

    esp_err_t err = i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TRANS_TIMEOUT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "write page %u failed: %s", page, esp_err_to_name(err));
    }
}

/* ==================== 对外接口 ==================== */

void oled_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port   = I2C_NUM_0,
        .sda_io_num = PIN_OLED_SDA,
        .scl_io_num = PIN_OLED_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t bus = NULL;
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = OLED_I2C_ADDR,
        .scl_speed_hz    = I2C_CLK_HZ,
    };
    err = i2c_master_bus_add_device(bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_device failed: %s", esp_err_to_name(err));
        return;
    }

    /* SH1106 专用初始化序列（注意：SH1106 与 SSD1306 命令集有差异——
       0x8D/0x20 是 SSD1306 专用，SH1106 无此命令；SH1106 的 DC-DC 电荷泵是 0xAD 0x8B。
       发送错误命令会导致显示错乱/花屏，这是此前"字符全错"的根因） */
    write_cmd(0xAE);       /* display off */
    write_cmd(0xD5); write_cmd(0x80);  /* 时钟分频 */
    write_cmd(0xA8); write_cmd(0x3F);  /* 复用比 64 */
    write_cmd(0xD3); write_cmd(0x00);  /* 显示偏移 0 */
    write_cmd(0x40);       /* 起始行 0 */
    write_cmd(0xAD); write_cmd(0x8B);  /* SH1106 DC-DC 电荷泵开启 */
    write_cmd(0xA1);       /* 段重映射（132 列，128 面板右对齐） */
    write_cmd(0xC8);       /* COM 扫描方向重映射 */
    write_cmd(0xDA); write_cmd(0x12);  /* COM 引脚配置 */
    write_cmd(0x81); write_cmd(0xCF);  /* 对比度 */
    write_cmd(0xD9); write_cmd(0xF1);  /* 预充电 */
    write_cmd(0xDB); write_cmd(0x40);  /* VCOM */
    write_cmd(0xA4);       /* RAM 内容显示 */
    write_cmd(0xA6);       /* 正常显示 */
    write_cmd(0xAF);       /* display on */

    memset(s_fb, 0x00, sizeof(s_fb));
    oled_refresh();

    ESP_LOGI(TAG, "oled init ok (SH1106, I2C 0x%02X)", OLED_I2C_ADDR);
}

void oled_clear(void)
{
    memset(s_fb, 0x00, sizeof(s_fb));
}

void oled_refresh(void)
{
    if (s_dev == NULL) {
        ESP_LOGE(TAG, "refresh: device not initialized");
        return;
    }
    for (int page = 0; page < OLED_PAGES; page++) {
        write_page_data((uint8_t)page, s_fb[page]);
    }
}

void oled_show_text_line(uint8_t line, const char *text)
{
    if (line >= OLED_PAGES) {
        ESP_LOGE(TAG, "show_text_line: line=%u out of range", line);
        return;
    }
    clear_line_row((int)line * 8);
    draw_str(0, (int)line * 8, text);
}

/* 主界面布局（中文 16x16 + 半宽 8x16）：4 行 × 16px 高，铺满 64px 全屏。
   设计目标：
   - 标签列统一左对齐 x=0；速度/位置/动作的值统一右对齐到 RIGHT=120。
   - 圈数行拆成左右两段：左侧"圈:<lap>"，右侧"动作:<动作>"右对齐。
   - 右上角电池图标（外框+极性帽+1~4格）。
   - 最右列 4 个 4×4 按键方块（KEY1~4，x=122），按下实心/未按空心。
   ┌──────────────────────────────┐
   │ 状态:▶停止      [电池]  □     │
   │ 速度:           0 Hz     □     │
   │ 位置:           0 脉冲   □     │
   │ 圈:0     动作:停止      □     │
   └──────────────────────────────┘ */

#define OLED_RIGHT_EDGE 120   /* 值右对齐边界，右侧留 8px 给按键方块 */

void oled_show_main(const char *state_str, uint32_t speed_hz, int32_t pos_pulses,
                    uint32_t lap, const char *action_str,
                    uint8_t batt_level, uint8_t key_pressed)
{
    char buf[32];

    if (state_str == NULL) state_str = "待命";
    if (action_str == NULL) action_str = "待命";

    /* 全屏重绘（缓冲内完成，无闪烁） */
    memset(s_fb, 0x00, sizeof(s_fb));

    /* ---- 第 0 行（y=0）：状态:▶<状态> + 右上角电池图标 ----
       "状态:▶"=56px，状态值从 x=56 起；电池图标固定 x=100~118（含极性帽），
       与右侧按键方块 x=122 不重叠。 */
    draw_str_utf8(0, 0, "状态:▶");
    draw_str_utf8(56, 0, state_str);
    draw_battery_icon(100, 2, batt_level);

    /* ---- 第 1 行（y=16）：速度: <数值> Hz（右对齐到 RIGHT） ---- */
    draw_str_utf8(0, 16, "速度:");
    snprintf(buf, sizeof(buf), "%lu Hz", (unsigned long)speed_hz);
    draw_str_utf8(OLED_RIGHT_EDGE - txt_w(buf), 16, buf);

    /* ---- 第 2 行（y=32）：位置: <数值> 脉冲（右对齐到 RIGHT） ---- */
    draw_str_utf8(0, 32, "位置:");
    snprintf(buf, sizeof(buf), "%ld 脉冲", (long)pos_pulses);
    draw_str_utf8(OLED_RIGHT_EDGE - txt_w(buf), 32, buf);

    /* ---- 第 3 行（y=48）：左侧"圈:<lap>" + 右侧"动作:<动作>"右对齐 ----
       "圈:"=24px，lap 从 x=24 起；动作整体右对齐到 RIGHT，若 lap 位数多则
       自动右移避免重叠。 */
    draw_str_utf8(0, 48, "圈:");
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)lap);
    draw_str_utf8(24, 48, buf);

    char act_buf[16];
    snprintf(act_buf, sizeof(act_buf), "动作:%s", action_str);
    int aw = txt_w(act_buf);
    int ax = OLED_RIGHT_EDGE - aw;
    int lap_end = 24 + txt_w(buf);
    if (ax < lap_end + 8) {
        ax = lap_end + 8;          /* lap 位数多 → 动作整体右移，保证 8px 间距 */
    }
    if (ax + aw > 128) {
        ax = 128 - aw;             /* 极端超宽兜底 */
    }
    draw_str_utf8(ax, 48, act_buf);

    /* ---- 最右列：4 个按键方块（KEY1~4，x=122） ---- */
    draw_key_block(122, 2,  (key_pressed & (1u << 0)) != 0);
    draw_key_block(122, 18, (key_pressed & (1u << 1)) != 0);
    draw_key_block(122, 34, (key_pressed & (1u << 2)) != 0);
    draw_key_block(122, 50, (key_pressed & (1u << 3)) != 0);
}
