#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "TFT.h"

#ifndef M_PI
#define M_PI 3.14159265358979f
#endif

//SPEEDOMETER GEOMETRY  (pixels)
#define SP_CX         125
#define SP_CY         117
#define SP_R_CHROME   108
#define SP_R_BG       103
#define SP_R_ARC_O    101
#define SP_R_ARC_I     97
#define SP_R_MAJ_O    100
#define SP_R_MAJ_I     79
#define SP_R_MED_O     97
#define SP_R_MED_I     89
#define SP_R_NUM       67
#define SP_R_NEEDLE    83
#define SP_R_TAIL      13
#define SP_R_HUB        7
#define SP_START      210.0f
#define SP_SWEEP      240.0f

#define SP_N_MAJ   6
static const float     sp_maj_v[SP_N_MAJ]   = {  0,  40,  80, 120, 160, 200};
static const char     *sp_maj_lbl[SP_N_MAJ] = {"0","40","80","120","160","200"};
#define SP_N_MED   5
static const float     sp_med_v[SP_N_MED]   = { 20,  60, 100, 140, 180};

//RIGHT PANEL & DIGITAL SPEED BOX
#define RP_X0   254
#define RP_W     66
#define RP_Y_TITLE1    8
#define RP_Y_TITLE2   20
#define RP_Y_DIV1     32
#define RP_Y_TGT_LBL  36
#define RP_Y_DIV2     68
#define RP_Y_GAIN_LBL 72
#define RP_Y_DIV3     84
#define RP_Y_TGT_VAL  47
#define RP_Y_KP       88
#define RP_Y_KI      101
#define RP_Y_KD      114

#define DBOX_X    88
#define DBOX_Y   145
#define DBOX_W    74
#define DBOX_H    25

//CANVAS MEMORY BUFFER (VÙNG RAM ẢO CHO ĐỒNG HỒ)
#define CANVAS_X 16
#define CANVAS_Y 8
#define CANVAS_W 220
#define CANVAS_H 220

static uint16_t *gauge_canvas = NULL;
static uint8_t s_initialized = 0;

static void TFT_Select(void)   { gpio_set_level(TFT_CS, 0); }
void        TFT_Unselect(void) { gpio_set_level(TFT_CS, 1); }

static void TFT_Reset(void) {
    gpio_set_level(TFT_RES, 0);
    vTaskDelay(pdMS_TO_TICKS(120));
    gpio_set_level(TFT_RES, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
}

static void TFT_WriteCommand(uint8_t cmd) {
    gpio_set_level(TFT_DC, 0);
    TFT_SPI_transmit(&cmd, 1);
}

static void TFT_WriteData(uint8_t *buff, size_t sz) {
    gpio_set_level(TFT_DC, 1);
    while (sz > 0) {
        size_t n = (sz > 1024u) ? 1024u : sz;
        TFT_SPI_transmit(buff, n);
        sz -= n;  buff += n;
    }
}

static void TFT_SetAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    TFT_WriteCommand(0x2A);
    { uint8_t d[] = {x0>>8, x0&0xFF, x1>>8, x1&0xFF}; TFT_WriteData(d, 4); }
    TFT_WriteCommand(0x2B);
    { uint8_t d[] = {y0>>8, y0&0xFF, y1>>8, y1&0xFF}; TFT_WriteData(d, 4); }
    TFT_WriteCommand(0x2C);
}

//HÀM VẼ TRONG RAM ẢO (KHÔNG CHỚP MÀN HÌNH)
static inline void _c_px(int16_t x, int16_t y, uint16_t c) {
    int cx = x - CANVAS_X;
    int cy = y - CANVAS_Y;
    if (cx >= 0 && cx < CANVAS_W && cy >= 0 && cy < CANVAS_H) {
        // Đảo byte màu sắc chuẩn bị sẵn cho truyền SPI DMA
        gauge_canvas[cy * CANVAS_W + cx] = (c >> 8) | (c << 8);
    }
}

static void _c_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
    for (int16_t j = 0; j < h; j++) {
        for (int16_t i = 0; i < w; i++) _c_px(x + i, y + j, c);
    }
}

static void _c_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t c) {
    int16_t dx = (int16_t)abs(x1 - x0), dy = (int16_t)abs(y1 - y0);
    int16_t sx = (x0 < x1) ? 1 : -1, sy = (y0 < y1) ? 1 : -1;
    int16_t err = dx - dy;
    for (;;) {
        _c_px(x0, y0, c);
        if (x0 == x1 && y0 == y1) break;
        int16_t e2 = (int16_t)(2 * err);
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 <  dx) { err += dx; y0 += sy; }
    }
}

static void _c_fcircle(int16_t cx, int16_t cy, int16_t r, uint16_t c) {
    for (int16_t dy = -r; dy <= r; dy++) {
        int16_t dx = (int16_t)sqrtf((float)(r * r - dy * dy));
        _c_rect(cx - dx, cy + dy, 2 * dx + 1, 1, c);
    }
}

static void _c_ocircle(int16_t cx, int16_t cy, int16_t r, uint16_t c) {
    int16_t x = 0, y = r, d = 1 - r;
    while (x <= y) {
        _c_px(cx+x, cy+y, c); _c_px(cx-x, cy+y, c);
        _c_px(cx+x, cy-y, c); _c_px(cx-x, cy-y, c);
        _c_px(cx+y, cy+x, c); _c_px(cx-y, cy+x, c);
        _c_px(cx+y, cy-x, c); _c_px(cx-y, cy-x, c);
        x++;
        if (d < 0) d += 2 * x + 1;
        else       { y--;  d += 2 * (x - y) + 1; }
    }
}

static void _c_str_trans(uint16_t x, uint16_t y, const char *s, FontDef f, uint16_t fg) {
    while (*s) {
        char ch = *s;
        if (ch >= 32 && ch <= 126) {
            for (uint16_t i = 0; i < f.height; i++) {
                uint16_t row = f.data[(ch - 32) * f.height + i];
                for (uint16_t j = 0; j < f.width; j++) {
                    if ((row << j) & 0x8000u) _c_px(x + j, y + i, fg);
                }
            }
        }
        x += f.width;
        s++;
    }
}

//MATH HELPERS
static void _polar(float r, float deg, int16_t *ox, int16_t *oy) {
    float rad = deg * (M_PI / 180.0f);
    *ox = SP_CX + (int16_t)(r * cosf(rad) + 0.5f);
    *oy = SP_CY - (int16_t)(r * sinf(rad) + 0.5f);
}

static float _v2a(float v) {
    if (v < 0.0f)             v = 0.0f;
    if (v > SPEEDO_MAX_VALUE) v = SPEEDO_MAX_VALUE;
    return SP_START - (v / SPEEDO_MAX_VALUE) * SP_SWEEP;
}

//RENDER TỔNG HỢP GIAO DIỆN VÀO RAM ẢO
static void _draw_gauge_to_canvas(float current_speed, float target_speed) {
    // 1. Xóa sạch RAM Canvas bằng màu Đen
    memset(gauge_canvas, 0x00, CANVAS_W * CANVAS_H * 2);

    // 2. Viền Chrome
    _c_ocircle(SP_CX, SP_CY, SP_R_CHROME,     TFT_WHITE);
    _c_ocircle(SP_CX, SP_CY, SP_R_CHROME - 1, TFT_LGRAY);
    _c_ocircle(SP_CX, SP_CY, SP_R_CHROME - 2, TFT_GRAY);
    _c_ocircle(SP_CX, SP_CY, SP_R_CHROME - 3, TFT_LGRAY);
    _c_ocircle(SP_CX, SP_CY, SP_R_CHROME - 4, TFT_DGRAY);

    // 3. Vòng cung màu (Xanh -> Đỏ)
    for (float d = SP_START; d >= (SP_START - SP_SWEEP); d -= 1.5f) {
        float pct = (SP_START - d) / SP_SWEEP;
        uint16_t c = (pct < 0.50f) ? TFT_GREEN : (pct < 0.75f) ? TFT_YELLOW : TFT_RED;
        int16_t x0, y0, x1, y1;
        _polar(SP_R_ARC_I, d, &x0, &y0);
        _polar(SP_R_ARC_O, d, &x1, &y1);
        _c_line(x0, y0, x1, y1, c);
    }

    // 4. Vạch số mốc lớn
    for (int i = 0; i < SP_N_MAJ; i++) {
        float deg = _v2a(sp_maj_v[i]);
        int16_t x0, y0, x1, y1;
        _polar(SP_R_MAJ_O, deg, &x0, &y0);
        _polar(SP_R_MAJ_I, deg, &x1, &y1);
        
        // Vẽ vạch nét chính
        _c_line(x0, y0, x1, y1, TFT_WHITE);
        
        // Thuật toán làm dày chuẩn xác (không dùng lượng giác để tránh lỗi mất nét)
        int16_t dx = abs(x1 - x0);
        int16_t dy = abs(y1 - y0);
        int16_t px = (dy > dx) ? 1 : 0; 
        int16_t py = (dx >= dy) ? 1 : 0; 
        
        // Vẽ thêm 2 nét phụ ốp sát vào nét chính
        _c_line(x0 + px, y0 + py, x1 + px, y1 + py, TFT_WHITE);
        _c_line(x0 - px, y0 - py, x1 - px, y1 - py, TFT_WHITE);

        // Vẽ chữ số mốc
        int16_t lx, ly;
        _polar(SP_R_NUM, deg, &lx, &ly);
        int16_t lw = (int16_t)(strlen(sp_maj_lbl[i]) * Font_7x10.width);
        _c_str_trans(lx - lw/2, ly - Font_7x10.height/2, sp_maj_lbl[i], Font_7x10, TFT_WHITE);
    }

    // 5. Vạch chia nhỏ
    for (int i = 0; i < SP_N_MED; i++) {
        float deg = _v2a(sp_med_v[i]);
        int16_t x0, y0, x1, y1;
        _polar(SP_R_MED_O, deg, &x0, &y0);
        _polar(SP_R_MED_I, deg, &x1, &y1);
        _c_line(x0, y0, x1, y1, TFT_LGRAY);
    }

    // 6. Vạch đích Target (Màu cam) - Đã được làm to và dày hơn
    // Vòng lặp offset góc từ -1.0 đến 1.0 độ (Mỗi bước 0.5 độ) để tạo bề dày hoàn hảo
    for (float offset = -0.5f; offset <= 0.5f; offset += 0.5f) {
        float tgt_rad = (_v2a(target_speed) + offset) * (M_PI / 180.0f);
        
        // Chiều dài: Kéo dài sâu vào trong (SP_R_ARC_I - 8) và vươn hẳn ra ngoài (SP_R_ARC_O + 10)
        int16_t nx1 = SP_CX + (int16_t)((SP_R_ARC_I - 8) * cosf(tgt_rad) + 0.5f);
        int16_t ny1 = SP_CY - (int16_t)((SP_R_ARC_I - 8) * sinf(tgt_rad) + 0.5f);
        int16_t nx2 = SP_CX + (int16_t)((SP_R_ARC_O + 10) * cosf(tgt_rad) + 0.5f);
        int16_t ny2 = SP_CY - (int16_t)((SP_R_ARC_O + 10) * sinf(tgt_rad) + 0.5f);
        
        _c_line(nx1, ny1, nx2, ny2, TFT_ORANGE);
    }

    // Chữ rpm & current rpm
    _c_str_trans(SP_CX - (3 * Font_7x10.width)/2, SP_CY - 28, "rpm", Font_7x10, TFT_LGRAY);
    _c_str_trans(SP_CX - (11 * Font_7x10.width)/2, DBOX_Y + DBOX_H + 4, "current rpm", Font_7x10, TFT_LGRAY);

    // 7. Bảng hiện tốc độ số
    _c_rect(DBOX_X, DBOX_Y, DBOX_W, DBOX_H, TFT_DGRAY);
    _c_rect(DBOX_X, DBOX_Y, DBOX_W, 1, TFT_GRAY);
    _c_rect(DBOX_X, DBOX_Y+DBOX_H-1, DBOX_W, 1, TFT_GRAY);
    _c_rect(DBOX_X, DBOX_Y, 1, DBOX_H, TFT_GRAY);
    _c_rect(DBOX_X+DBOX_W-1, DBOX_Y, 1, DBOX_H, TFT_GRAY);

    char buf[16];
    snprintf(buf, sizeof(buf), "%5.1f", current_speed);
    uint16_t val_x = (uint16_t)(DBOX_X + (DBOX_W - 5 * Font_11x18.width) / 2);
    uint16_t val_y = (uint16_t)(DBOX_Y + (DBOX_H - Font_11x18.height) / 2);
    _c_str_trans(val_x, val_y, buf, Font_11x18, TFT_WHITE);

    // 8. VẼ KIM ĐỒNG HỒ (Màu Đỏ)
    float rad = _v2a(current_speed) * (M_PI / 180.0f);
    float ca = cosf(rad), sa = sinf(rad);
    int16_t tip_x = SP_CX + (int16_t)(SP_R_NEEDLE * ca + 0.5f);
    int16_t tip_y = SP_CY - (int16_t)(SP_R_NEEDLE * sa + 0.5f);
    int16_t tail_x = SP_CX - (int16_t)(SP_R_TAIL * ca + 0.5f);
    int16_t tail_y = SP_CY + (int16_t)(SP_R_TAIL * sa + 0.5f);
    _c_line(tail_x, tail_y, tip_x, tip_y, TFT_RED);
    _c_line(tail_x+1, tail_y, tip_x+1, tip_y, TFT_RED);
    _c_line(tail_x-1, tail_y, tip_x-1, tip_y, TFT_RED);
    _c_line(tail_x, tail_y+1, tip_x, tip_y+1, TFT_RED);
    _c_line(tail_x, tail_y-1, tip_x, tip_y-1, TFT_RED);

    // 9. Cục ốc trung tâm
    _c_fcircle(SP_CX, SP_CY, SP_R_HUB, TFT_GRAY);
    _c_ocircle(SP_CX, SP_CY, SP_R_HUB, TFT_LGRAY);
}

void TFT_Init(void) {
    TFT_Select();
    TFT_Reset();
    TFT_WriteCommand(0x01);
    vTaskDelay(pdMS_TO_TICKS(150));
    TFT_WriteCommand(0xCB); { uint8_t d[]={0x39,0x2C,0x00,0x34,0x02}; TFT_WriteData(d,5); }
    TFT_WriteCommand(0xCF); { uint8_t d[]={0x00,0xC1,0x30};           TFT_WriteData(d,3); }
    TFT_WriteCommand(0xE8); { uint8_t d[]={0x85,0x00,0x78};           TFT_WriteData(d,3); }
    TFT_WriteCommand(0xEA); { uint8_t d[]={0x00,0x00};                TFT_WriteData(d,2); }
    TFT_WriteCommand(0xED); { uint8_t d[]={0x64,0x03,0x12,0x81};      TFT_WriteData(d,4); }
    TFT_WriteCommand(0xF7); { uint8_t d[]={0x20};                     TFT_WriteData(d,1); }
    TFT_WriteCommand(0xC0); { uint8_t d[]={0x23};                     TFT_WriteData(d,1); }
    TFT_WriteCommand(0xC1); { uint8_t d[]={0x10};                     TFT_WriteData(d,1); }
    TFT_WriteCommand(0xC5); { uint8_t d[]={0x3E,0x28};                TFT_WriteData(d,2); }
    TFT_WriteCommand(0xC7); { uint8_t d[]={0x86};                     TFT_WriteData(d,1); }
    TFT_WriteCommand(0x36); { uint8_t d[]={TFT_ROTATION};             TFT_WriteData(d,1); }
    TFT_WriteCommand(0x3A); { uint8_t d[]={0x55};                     TFT_WriteData(d,1); }
    TFT_WriteCommand(0xB1); { uint8_t d[]={0x00,0x18};                TFT_WriteData(d,2); }
    TFT_WriteCommand(0xB6); { uint8_t d[]={0x08,0x82,0x27};           TFT_WriteData(d,3); }
    TFT_WriteCommand(0xF2); { uint8_t d[]={0x00};                     TFT_WriteData(d,1); }
    TFT_WriteCommand(0x26); { uint8_t d[]={0x01};                     TFT_WriteData(d,1); }
    TFT_WriteCommand(0xE0); { uint8_t d[]={0x0F,0x31,0x2B,0x0C,0x0E,0x08,0x4E,0xF1,0x37,0x07,0x10,0x03,0x0E,0x09,0x00}; TFT_WriteData(d,15); }
    TFT_WriteCommand(0xE1); { uint8_t d[]={0x00,0x0E,0x14,0x03,0x11,0x07,0x31,0xC1,0x48,0x08,0x0F,0x0C,0x31,0x36,0x0F}; TFT_WriteData(d,15); }
    TFT_WriteCommand(0x11); vTaskDelay(pdMS_TO_TICKS(120));
    TFT_WriteCommand(0x29);
    TFT_Unselect();
}

static void _px(int16_t x, int16_t y, uint16_t c) {
    if (x < 0 || x >= TFT_WIDTH || y < 0 || y >= TFT_HEIGHT) return;
    TFT_SetAddressWindow(x, y, x, y);
    uint8_t d[2] = {c >> 8, c & 0xFF};
    gpio_set_level(TFT_DC, 1);
    TFT_SPI_transmit(d, 2);
}

void TFT_DrawPixel(uint16_t x, uint16_t y, uint16_t color) { TFT_Select(); _px(x, y, color); TFT_Unselect(); }

void TFT_FillRectangle(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    if (!w || !h || x >= TFT_WIDTH || y >= TFT_HEIGHT) return;
    if (x + w > TFT_WIDTH)  w = TFT_WIDTH  - x;
    if (y + h > TFT_HEIGHT) h = TFT_HEIGHT - y;
    TFT_Select();
    TFT_SetAddressWindow(x, y, x+w-1, y+h-1);
    uint8_t pix[] = {color >> 8, color & 0xFF};
    uint8_t *line = (uint8_t *)malloc((size_t)w * 2);
    if (!line) { TFT_Unselect(); return; }
    for (uint16_t i = 0; i < w; i++) memcpy(line + i*2, pix, 2);
    gpio_set_level(TFT_DC, 1);
    for (uint16_t j = h; j > 0; j--) TFT_SPI_transmit(line, (size_t)w * 2);
    free(line);
    TFT_Unselect();
}

void TFT_FillScreen(uint16_t color) { TFT_FillRectangle(0, 0, TFT_WIDTH, TFT_HEIGHT, color); }
void TFT_InvertColors(bool invert) { TFT_Select(); TFT_WriteCommand(invert ? 0x21 : 0x20); TFT_Unselect(); }

void TFT_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) {
    TFT_Select();
    int16_t dx = abs(x1 - x0), dy = abs(y1 - y0);
    int16_t sx = (x0 < x1) ? 1 : -1, sy = (y0 < y1) ? 1 : -1;
    int16_t err = dx - dy;
    for (;;) {
        _px(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int16_t e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 <  dx) { err += dx; y0 += sy; }
    }
    TFT_Unselect();
}
void TFT_DrawCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {}
void TFT_FillCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color) {}

void TFT_WriteString_Solid(uint16_t x, uint16_t y, const char *s, FontDef f, uint16_t fg, uint16_t bg) {
    TFT_Select();
    while (*s) {
        char ch = *s; if (ch < 32 || ch > 126) ch = '?';
        TFT_SetAddressWindow(x, y, x + f.width - 1, y + f.height - 1);
        gpio_set_level(TFT_DC, 1);
        uint8_t buf[32];
        for (uint16_t i = 0; i < f.height; i++) {
            uint16_t row = f.data[(ch - 32) * f.height + i];
            for (uint16_t j = 0; j < f.width; j++) {
                uint16_t px = ((row << j) & 0x8000u) ? fg : bg;
                buf[j*2] = px >> 8; buf[j*2+1] = px & 0xFF;
            }
            TFT_SPI_transmit(buf, f.width * 2);
        }
        x += f.width; s++;
    }
    TFT_Unselect();
}

void TFT_ResetUI(void) {
    s_initialized = 0;
}

void TFT_WriteColumn(uint16_t x, uint16_t y, const uint16_t *buf, uint16_t len) {
    if (x >= TFT_WIDTH || y + len > TFT_HEIGHT) return;
    TFT_Select();
    TFT_SetAddressWindow(x, y, x, (uint16_t)(y + len - 1));
    static uint8_t byte_buf[480]; 
    for (uint16_t i = 0; i < len; i++) {
        byte_buf[i * 2]     = (uint8_t)(buf[i] >> 8);
        byte_buf[i * 2 + 1] = (uint8_t)(buf[i] & 0xFF);
    }
    gpio_set_level(TFT_DC, 1);
    TFT_SPI_transmit(byte_buf, (size_t)len * 2);
    TFT_Unselect();
}

void TFT_DrawImage_Standard(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *data) {}
void TFT_WriteString_Transparent(uint16_t x, uint16_t y, const char *str, FontDef font, uint16_t color, const uint16_t *bg_image) {}

//update_display()  —  TỐI ƯU HÓA HOÀN TOÀN KHÔNG CHỚP NHÁY
void update_display(float current_speed, float target_speed, float kP, float kI, float kD)
{
    static float s_prev_disp_speed = -999.0f;
    char buf[20];

    //tạo giao diện tĩnh 1 lần 
    if (!s_initialized) {
        // Cấp phát 95KB RAM ảo nếu chưa có
        if (!gauge_canvas) {
            gauge_canvas = (uint16_t *)malloc(CANVAS_W * CANVAS_H * sizeof(uint16_t));
            if (!gauge_canvas) {
                printf("Cảnh báo: Hết RAM để tạo vùng nhớ ảo Canvas!\n");
                return; 
            }
        }
        
        TFT_FillScreen(TFT_BLACK);
        
        // Vẽ phần tĩnh bên Panel phải trực tiếp ra màn hình
        TFT_FillRectangle(RP_X0 - 3, 0, 3, TFT_HEIGHT, TFT_DGRAY);
        TFT_WriteString_Solid(RP_X0 + (RP_W - 3*Font_7x10.width)/2, RP_Y_TITLE1, "PID", Font_7x10, TFT_CYAN, TFT_BLACK);
        TFT_WriteString_Solid(RP_X0 + (RP_W - 4*Font_7x10.width)/2, RP_Y_TITLE2, "CTRL", Font_7x10, TFT_CYAN, TFT_BLACK);
        TFT_FillRectangle(RP_X0, RP_Y_DIV1, RP_W, 1, TFT_DGRAY);
        TFT_WriteString_Solid(RP_X0 + (RP_W - 6*Font_7x10.width)/2, RP_Y_TGT_LBL, "TARGET", Font_7x10, TFT_LGRAY, TFT_BLACK);
        TFT_FillRectangle(RP_X0, RP_Y_DIV2, RP_W, 1, TFT_DGRAY);
        TFT_WriteString_Solid(RP_X0 + (RP_W - 5*Font_7x10.width)/2, RP_Y_GAIN_LBL, "GAINS", Font_7x10, TFT_LGRAY, TFT_BLACK);
        TFT_FillRectangle(RP_X0, RP_Y_DIV3, RP_W, 1, TFT_DGRAY);
        
        s_initialized = 1;
    }

    // ĐỔ DỮ LIỆU ĐỒNG HỒ TỪ RAM RA MÀN HÌNH (Chỉ khi tốc độ thay đổi đáng kể)
    if (fabs(current_speed - s_prev_disp_speed) >= 0.1f) {
        // Vẽ toàn bộ vào RAM (CPU tính toán chưa tới 2ms)
        _draw_gauge_to_canvas(current_speed, target_speed);

        // Đổ toàn bộ mảng RAM xuống màn hình qua SPI 1 phát duy nhất (Zero Flicker!)
        TFT_Select();
        TFT_SetAddressWindow(CANVAS_X, CANVAS_Y, CANVAS_X + CANVAS_W - 1, CANVAS_Y + CANVAS_H - 1);
        TFT_WriteData((uint8_t*)gauge_canvas, CANVAS_W * CANVAS_H * 2);
        TFT_Unselect();
        
        s_prev_disp_speed = current_speed;
    }

    // CẬP NHẬT CHỮ BẢNG BÊN PHẢI TRỰC TIẾP (Bảng này không đè lên kim nên không bị chớp)
    snprintf(buf, sizeof(buf), "%5.1f", target_speed);
    TFT_WriteString_Solid(RP_X0 + (RP_W - 5 * Font_11x18.width) / 2, RP_Y_TGT_VAL, buf, Font_11x18, TFT_WHITE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "kP:%5.2f", kP);
    TFT_WriteString_Solid(RP_X0 + 2, RP_Y_KP, buf, Font_7x10, TFT_YELLOW, TFT_BLACK);
    snprintf(buf, sizeof(buf), "kI:%5.2f", kI);
    TFT_WriteString_Solid(RP_X0 + 2, RP_Y_KI, buf, Font_7x10, TFT_YELLOW, TFT_BLACK);
    snprintf(buf, sizeof(buf), "kD:%5.2f", kD);
    TFT_WriteString_Solid(RP_X0 + 2, RP_Y_KD, buf, Font_7x10, TFT_YELLOW, TFT_BLACK);
}