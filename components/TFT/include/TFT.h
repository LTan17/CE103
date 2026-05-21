#ifndef TFT_H
#define TFT_H

#include "TFT_spi.h"
#include "TFT_gpio.h"
#include "fonts.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdint.h>
#include <stdbool.h>

//SCREEN ORIENTATION  (landscape 320×240)
#define TFT_MADCTL_MY  0x80
#define TFT_MADCTL_MX  0x40
#define TFT_MADCTL_MV  0x20
#define TFT_MADCTL_ML  0x10
#define TFT_MADCTL_RGB 0x00
#define TFT_MADCTL_BGR 0x08
#define TFT_MADCTL_MH  0x04

#define TFT_SPI_PORT spi
extern spi_device_handle_t TFT_SPI_PORT;

#define TFT_WIDTH    320
#define TFT_HEIGHT   240
#define TFT_ROTATION (TFT_MADCTL_MX | TFT_MADCTL_MY | TFT_MADCTL_MV | TFT_MADCTL_BGR)

//COLOR PALETTE  (RGB565)
#define TFT_BLACK    0x0000u
#define TFT_BLUE     0x001Fu
#define TFT_RED      0xF800u
#define TFT_GREEN    0x07E0u
#define TFT_CYAN     0x07FFu
#define TFT_MAGENTA  0xF81Fu
#define TFT_YELLOW   0xFFE0u
#define TFT_WHITE    0xFFFFu
#define TFT_GRAY     0x8410u   // mid gray   
#define TFT_LGRAY    0xC618u   // light gray (chrome)  
#define TFT_DGRAY    0x3186u   // dark gray (box fill) 
#define TFT_ORANGE   0xFD20u

#define TFT_COLOR565(r,g,b) \
    (((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) | ((b & 0xF8u) >> 3))

#define SPEEDO_MAX_VALUE   200.0f

//Core 
void TFT_Unselect(void);
void TFT_Init(void);
void TFT_DrawPixel(uint16_t x, uint16_t y, uint16_t color);
void TFT_FillRectangle(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void TFT_FillScreen(uint16_t color);
void TFT_InvertColors(bool invert);

// Extended drawing (new) 
void TFT_WriteColumn(uint16_t x, uint16_t y, const uint16_t *buf, uint16_t len);
void TFT_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color);
void TFT_DrawCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color);
void TFT_FillCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color);
void TFT_WriteString_Solid(uint16_t x, uint16_t y, const char *str,
                            FontDef font, uint16_t fg, uint16_t bg);

//Kept for backward compatibility
void TFT_DrawImage_Standard(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                             const uint16_t *data);
void TFT_WriteString_Transparent(uint16_t x, uint16_t y, const char *str,
                                  FontDef font, uint16_t color,
                                  const uint16_t *bg_image);

//Main UI entry point
void update_display(float current_speed, float target_speed,
                    float kP, float kI, float kD);

#endif // TFT_H
void TFT_ResetUI(void);