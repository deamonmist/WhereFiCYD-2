// WhereFiCYD-2 display setup for TFT_eSPI (E32R28T 2.8" CYD, ILI9341).
// Copy this file over  Documents/Arduino/libraries/TFT_eSPI/User_Setup.h
// Both boards use the same file.

#define USER_SETUP_INFO "WhereFiCYD-2 ILI9341"
#define USER_SETUP_LOADED

#define ILI9341_DRIVER          // if colours look inverted, use ILI9341_2_DRIVER instead
#define TFT_WIDTH  240
#define TFT_HEIGHT 320

#define TFT_MISO 12
#define TFT_MOSI 13
#define TFT_SCLK 14
#define TFT_CS   15
#define TFT_DC    2
#define TFT_RST  -1             // tied to the board reset
#define TFT_BL   21
#define TFT_BACKLIGHT_ON HIGH
#define USE_HSPI_PORT

// ESP32 Arduino core 4.x removed these two older names that TFT_eSPI 2.5.x uses.
#ifndef HSPI_HOST
#define HSPI_HOST SPI2_HOST
#endif
#ifndef VSPI_HOST
#define VSPI_HOST SPI3_HOST
#endif

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_GFXFF
#define SMOOTH_FONT

#define SPI_FREQUENCY       40000000
#define SPI_READ_FREQUENCY  16000000
#define DISABLE_ALL_LIBRARY_WARNINGS
