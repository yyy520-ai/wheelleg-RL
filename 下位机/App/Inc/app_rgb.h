#ifndef  __RGB_H
#define __RGB_H

#include "stdint.h"

/* WS2812B f=800k, T=1.25us ,Arr=209*/
#define ONE_PULSE           (143)
#define ZERO_PULSE          (67)
#define RESET_PULSE         (9000)
#define LED_NUMS            (8)
#define LED_DATA_LEN        (24)
#define DEFAULT_BRIGHTNESS  (100)
#define SATURATION          (100)
#define WS2812_DATA_LEN (RESET_PULSE + LED_NUMS * LED_DATA_LEN)
#define LOOP_ALL for(size_t i = 0; i < LED_NUMS; i++)

#define RED 0
#define YELLOW 60
#define GREEN 120
#define CYAN 180
#define BLUE 240
#define VIOLET 270
#define PURPLE 300
#define AMARANTH 330
void WS2812_INIT(void);
void WS2812_SET_RGB(uint8_t R, uint8_t G, uint8_t B, uint16_t num);
void WS2812_SET_HSV(uint16_t H, uint16_t S, uint16_t V, uint16_t num);
void WS2812_SET_DARK(void);
void WS2812_SET_ORDER(void);

#endif

