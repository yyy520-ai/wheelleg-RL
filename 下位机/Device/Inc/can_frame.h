#ifndef CAN_FRAME_H
#define CAN_FRAME_H

#include <stdint.h>

/* Shared by the C queue creator and C++ CAN producers/consumers. */
typedef union u32_u8
{
    uint32_t u32;
    uint8_t u8[4];
} u32_u8;

typedef struct
{
    u32_u8 StdId;
    uint8_t Data[8];
} CanRxMsg;

#endif
