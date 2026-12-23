
#ifndef VOFA_H
#define VOFA_H
#include <stdint.h>
#include "usart.h"
#include "string.h"

typedef union
{
    float float_t;
    uint8_t bytes[4];
} send_float;
/* Single task owner. Static TX copy stays valid until the UART becomes READY.
 * Busy calls do not overwrite the in-flight frame. Maximum 32 channels. */
HAL_StatusTypeDef vofa_justfloat_output(const float *data, uint8_t num, UART_HandleTypeDef *huart);

#endif // !1#define 

