#include "app_vofa.h"
#include <string.h>
#include <float.h>

/* Same JustFloat wire format as the old lower controller: little-endian
 * float32 channels followed by 00 00 80 7f. IT avoids DMA/D-cache assumptions. */
HAL_StatusTypeDef vofa_justfloat_output(const float *data,uint8_t num,UART_HandleTypeDef *huart)
{
    static uint8_t frame[32*4+4];
    static UART_HandleTypeDef *owner=0;
    typedef char float_is_32_bits[sizeof(float)==4?1:-1];
    (void)sizeof(float_is_32_bits);
    if(!data || !huart || !num || num>32) return HAL_ERROR;
    if((owner && owner->gState!=HAL_UART_STATE_READY) || huart->gState!=HAL_UART_STATE_READY)
        return HAL_BUSY;
    for(unsigned i=0;i<num;++i) {
        float value=data[i];
        if(!(value==value && value<=FLT_MAX && value>=-FLT_MAX)) return HAL_ERROR;
        uint32_t bits; memcpy(&bits,&value,4);
        for(unsigned j=0;j<4;++j) frame[4*i+j]=(uint8_t)(bits>>(8*j));
    }
    frame[4*num]=0; frame[4*num+1]=0; frame[4*num+2]=0x80; frame[4*num+3]=0x7f;
    HAL_StatusTypeDef result=HAL_UART_Transmit_IT(huart,frame,(uint16_t)(4*num+4));
    if(result==HAL_OK) owner=huart;
    return result;
}
