#include "mc02_uart_link.h"
#include "mc02_link_engine.h"
#include "mc02_full_state.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

volatile MC02_UARTLinkCounters MC02_UARTLink;
/* Profile 9 adds 16 RC bytes to the old 222-byte leg frame. Keep the
 * asynchronous HAL-owned copy large enough for the complete 238-byte frame. */
static uint8_t rx_byte, ring[512], tx_buffer[MC02_LINK_LENGTH_FRAME_SIZE];
static volatile uint16_t read_at, write_at;
static volatile uint8_t rx_fault;
static uint8_t started, seed_attempted, transmitting;
static uint32_t seed_at, tx_at;

/* Use the H723 hardware RNG for a new boot session. Never use a fixed session
 * after an MCU reboot, or the upper monitor could retain an old zero epoch.
 * Only the RNG/HSI48 clock is touched; motor/IMU peripheral clocks are unchanged. */
static int session_seed(uint32_t *seed)
{
    RCC_OscInitTypeDef osc={0}; RCC_PeriphCLKInitTypeDef clock={0};
    RNG_HandleTypeDef rng={0}; HAL_StatusTypeDef result;
    osc.OscillatorType=RCC_OSCILLATORTYPE_HSI48; osc.HSI48State=RCC_HSI48_ON;
    if(HAL_RCC_OscConfig(&osc)!=HAL_OK) return 0;
    clock.PeriphClockSelection=RCC_PERIPHCLK_RNG; clock.RngClockSelection=RCC_RNGCLKSOURCE_HSI48;
    if(HAL_RCCEx_PeriphCLKConfig(&clock)!=HAL_OK) return 0;
    __HAL_RCC_RNG_CLK_ENABLE(); __HAL_RCC_RNG_FORCE_RESET(); __HAL_RCC_RNG_RELEASE_RESET();
    rng.Instance=RNG; rng.Init.ClockErrorDetection=RNG_CED_ENABLE;
    result=HAL_RNG_Init(&rng);
    if(result==HAL_OK) result=HAL_RNG_GenerateRandomNumber(&rng,seed);
    (void)HAL_RNG_DeInit(&rng); __HAL_RCC_RNG_CLK_DISABLE();
    return result==HAL_OK && *seed!=0;
}
void MC02_UARTLink_Start(void)
{
    read_at=write_at=0; rx_fault=0; started=1;
    if(HAL_UART_Receive_IT(&huart10,&rx_byte,1)!=HAL_OK) ++MC02_UARTLink.uart_errors;
}
void MC02_UARTLink_RxCompleteFromISR(void)
{
    uint16_t next=(uint16_t)((write_at+1U)&511U);
    ++MC02_UARTLink.rx_bytes;
    if(!rx_fault) {
        if(next==read_at) { ++MC02_UARTLink.rx_overflows; rx_fault=1; }
        else { ring[write_at]=rx_byte; __DMB(); write_at=next; }
    }
    (void)HAL_UART_Receive_IT(&huart10,&rx_byte,1);
}
void MC02_UARTLink_ErrorFromISR(void)
{
    ++MC02_UARTLink.uart_errors; rx_fault=1;
    (void)HAL_UART_AbortReceive(&huart10);
    __HAL_UART_CLEAR_FLAG(&huart10,UART_CLEAR_PEF|UART_CLEAR_FEF|UART_CLEAR_NEF|UART_CLEAR_OREF);
    __HAL_UART_SEND_REQ(&huart10,UART_RXDATA_FLUSH_REQUEST);
    (void)HAL_UART_Receive_IT(&huart10,&rx_byte,1);
}
int MC02_LinkIO_Send(const uint8_t *bytes,uint16_t length)
{
    HAL_StatusTypeDef result;
    if(huart10.gState!=HAL_UART_STATE_READY || length>sizeof(tx_buffer)) return 0;
    /* IT transmission owns this static copy until HAL returns to READY.
     * No DMA cache/DTCM assumptions and no stack-backed asynchronous buffers. */
    memcpy(tx_buffer,bytes,length);
    result=HAL_UART_Transmit_IT(&huart10,tx_buffer,length);
    if(result!=HAL_OK) { ++MC02_UARTLink.tx_errors; return 0; }
    transmitting=1; tx_at=HAL_GetTick(); return 1;
}
void MC02_UARTLink_Poll(void)
{
    uint8_t bytes[128], reset; unsigned n=0,i; uint32_t now,seed=0;
    if(!started) return;
    now=HAL_GetTick();
    if(!MC02_UARTLink.initialized) {
        if(seed_attempted && (uint32_t)(now-seed_at)<1000) return;
        seed_attempted=1; seed_at=now;
        if(!session_seed(&seed)) { ++MC02_UARTLink.seed_errors; return; }
        MC02_LinkEngine_Init(seed,HAL_GetTick()); MC02_UARTLink.initialized=1;
    }
    taskENTER_CRITICAL();
    reset=rx_fault;
    if(reset) { read_at=write_at; rx_fault=0; }
    while(read_at!=write_at && n<sizeof(bytes)) {
        bytes[n++]=ring[read_at]; read_at=(uint16_t)((read_at+1U)&511U);
    }
    /* Retry a stopped receive without blocking or modifying TX state. */
    if(huart10.RxState==HAL_UART_STATE_READY) {
        if(HAL_UART_Receive_IT(&huart10,&rx_byte,1)==HAL_OK) ++MC02_UARTLink.rx_restarts;
    }
    taskEXIT_CRITICAL();
    now=HAL_GetTick();
    if(reset) MC02_LinkEngine_ResetParser();
    for(i=0;i<n;++i) MC02_LinkEngine_Input(bytes[i],now);
    if(transmitting) {
        if(huart10.gState==HAL_UART_STATE_READY) transmitting=0;
        else if((uint32_t)(now-tx_at)>100) {
            (void)HAL_UART_AbortTransmit(&huart10); transmitting=0; ++MC02_UARTLink.tx_errors;
            MC02_LinkEngine_ResetParser();
        }
    }
    MC02_LinkEngine_Poll(now);
}
