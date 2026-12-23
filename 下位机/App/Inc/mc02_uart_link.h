#ifndef MC02_UART_LINK_H
#define MC02_UART_LINK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    uint32_t rx_bytes, rx_overflows, uart_errors, rx_restarts, tx_errors, seed_errors;
    uint8_t initialized;
} MC02_UARTLinkCounters;
extern volatile MC02_UARTLinkCounters MC02_UARTLink;
void MC02_UARTLink_Start(void);
void MC02_UARTLink_RxCompleteFromISR(void);
void MC02_UARTLink_ErrorFromISR(void);
void MC02_UARTLink_Poll(void);
#ifdef __cplusplus
}
#endif
#endif
