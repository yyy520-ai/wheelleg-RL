#ifndef MC02_LINK_ENGINE_H
#define MC02_LINK_ENGINE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    uint32_t session, tx_sequence, rx_sequence, last_ack_ms;
    uint32_t rx_frames, bad_header, bad_crc, partial_timeouts, rejected;
    uint32_t tx_frames, hello_frames, status_frames, joint_frames, event_acks, reconnects;
    uint8_t connected;
    uint8_t profile; /* 2: angles; 3: 50 Hz full; 5: 100 Hz full; 6: communication test/receipts; 7: PD targets; 8: torque; 9: PD targets + RC */
    uint32_t full_frames, command_frames;
    uint32_t report_frames;
} MC02_LinkCounters;
extern volatile MC02_LinkCounters MC02_Link;
/* Single task owner; ISR only stages bytes in the board adapter. */
void MC02_LinkEngine_Init(uint32_t session,uint32_t now);
void MC02_LinkEngine_Input(uint8_t byte,uint32_t now);
void MC02_LinkEngine_ResetParser(void);
void MC02_LinkEngine_Poll(uint32_t now);
/* Atomic read of the extended MCU timebase for the chassis owner. now_ms is
 * HAL_GetTick(); a slightly older captured tick is clamped, never wrapped to
 * a fictitious future time. This accessor does not advance the link clock. */
uint64_t MC02_LinkEngine_NowUs(uint32_t now_ms);
/* Board copies the whole frame before returning 1; 0 means busy/failure. */
int MC02_LinkIO_Send(const uint8_t *bytes,uint16_t length);
#ifdef __cplusplus
}
#endif
#endif
