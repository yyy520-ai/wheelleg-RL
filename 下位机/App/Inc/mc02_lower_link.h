#ifndef MC02_LOWER_LINK_H
#define MC02_LOWER_LINK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define MC02_LINK_VERSION 2U
#define MC02_LINK_JOINT_STATE 0x11U
#define MC02_LINK_CONTROL_STATUS 0x12U
#define MC02_LINK_EVENT_ACK 0x13U
#define MC02_LINK_JOINT_PAYLOAD_SIZE 48U
#define MC02_LINK_CONTROL_PAYLOAD_SIZE 32U
/* Builds one complete WL v2 frame; no UART, no motor writes. Returns 0 on error.
 * timestamp_us/session/sequence are supplied by the transport owner.
 * now_ms must be from HAL_GetTick, the same clock as joint feedback processing. */
uint16_t MC02_Link_BuildFrame(uint8_t type,uint32_t session,uint32_t sequence,
                            uint64_t timestamp_us,uint32_t now_ms,uint8_t *out,uint16_t capacity);
/* Invoke only after validating the ACK frame's CRC/version/current session,
 * sequence/type and exact four-byte payload in the transport parser. */
int MC02_Link_AckEvent(uint32_t event_id);
#ifdef __cplusplus
}
#endif
#endif
