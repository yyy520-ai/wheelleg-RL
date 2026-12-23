#ifndef MC02_FULL_STATE_H
#define MC02_FULL_STATE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define MC02_LINK_FULL_STATE 0x14U
#define MC02_LINK_FULL_PAYLOAD_SIZE 156U
#define MC02_LINK_FULL_FRAME_SIZE (26U+MC02_LINK_FULL_PAYLOAD_SIZE)
#define MC02_LINK_LENGTH_STATE 0x17U
#define MC02_LINK_TORQUE_STATE 0x16U
#define MC02_LINK_LEGS_STATE 0x15U
#define MC02_LINK_LEGS_PAYLOAD_SIZE 196U
#define MC02_LINK_LEGS_FRAME_SIZE (26U+MC02_LINK_LEGS_PAYLOAD_SIZE)
/* Profile 9 stays wire-compatible: five signed channels, uint16 age,
 * uint32 RC sequence. Dial gestures use channels[4], never a new frame type. */
#define MC02_LINK_LENGTH_RC_CHANNELS 5U
#define MC02_LINK_LENGTH_RC_SIZE (2U*MC02_LINK_LENGTH_RC_CHANNELS+2U+4U)
#define MC02_LINK_LENGTH_PAYLOAD_SIZE (MC02_LINK_LEGS_PAYLOAD_SIZE+MC02_LINK_LENGTH_RC_SIZE)
#define MC02_LINK_LENGTH_FRAME_SIZE (26U+MC02_LINK_LENGTH_PAYLOAD_SIZE)
typedef char mc02_profile9_payload_must_be_212[(MC02_LINK_LENGTH_PAYLOAD_SIZE==212U)?1:-1];
typedef char mc02_profile9_frame_must_be_238[(MC02_LINK_LENGTH_FRAME_SIZE==238U)?1:-1];
#define MC02_FULL_FLAG_IMU_VALID (1U<<0)
#define MC02_FULL_FLAG_VALID (1U<<1)
#define MC02_FULL_FLAG_HIP_ENABLED (1U<<2)
#define MC02_FULL_FLAG_WHEEL_ENABLED (1U<<3)
#define MC02_FULL_FLAG_RC_ONLINE (1U<<4)
#define MC02_FULL_FLAG_RL_REQUESTED (1U<<5)
/* Single communication-task owner; uses a static feedback copy to save stack.
 * now_us and now_ms describe the same instant on the extended HAL timebase.
 * Header timestamp is the feedback snapshot time, NOT packet construction time.
 * Wire ages include the delay between snapshot publication and construction.
 * Does not send, authorize outputs, or change the last applied torque history. */
uint16_t MC02_FullState_BuildFrame(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity);
uint16_t MC02_LegsState_BuildFrame(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity);
uint16_t MC02_LengthState_BuildFrame(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity);
uint16_t MC02_TorqueState_BuildFrame(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity);
#ifdef __cplusplus
}
#endif
#endif
