#ifndef MC02_LINK_TEST_H
#define MC02_LINK_TEST_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define MC02_LINK_COMMAND_REPORT 0x21U
#define MC02_LINK_REPORT_PAYLOAD_SIZE 72U
#define MC02_LINK_REPORT_FRAME_SIZE (26U+MC02_LINK_REPORT_PAYLOAD_SIZE)
#define MC02_LINK_TEST_QUEUE_SIZE 8U
#define MC02_LINK_TEST_REASON_READ_ONLY 16U
enum { MC02_TEST_REJECTED=0, MC02_TEST_ACCEPTED=1, MC02_TEST_STOPPED=2 };
typedef struct {
    uint32_t session,accepted_count,rejected_count,report_dropped,expired_count;
    uint32_t reports_sent;
    uint64_t expires_us;
    uint8_t lease_active,queued;
} MC02_LinkTestCounters;
extern volatile MC02_LinkTestCounters MC02_LinkTest;
/* All functions have one communication-task owner. No motor or remote actions;
 * the lease exists solely to measure the test request's source-based expiry.
 * Init starts per-session statistics and discards prior queued receipts. */
void MC02_LinkTest_Init(uint32_t session);
void MC02_LinkTest_RecordState(uint32_t sequence,uint64_t sample_us,
    uint32_t mode_epoch,uint32_t zero_epoch,uint8_t observation_valid);
int MC02_LinkTest_Receive(uint32_t request_session,uint32_t request_sequence,
    uint64_t host_timestamp_us,const uint8_t *payload,uint16_t length,uint64_t now_us);
/* Use for a fully CRC-verified request rejected by transport session/sequence
 * checks. No receipt can be attributed safely to a bad-CRC packet. */
void MC02_LinkTest_Reject(uint32_t request_session,uint32_t request_sequence,
    uint64_t host_timestamp_us,const uint8_t *payload,uint16_t length,
    uint64_t now_us,uint8_t reason);
void MC02_LinkTest_Poll(uint64_t now_us);
/* Parser/UART failure: clear only the test lease; keep receipts and reference
 * ordering. No unverified packet receives a fabricated acknowledgement. */
void MC02_LinkTest_Invalidate(void);
int MC02_LinkTest_HasPending(void);
/* Build does not dequeue. Call Sent only after the UART copied the full frame.
 * Header time is this build/queue time; payload receive time is independent. */
uint16_t MC02_LinkTest_BuildFrame(uint32_t session,uint32_t sequence,uint64_t tx_time_us,
    uint32_t bad_crc,uint32_t bad_header,uint8_t *out,uint16_t capacity);
void MC02_LinkTest_Sent(void);
#ifdef __cplusplus
}
#endif
#endif
