#ifndef MC02_VOFA_H
#define MC02_VOFA_H
#include "mc02_imu.h"
#define MC02_VOFA_CHANNELS 24U
#define MC02_VOFA_PERIOD_MS 20U
typedef struct {
    uint32_t frames, busy_drops, tx_errors, tx_timeouts, invalid_frames;
} MC02_VofaCounters;
extern volatile MC02_VofaCounters MC02_Vofa;
void MC02_Vofa_BuildChannels(const MC02_IMU_State *sample,uint32_t now,float *channels);
void MC02_Vofa_Poll(void);
#endif
