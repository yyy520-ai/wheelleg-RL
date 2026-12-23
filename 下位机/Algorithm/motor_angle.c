#include "motor_angle.h"
#include <math.h>
#include <string.h>

static void invalidate(MotorAngle *a,uint8_t fault)
{
    a->tracking=a->referenced=a->zero_wait=a->zero_samples=0;
    a->fault=fault;
}
void MotorAngle_Init(MotorAngle *a)
{
    memset(a,0,sizeof(*a)); a->fault=ANGLE_NOT_ZEROED;
}
void MotorAngle_ZeroBegin(MotorAngle *a)
{
    uint32_t count=a->feedback_count;
    /* Clear turns, previous raw sample and software accumulator together.
     * Feedback before this motor's FE is transmitted must not seed the filter. */
    memset(a,0,sizeof(*a)); a->feedback_count=count;
    a->zero_wait=1; a->fault=ANGLE_ZERO_WAIT;
}
void MotorAngle_ZeroTransmitted(MotorAngle *a,uint32_t now)
{
    if(a->zero_wait!=1) return;
    a->zero_wait=2; a->zero_sent_ms=now; a->zero_samples=0;
}
void MotorAngle_ZeroAbort(MotorAngle *a)
{
    invalidate(a,ANGLE_ZERO_ABORTED);
}
void MotorAngle_Tick(MotorAngle *a,uint32_t now)
{
    /* A snapshot caller can read the tick just before a newer feedback update.
     * Signed deltas tolerate that ordering as well as uint32 tick rollover.
     * Periodic checks must be less than INT32_MAX milliseconds apart. */
    if(a->zero_wait==2 && (int32_t)(now-a->zero_sent_ms)>(int32_t)MOTOR_ZERO_TIMEOUT_MS)
        invalidate(a,ANGLE_ZERO_TIMEOUT);
    else if(a->tracking && (int32_t)(now-a->last_rx_ms)>(int32_t)MOTOR_ANGLE_MAX_GAP_MS)
        invalidate(a,ANGLE_STALE);
}
void MotorAngle_Input(MotorAngle *a,float raw,uint32_t now)
{
    float delta;
    ++a->feedback_count;
    MotorAngle_Tick(a,now);
    if(!isfinite(raw) || raw < -12.5001f || raw > 12.5001f) {
        invalidate(a,ANGLE_BAD_RAW); return;
    }
    if(a->zero_wait==1) return;
    if(a->zero_wait==2) {
        if((uint32_t)(now-a->zero_sent_ms)<MOTOR_ZERO_GUARD_MS) return;
        if(fabsf(raw)>MOTOR_ZERO_NEAR_RAD) { a->zero_samples=0; return; }
        /* A task may drain several queued CAN frames in one millisecond.
         * Require distinct tick values, not three copies of a queued sample. */
        if(a->zero_samples && now==a->last_rx_ms) return;
        a->last_rx_ms=now;
        if(++a->zero_samples<MOTOR_ZERO_CONFIRM_SAMPLES) return;
        a->zero_wait=0; a->seen=a->tracking=a->referenced=1; a->fault=ANGLE_OK;
        a->wraps=0; a->raw_motor_rad=raw; a->motor_continuous_rad=raw;
        a->output_rad=(float)(a->motor_continuous_rad/DM3519_REDUCTION);
        return;
    }
    /* Faults latch until another deliberate hardware/software zero cycle. */
    if(a->fault!=ANGLE_OK && a->fault!=ANGLE_NOT_ZEROED) return;
    if(!a->seen) {
        a->seen=a->tracking=1; a->motor_continuous_rad=raw;
    } else {
        delta=raw-a->raw_motor_rad;
        if(delta>12.5f) { delta-=DM3519_POSITION_PERIOD_RAD; --a->wraps; }
        else if(delta < -12.5f) { delta+=DM3519_POSITION_PERIOD_RAD; ++a->wraps; }
        if(fabsf(delta)>=12.5f) { invalidate(a,ANGLE_AMBIGUOUS); return; }
        a->motor_continuous_rad+=(double)delta;
    }
    a->raw_motor_rad=raw; a->last_rx_ms=now;
    a->output_rad=(float)(a->motor_continuous_rad/DM3519_REDUCTION);
}
