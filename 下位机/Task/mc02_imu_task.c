#include "mc02_imu.h"
#include "mc02_imu_config.h"
#include "mc02_bmi088.h"
#include "imu_attitude.h"
#include "main.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

volatile MC02_IMU_State MC02_IMU;

/* Fixed installation: sensor +X right, +Y forward, +Z up.
 * Rotate measured vectors before calibration/fusion so every published field
 * is in the same body frame (X forward, Y left, Z up), including the bias.
 * No measured level offset is subtracted. */
static void sensor_to_body(float v[3])
{
    float sensor_x=v[0];
    v[0]=v[1]; v[1]=-sensor_x;
}

static void publish(const MC02_IMU_State *s)
{
    taskENTER_CRITICAL(); MC02_IMU=*s; taskEXIT_CRITICAL();
}
int MC02_IMU_GetSnapshot(MC02_IMU_State *out)
{
    if (!out) return 0;
    taskENTER_CRITICAL(); *out=MC02_IMU; taskEXIT_CRITICAL();
    if ((uint32_t)(HAL_GetTick()-out->sample_time_ms)>MC02_IMU_MAX_AGE_MS) out->valid=0;
    return out->valid && out->state==MC02_IMU_READY;
}
static void fault(MC02_IMU_State *s,uint8_t code)
{
    s->valid=0; s->state=MC02_IMU_FAULT; s->error=code;
    ++s->error_count; publish(s);
}

void MC02_IMU_Task(void *argument)
{
    MC02_IMU_State state={0}; MC02_BMI088Sample sample;
    float sum_g[3],sum_a[3],sq_g[3],sq_a[3],mean_a[3];
    uint32_t deadline,period,last_cycles,last_ms,cycles,now;
    int i,result,stationary,variance_ok;
    float an,gn,dt,var;
    (void)argument;
    period=(osKernelGetTickFreq()*MC02_IMU_PERIOD_MS+999U)/1000U;
    if (!period) period=1;
    /* Do not reset the shared counter; main already enables it via DWT_Init. */
    for (;;) {
        state.valid=0; state.state=MC02_IMU_BOOT; publish(&state);
        result=MC02_BMI088_Init(); state.init_error=(uint8_t)result;
        if (result) {
            fault(&state,MC02_IMU_ERROR_INIT);
            osDelay(osKernelGetTickFreq()); continue;
        }
        state.state=MC02_IMU_CALIBRATING; state.error=MC02_IMU_ERROR_NONE;
        state.calibration_samples=0;
        memset(sum_g,0,sizeof(sum_g)); memset(sum_a,0,sizeof(sum_a));
        memset(sq_g,0,sizeof(sq_g)); memset(sq_a,0,sizeof(sq_a));
        memset(state.gyro_bias_rad_s,0,sizeof(state.gyro_bias_rad_s));
        state.quaternion_wxyz[0]=1;
        state.quaternion_wxyz[1]=state.quaternion_wxyz[2]=state.quaternion_wxyz[3]=0;
        last_cycles=DWT->CYCCNT; last_ms=HAL_GetTick(); deadline=osKernelGetTickCount();
        publish(&state);
        for (;;) {
            deadline+=period;
            /* A missed deadline does not cause a burst of old catch-up samples. */
            if ((int32_t)(deadline-osKernelGetTickCount())>0) osDelayUntil(deadline);
            else { deadline=osKernelGetTickCount(); osDelay(1); ++state.missed_samples; }
            result=MC02_BMI088_Read(&sample); now=HAL_GetTick();
            if (result<0) { fault(&state,MC02_IMU_ERROR_SAMPLE); break; }
            if (!result) {
                ++state.missed_samples;
                if ((uint32_t)(now-last_ms)>MC02_IMU_MAX_AGE_MS) { fault(&state,MC02_IMU_ERROR_STALE); break; }
                continue;
            }
            cycles=DWT->CYCCNT;
            dt=(float)(uint32_t)(cycles-last_cycles)/(float)SystemCoreClock;
            if ((uint32_t)(now-last_ms)>MC02_IMU_MAX_AGE_MS || !(dt>0 && dt<=.02f)) {
                fault(&state,MC02_IMU_ERROR_DT); break;
            }
            last_cycles=cycles; last_ms=now;
            sensor_to_body(sample.gyro);
            sensor_to_body(sample.accel);
            state.sample_time_ms=now; state.sensor_time=sample.sensor_time;
            state.temperature_c=sample.temperature; state.dt_s=dt; ++state.sequence;
            memcpy(state.accel_m_s2,sample.accel,sizeof(sample.accel));
            if (state.state==MC02_IMU_CALIBRATING) {
                an=0; gn=0;
                for(i=0;i<3;++i) { an+=sample.accel[i]*sample.accel[i]; gn+=sample.gyro[i]*sample.gyro[i]; }
                stationary=(an>9.4f*9.4f && an<10.2f*10.2f && gn<.15f*.15f);
                if (!stationary) {
                    state.calibration_samples=0;
                    memset(sum_g,0,sizeof(sum_g)); memset(sum_a,0,sizeof(sum_a));
                    memset(sq_g,0,sizeof(sq_g)); memset(sq_a,0,sizeof(sq_a));
                } else {
                    ++state.calibration_samples;
                    for(i=0;i<3;++i) {
                        sum_g[i]+=sample.gyro[i]; sq_g[i]+=sample.gyro[i]*sample.gyro[i];
                        sum_a[i]+=sample.accel[i]; sq_a[i]+=sample.accel[i]*sample.accel[i];
                    }
                    if (state.calibration_samples==MC02_IMU_CALIBRATION_SAMPLES) {
                        variance_ok=1;
                        for(i=0;i<3;++i) {
                            state.gyro_bias_rad_s[i]=sum_g[i]/MC02_IMU_CALIBRATION_SAMPLES;
                            mean_a[i]=sum_a[i]/MC02_IMU_CALIBRATION_SAMPLES;
                            var=sq_g[i]/MC02_IMU_CALIBRATION_SAMPLES-state.gyro_bias_rad_s[i]*state.gyro_bias_rad_s[i];
                            if(var>.01f*.01f) variance_ok=0;
                            var=sq_a[i]/MC02_IMU_CALIBRATION_SAMPLES-mean_a[i]*mean_a[i];
                            if(var>.15f*.15f) variance_ok=0;
                        }
                        if (variance_ok && IMU_AttitudeInit(state.quaternion_wxyz,mean_a)) {
                            state.state=MC02_IMU_READY; state.valid=1;
                        } else {
                            state.calibration_samples=0;
                            memset(sum_g,0,sizeof(sum_g)); memset(sum_a,0,sizeof(sum_a));
                            memset(sq_g,0,sizeof(sq_g)); memset(sq_a,0,sizeof(sq_a));
                            memset(state.gyro_bias_rad_s,0,sizeof(state.gyro_bias_rad_s));
                        }
                    }
                }
                for(i=0;i<3;++i) state.gyro_rad_s[i]=sample.gyro[i]-state.gyro_bias_rad_s[i];
            } else {
                for(i=0;i<3;++i) state.gyro_rad_s[i]=sample.gyro[i]-state.gyro_bias_rad_s[i];
                if (!IMU_AttitudeUpdate(state.quaternion_wxyz,state.gyro_rad_s,sample.accel,dt)) {
                    fault(&state,MC02_IMU_ERROR_FUSION); break;
                }
            }
            IMU_AttitudeEuler(state.quaternion_wxyz,state.rpy_rad);
            publish(&state);
        }
        /* Recovery always requires a new stationary calibration, never reuses
         * orientation across a sensor reset or a missing integration interval. */
        osDelay(osKernelGetTickFreq());
    }
}
