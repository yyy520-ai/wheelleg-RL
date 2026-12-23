#include "hip_stance_pd.h"
#include <float.h>
#include <string.h>

static int finite_value(float x) { return x==x && x<=FLT_MAX && x>=-FLT_MAX; }
static int vector_ok(const float *v)
{
    unsigned i;
    if(!v) return 0;
    for(i=0;i<HIP_STANCE_PD_COUNT;++i) if(!finite_value(v[i])) return 0;
    return 1;
}
void HipStancePD_Stop(HipStancePD_State *state)
{
    if(state) memset(state,0,sizeof(*state));
}
int HipStancePD_Start(HipStancePD_State *state,const float model_q[4])
{
    if(!state) return 0;
    HipStancePD_Stop(state);
    if(!vector_ok(model_q)) return 0;
    memcpy(state->target_rad,model_q,sizeof(state->target_rad));
    state->active=1;
    return 1;
}
int HipStancePD_UpdateTarget(HipStancePD_State *state,const HipStancePD_Config *config,
                            const float model_q[4],const float model_dq[4],
                            const float desired_rad[4],float dt_s,HipStancePD_Output *out)
{
    HipStancePD_Output next;
    unsigned i; float step,target,torque,command;
    if(out) memset(out,0,sizeof(*out));
    if(!state || !state->active || !out || !config ||
       !vector_ok(model_q) || !vector_ok(model_dq) || !vector_ok(state->target_rad) || !vector_ok(desired_rad) ||
       !(dt_s>0 && dt_s<=HIP_STANCE_PD_MAX_DT_S) ||
       !finite_value(config->kp) || !(config->kp>=0) ||
       !finite_value(config->kd) || !(config->kd>=0) ||
       !finite_value(config->torque_limit_nm) || !(config->torque_limit_nm>0) ||
       !finite_value(config->target_rate_rad_s) || !(config->target_rate_rad_s>0)) {
        HipStancePD_Stop(state); return 0;
    }
    for(i=0;i<HIP_STANCE_PD_COUNT;++i) {
        if((config->model_to_motor_sign[i]!=1 && config->model_to_motor_sign[i]!=-1) ||
           !finite_value(config->command_per_output_nm[i]) || !(config->command_per_output_nm[i]>0)) {
            HipStancePD_Stop(state); return 0;
        }
    }
    memset(&next,0,sizeof(next)); next.target_reached=1;
    step=config->target_rate_rad_s*dt_s;
    for(i=0;i<HIP_STANCE_PD_COUNT;++i) {
        target=state->target_rad[i];
        if(target-desired_rad[i]>step) target-=step;
        else if(target-desired_rad[i]<-step) target+=step;
        else target=desired_rad[i];
        next.target_rad[i]=target;
        if(target!=desired_rad[i]) next.target_reached=0;
        torque=config->kp*(target-model_q[i])-config->kd*model_dq[i];
        if(!finite_value(torque)) { HipStancePD_Stop(state); return 0; }
        if(torque>config->torque_limit_nm) {
            torque=config->torque_limit_nm; next.saturated_mask|=(uint8_t)(1U<<i);
        } else if(torque<-config->torque_limit_nm) {
            torque=-config->torque_limit_nm; next.saturated_mask|=(uint8_t)(1U<<i);
        }
        command=torque*(float)config->model_to_motor_sign[i]*config->command_per_output_nm[i];
        if(!finite_value(command)) { HipStancePD_Stop(state); return 0; }
        next.model_torque_nm[i]=torque;
        next.motor_torque_command[i]=command;
    }
    memcpy(state->target_rad,next.target_rad,sizeof(state->target_rad));
    *out=next;
    return 1;
}
int HipStancePD_Update(HipStancePD_State *state,const HipStancePD_Config *config,
                      const float model_q[4],const float model_dq[4],float dt_s,
                      HipStancePD_Output *out)
{
    static const float stance[4]={0,0,0,0};
    return HipStancePD_UpdateTarget(state,config,model_q,model_dq,stance,dt_s,out);
}
