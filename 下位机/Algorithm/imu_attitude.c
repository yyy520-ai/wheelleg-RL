#include "imu_attitude.h"
#include <math.h>

static int finite_value(float x) { return x == x && x < 1e30f && x > -1e30f; }
static int vector_ok(const float *v, int n)
{
    int i;
    if (!v) return 0;
    for (i=0; i<n; ++i) if (!finite_value(v[i])) return 0;
    return 1;
}
static float clamp(float x) { return x > 1 ? 1 : (x < -1 ? -1 : x); }

int IMU_AttitudeInit(float q[4], const float a[3])
{
    float norm, roll, pitch, cr, sr, cp, sp;
    if (!q || !vector_ok(a,3)) return 0;
    norm = sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
    if (norm < 8.8f || norm > 10.8f) return 0;
    roll=atan2f(a[1],a[2]); pitch=atan2f(-a[0],sqrtf(a[1]*a[1]+a[2]*a[2]));
    cr=cosf(roll*.5f); sr=sinf(roll*.5f); cp=cosf(pitch*.5f); sp=sinf(pitch*.5f);
    q[0]=cr*cp; q[1]=sr*cp; q[2]=cr*sp; q[3]=-sr*sp;
    return 1;
}

int IMU_AttitudeUpdate(float q[4], const float g[3], const float a[3], float dt)
{
    float n, an, v[3], e[3]={0,0,0}, w[3], out[4], s, angle;
    float dq[4], qn[4];
    int i;
    if (!vector_ok(q,4)||!vector_ok(g,3)||!vector_ok(a,3)||!(dt>0 && dt<=.02f)) return 0;
    n=sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    if (n<.5f || n>1.5f) return 0;
    for(i=0;i<4;++i) qn[i]=q[i]/n;
    v[0]=2*(qn[1]*qn[3]-qn[0]*qn[2]);
    v[1]=2*(qn[2]*qn[3]+qn[0]*qn[1]);
    v[2]=1-2*(qn[1]*qn[1]+qn[2]*qn[2]);
    an=sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
    /* Proportional gravity correction; bias is calibrated at rest upstream.
     * Suppress correction under large linear acceleration. This is not a full
     * acceleration observer; sustained acceleration near 1g still biases tilt. */
    if (an>8.8f && an<10.8f) {
        e[0]=(a[1]*v[2]-a[2]*v[1])/an;
        e[1]=(a[2]*v[0]-a[0]*v[2])/an;
        e[2]=(a[0]*v[1]-a[1]*v[0])/an;
    }
    for(i=0;i<3;++i) w[i]=g[i]+2.0f*e[i];
    n=sqrtf(w[0]*w[0]+w[1]*w[1]+w[2]*w[2]);
    if (!finite_value(n) || n>100.0f) return 0;
    angle=.5f*n*dt; s=n>1e-6f ? sinf(angle)/n : .5f*dt;
    dq[0]=cosf(angle); for(i=0;i<3;++i) dq[i+1]=s*w[i];
    out[0]=qn[0]*dq[0]-qn[1]*dq[1]-qn[2]*dq[2]-qn[3]*dq[3];
    out[1]=qn[0]*dq[1]+qn[1]*dq[0]+qn[2]*dq[3]-qn[3]*dq[2];
    out[2]=qn[0]*dq[2]-qn[1]*dq[3]+qn[2]*dq[0]+qn[3]*dq[1];
    out[3]=qn[0]*dq[3]+qn[1]*dq[2]-qn[2]*dq[1]+qn[3]*dq[0];
    n=sqrtf(out[0]*out[0]+out[1]*out[1]+out[2]*out[2]+out[3]*out[3]);
    if (!finite_value(n) || n<.5f) return 0;
    for(i=0;i<4;++i) q[i]=out[i]/n;
    return 1;
}

void IMU_AttitudeEuler(const float q[4], float rpy[3])
{
    rpy[0]=atan2f(2*(q[0]*q[1]+q[2]*q[3]),1-2*(q[1]*q[1]+q[2]*q[2]));
    rpy[1]=asinf(clamp(2*(q[0]*q[2]-q[3]*q[1])));
    rpy[2]=atan2f(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
}
