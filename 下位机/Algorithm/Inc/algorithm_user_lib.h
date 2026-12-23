#ifndef ALGORITHM_USER_LIB_H
#define ALGORITHM_USER_LIB_H

#include "dev_system.h"

#ifdef __cplusplus
extern"C"{
#endif
	
//#include "arm_math.h"
//#include "arm_const_structs.h"

#ifdef __cplusplus
}
#endif

enum
{
    CHASSIS_DEBUG = 1,
    GIMBAL_DEBUG,
    INS_DEBUG,
    RC_DEBUG,
    IMU_HEAT_DEBUG,
    SHOOT_DEBUG,
    AIMASSIST_DEBUG,
};

extern uint8_t GlobalDebugMode;

#ifndef user_malloc
#ifdef _CMSIS_OS_H
#define user_malloc pvPortMalloc
#else
#define user_malloc malloc
#endif
#endif

/* boolean type definitions */
#ifndef TRUE
#define TRUE 1 /**< boolean true  */
#endif

#ifndef FALSE
#define FALSE 0 /**< boolean fails */
#endif

/* math relevant */
/* radian coefficient */
#ifndef RADIAN_COEF
#define RADIAN_COEF 57.295779513f
#endif

/* circumference ratio */
#ifndef PI
#define PI 3.14159265354f
#endif

#define VAL_LIMIT(val, min, max) \
    do                           \
    {                            \
        if ((val) <= (min))      \
        {                        \
            (val) = (min);       \
        }                        \
        else if ((val) >= (max)) \
        {                        \
            (val) = (max);       \
        }                        \
    } while (0)

#define ANGLE_LIMIT_360(val, angle)     \
    do                                  \
    {                                   \
        (val) = (angle) - (int)(angle); \
        (val) += (int)(angle) % 360;    \
    } while (0)

#define ANGLE_LIMIT_360_TO_180(val) \
    do                              \
    {                               \
        if ((val) > 180)            \
            (val) -= 360;           \
    } while (0)

#define VAL_MIN(a, b) ((a) < (b) ? (a) : (b))
#define VAL_MAX(a, b) ((a) > (b) ? (a) : (b))

typedef struct
{
    float input;
    float out;
    float min_value;
    float max_value;
    float frame_period;
} ramp_function_source_t;

typedef __packed struct
{
    uint16_t Order;
    uint32_t Count;

    float *x;
    float *y;

    float k;
    float b;

    float StandardDeviation;

    float t[4];
} Ordinary_Least_Squares_t;

typedef __packed struct
{
    fp32 input;
    fp32 out;
    fp32 num[1];
    fp32 frame_period;
} first_order_filter_type_t;
extern fp32 invSqrt(fp32 num);

void ramp_init(ramp_function_source_t *ramp_source_type, fp32 frame_period, fp32 max, fp32 min);

void  ramp_calc(ramp_function_source_t *ramp_source_type, fp32 input,fp32 max,fp32 min);
extern void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, fp32 frame_period, const fp32 num[1]);
extern void first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, fp32 input);
extern void abs_limit(fp32 *num, fp32 Limit);
//extern fp32 sign(fp32 value);
extern fp32 fp32_deadline(fp32 Value, fp32 minValue, fp32 maxValue);
extern int16_t int16_deadline(int16_t Value, int16_t minValue, int16_t maxValue);
extern fp32 fp32_constrain(fp32 Value, fp32 minValue, fp32 maxValue);
extern int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue);
extern fp32 loop_fp32_constrain(fp32 Input, fp32 minValue, fp32 maxValue);
extern fp32 theta_format(fp32 Ang);

#define rad_format(Ang) loop_fp32_constrain((Ang), -PI, PI)
#ifdef __cplusplus
extern"C"{
#endif
void OLS_Init(Ordinary_Least_Squares_t *OLS, uint16_t order);
void OLS_Update(Ordinary_Least_Squares_t *OLS, float deltax, float y);
float OLS_Derivative(Ordinary_Least_Squares_t *OLS, float deltax, float y);
float OLS_Smooth(Ordinary_Least_Squares_t *OLS, float deltax, float y);
float Get_OLS_Derivative(Ordinary_Least_Squares_t *OLS);
float Get_OLS_Smooth(Ordinary_Least_Squares_t *OLS);
float float_constrain(float Value, float minValue, float maxValue);
float sign(float value);
int float_rounding(float raw);
#ifdef __cplusplus
}
#endif
#endif /* ALGORITHM_USER_LIB_H */
