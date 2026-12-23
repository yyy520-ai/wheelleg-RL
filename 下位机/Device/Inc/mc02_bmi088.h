#ifndef MC02_BMI088_H
#define MC02_BMI088_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct { float accel[3], gyro[3], temperature; uint32_t sensor_time; } MC02_BMI088Sample;
/* Call only from the dedicated IMU task. 0 success; init error codes 1..5.
 * Read: 1 fresh pair, 0 not ready, -1 SPI/ID/range error. */
int MC02_BMI088_Init(void);
int MC02_BMI088_Read(MC02_BMI088Sample *sample);
#ifdef __cplusplus
}
#endif
#endif
