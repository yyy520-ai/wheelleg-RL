#ifndef CORRESPOND_TASK_H
#define CORRESPOND_TASK_H

#include "cmsis_os2.h"
#include "drivers_statistic.h"
#include "app_preference.h"

#ifdef __cplusplus
extern "C" {
#endif

void Correspond_Task(void *argument);

#ifdef __cplusplus
}
#endif

#define CORRESPOND_CONTROL_TIME 1U

struct Cap_Data_t
{
	uint8_t enable;
	uint8_t mode;
	uint8_t power;
	uint8_t power_limit;
};

class Correspondence_ctrl : public Statistic
{
public:
	Cap_Data_t SuperCapS;
	void Corres_Init(void);
	void Corres_Send(void);
	void Corres_Feedback(void);
	void Corres_Calc(void);
	void VOFA_Feedback(void);
	void SuperCap_Feedback(void);
};

extern Correspondence_ctrl Corres;

#endif /* CORRESPOND_TASK_H */
