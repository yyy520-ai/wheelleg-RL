#include "Correspond_Task.h"
#include "mc02_uart_link.h"
#include "mc02_vofa.h"

Correspondence_ctrl Corres;

void Correspond_Task(void *argument)
{
	(void)argument;
	Corres.Corres_Init();
	for(;;)
	{
		MC02_UARTLink_Poll();
		Corres.Corres_Feedback();
		Corres.Corres_Calc();
		Corres.Corres_Send();
		osDelay(CORRESPOND_CONTROL_TIME);
	}
}

void Correspondence_ctrl::Corres_Init(void) {}
void Correspondence_ctrl::Corres_Feedback(void) { VOFA_Feedback(); }
void Correspondence_ctrl::Corres_Send(void) {}
void Correspondence_ctrl::Corres_Calc(void) {}
void Correspondence_ctrl::VOFA_Feedback(void) { MC02_Vofa_Poll(); }
void Correspondence_ctrl::SuperCap_Feedback(void) {}
