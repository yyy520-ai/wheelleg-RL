#include "UIDraw_Task.h"
#include "app_preference.h"

void UIDraw_Task(void *argument)
{
	(void)argument;
	for(;;)
	{
		/* 在此添加裁判系统 UI 绘制逻辑。 */
		osDelay(UIDRAW_CONTROL_TIME);
	}
}
