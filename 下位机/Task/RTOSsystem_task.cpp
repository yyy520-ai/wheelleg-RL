#include "RTOSsystem_task.h"
#include "Message_Task.h"

void RTOSsystem_Task(void *pvParameters)
{
	/* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {		
    osDelay(1);
    Message.Hook();
  }
  /* USER CODE END StartDefaultTask */
}
