#include "app_preference.h"

ID_Data_t ID_Data[ID_e_count];

void Prefence_Init(void)
{
	for(int i = 0;i < ID_e_count;i++)
	{
		ID_Data[i].Data_ID = ID_e(i);
	}
}

#ifndef __APP_PREFERENCE_H
#error 缺少配置文件，请使用下面的备份创建 app_preference.h 在App/Inc下
#endif

