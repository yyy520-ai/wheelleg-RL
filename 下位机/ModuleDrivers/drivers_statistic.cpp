#include "drivers_statistic.h"

/* Count 统计 Statistic_Update 的调用次数（同一 tick 内重复调用被忽略）。
   FPS = 相邻两次不同 tick 的间隔倒数；FPS_Count = 自 Start_Time 起的平均调用频率。
   Rate_Do_Execute：Control_Time != 0 时按"时间"判周期，否则按"调用次数"判周期。 */
void Statistic::Statistic_Init(uint8_t Control_Time_)
{
    Control_Time = Control_Time_;
}
//统计数据更新
void Statistic::Statistic_Update(uint32_t Time_)
{
    if(Count == 0)
    {
        Start_Time = Time_;
        Time = Time_;
        Last_Time = Time_;
        Count = 1;
        return;
    }
    if(Time_ == Time)
        return;

    Last_Time = Time;
    Time = Time_;
    Count++;
    FPS = 1 / (float)(Time - Last_Time) * 1000;
    FPS_Count = Count / (float)(Time - Start_Time) * 1000;
}

//到达指定周期返回true
bool Statistic::Rate_Do_Execute(uint16_t per)
{
    if(Control_Time != 0)
    {
        if((per != 0) && (Count % (uint8_t)(per / Control_Time) == 0))
        {
            return true;
        }
        return false;
    }
    else
    {
        if((per != 0) && (Count % per == 0))
        {
            return true;
        }
        return false;
    }
}

float Statistic::Get_FPS(void) const
{
    return FPS;
}

float Statistic::Get_FPS_Count(void) const
{
    return FPS_Count;
}
