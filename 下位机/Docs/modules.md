# 默认模块与删除决策

旧版本有 8 个应用源文件排除在 target 外。本次删除其中两个与已裁剪类型不兼容的模块，
以及未被使用的 priority UI。不是将编译失败文件重新藏进排除表。

| 删除范围 | 原因与替代边界 |
| --- | --- |
| Algorithm/chassis_power_control.cpp、Inc/chassis_power_control.h | 引用已删除的 Chassis.Motor / Control_Mode 等；临时重新纳入编译证实失败。下游根据自己的电机反馈与功率模型重写 |
| UI/Src/ui_g.cpp、UI/Inc/ui_g.h 及 ui.h 中的旧场景声明 | 依赖已删除的云台/腿部/底盘状态；临时编译出现 13 个错误。保留通用 ui_interface 和协议编码 |
| pack/priority_ui.cpp、priority_ui.h | 不在 target、无调用，授权来源不完整；同步删除无效 include 和搜索路径 |

从历史提交可追溯上述文件，本次不导入其他整机代码。不再提供这些旧模块的函数和对象 API。

仍默认不参与编译的 6 个应用模块：

- Algorithm/algorithm_Kalman_IMUCalc.cpp
- Algorithm/algorithm_SolveTrajectory.cpp
- App/app_ICM42688_drv.cpp
- App/app_oled.cpp
- App/MWMotor.cpp
- Task/ins_task.cpp

这些是未接入的可选源文件，未承诺即插即用；使用前需完成接口适配和独立构建验证。
`system_stm32h7xx.c` 仍由 Drivers/CMSIS 组编译；脚本排除其 Core 重复搜集，不是缺失启动模块。

## 其他收尾

- `RM_Ground_Template.ioc` 的 FreeRTOS 任务表已删掉 `Guard_task` / `Message_task` 两项，现为 12 个线程，
  与 `Core/Src/freertos.c` 一致。注意：`.ioc` 里任务分配方式仍写 `Static`，而生成的 `freertos.c`
  用 `osThreadNew`（动态分配）；用 CubeMX 重新生成前必须先对比，否则会按静态方式重写任务创建代码。
- 维护节拍统计：`Message.Hook()` 每 1 ms 调一次 `Statistic_Update`，结果在 **`Message.Debug_FPS`**
  （调试器可直接 watch）；`Statistic::Get_FPS()/Get_FPS_Count()` 供后续 VOFA/OLED 上报使用。
