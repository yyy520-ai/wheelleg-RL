# 轮腿电控 v3 · STM32H723

当前主线是STM32H723、profile9：上位机RL输出两轮力矩和左右腿长，通过IK下传四关节目标；H7本地PD执行。Kp50、Kd0.8、关节力矩限3.5N·m、目标变化率1rad/s、目标角限±0.5rad。

UART10：PE3 TX、PE2 RX，3.3V TTL共地，460800baud、100Hz完整状态、30ms源TTL。完整状态载荷212字节、整帧238字节，含遥控与关节目标。已修复旧222字节TX缓存，并让模式/遥控字段来自同一快照。

## 构建与烧录

Keil工程：MDK-ARM/RM_Ground_Template.uvprojx，芯片STM32H723。在Windows的本目录执行：

```powershell
pwsh -NoProfile -File .\Scripts\build.ps1 -Uv4Path 'C:\Keil_v5\UV4\UV4.exe'
```

按实际安装位置修改路径。脚本全量Rebuild，要求0 Error/0 Warning，检查新HEX时间并打印SHA256。正常控制定义MC02_COMM_TEST_ONLY=0，产物为MDK-ARM/Build/default/RM_Ground_Template_profile9_ground.hex。

[构建说明](Docs/build.md) · [烧录说明](Docs/flash.md) · [上位机部署](../docs/DEPLOYMENT.md)

## 工程依赖与发布内容

App、Task、Device、Algorithm、Protocol、ModuleDrivers、Core、Drivers、Middlewares和UI属于当前工程与驱动。`App/mc02_link_test.c`是生产通信逻辑，工程仍实际引用，保留。可选模块的当前纳入情况见 [modules.md](Docs/modules.md)。

上车保持遥控OFF，使用树莓派 `robot_link.check_link --profile 9 --serial /dev/ttyUSB0 --seconds 10`检查，收到约100Hz完整状态、零解析错误、communication_ok=true后，再完成标定和RUN流程。只有串口灯闪、ACK或status不算完整通信通过。
