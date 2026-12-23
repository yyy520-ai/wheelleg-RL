# 烧录

1. 先按 build.md 构建成功。使用脚本确认新生成的 `MDK-ARM/Build/default/RM_Ground_Template_profile9_ground.hex`；
   在 Keil GUI 中 Rebuild 时，也可使用本次生成的 `RM_Ground_Template.hex` 或 AXF，不能沿用旧产物。
2. 打开 `MDK-ARM/RM_Ground_Template.uvprojx`，选择同名 target。
3. 在 Options for Target → Debug 中核对调试器。工程当前预配的是 **ULINK2**
   （`RM_Ground_Template.uvprojx` 中 `Flash2 = BIN\UL2CM3.DLL`、`DriverSelection = 4101`）；
   若改用 ST-Link/J-Link，必须先在这里换成对应驱动，并在 Settings 中确认 SWD 接口与目标电压。
   不要只改接线不改这里——否则 Load 会失败或连到错误的目标。
4. 在 Utilities / Flash Download 中核对 STM32H723 对应 Flash 算法及工程链接区间；
   不要把别的芯片算法或旧工程映像用于本目标。
5. 硬件接线、供电和调试器连接确认后，由操作者执行 Load，并检查校验结果。

当前主线为 profile 9，正常构建支持受模式、反馈与 TTL 门控的四关节 PD 和双轮力矩输出；
不能将默认构建视为“永不输出”。烧录前保持遥控 OFF，并按当前部署流程确认标定和输出条件。
构建、实际烧录及硬件验收应分别记录；源码包本身不证明本次目标构建或烧录成功。
CubeMX 重生成可能覆盖手工维护的 FreeRTOS 任务设置，必须先对比生成结果。
