# 编码记录

基线共有 18 个非 UTF-8 源文件（包括 pack），均先严格按 GB18030 解码再写 UTF-8，
保留每个文件原有行尾与代码文本，没有使用 errors=replace。
freertos.c 在 R3 队列修复中转换；drivers_statistic.cpp 在 R9 修复中转换；
其余 16 个在本次编码提交转换。随后删除的历史模块也先完成了转换。

受硬件文件禁止修改约束，fdcan.c 中已有的 50 个 U+FFFD 保留；
全源码实际存储的替换字符总量仍为 50，未增加。
历史报告把错误解码产生的替换字符也计为“损坏”，该数量不能用作本次验收口径。

转换清单：

- `Algorithm/algorithm_Kalman_IMUCalc.cpp`
- `Algorithm/algorithm_SolveTrajectory.cpp`
- `Algorithm/algorithm_kalman.cpp`
- `Algorithm/algorithm_user_lib.cpp`
- `App/app_ICM42688_drv.cpp`
- `App/app_oled.cpp`
- `App/app_preference.cpp`
- `App/app_serial.cpp`
- `Core/Src/freertos.c`
- `Core/Src/main.c`
- `Device/dev_serial.cpp`
- `Device/dev_system.cpp`
- `ModuleDrivers/drivers_dma.cpp`
- `ModuleDrivers/drivers_statistic.cpp`
- `Protocol/protocol_crc.cpp`
- `Protocol/protocol_judgement.cpp`
- `Protocol/protocol_ui.cpp`
- `pack/priority_ui.cpp`
