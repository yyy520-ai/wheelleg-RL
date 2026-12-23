# DSP 库决策

本机找到 ARM CMSIS Pack 5.2.0 自带的 CMSIS-DSP 1.5.2，采用
`arm_cortexM7lfdp_math.lib`：Cortex-M7、小端、硬件双精度浮点，
对应工程已有 `Cortex-M7.fp.dp` / `FPU3(DFPU)` 目标设置。
移除旧 M4F 库，同步该发行版的 arm_math.h、arm_common_tables.h、arm_const_structs.h，
避免把 1.4.5 头与 1.5.2 二进制混用；保留其 Apache-2.0 LICENSE 与原始版权声明。
这是第三方依赖替换，不是源码整体格式化；硬件初始化和目标 CPU 设置均不改变。

来源：本机 Keil ARM/CMSIS Pack 5.2.0（不是其他机器人仓库）。
库 SHA-256：`18dfd68a617078f0f6b698f8336df5ab915e9c05e659acde60796867c9213188`。

kalman_filter.h 中的旧处理器宏示例位于注释内；实际由 target 统一选择 ARM_MATH_CM7。
构建与链接验收见 acceptance.md；未进行实机数值/性能测试。DSP 型号选择已闭环，
目标板上的算法性能和精度仍属于后续硬件验收。
