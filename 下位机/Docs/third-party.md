# 许可与来源

项目自身代码采用根目录 MIT LICENSE。版权署名暂用已有贡献者的集合名称
`RM Ground Template contributors`，发布前由维护者确认具体版权主体及既有代码授权。
本次不重新授权第三方代码，不以项目 LICENSE 覆盖它们的原始声明。

| 范围 | 保留的许可依据 |
| --- | --- |
| Drivers/CMSIS | 目录内 LICENSE.txt 与各文件版权声明 |
| Drivers/CMSIS/Device/ST/STM32H7xx | 目录内 LICENSE.txt |
| Drivers/STM32H7xx_HAL_Driver | 目录内 LICENSE.txt |
| Middlewares/Third_Party/FreeRTOS | Source/LICENSE |
| Middlewares/DSP | LICENSE.txt（Apache-2.0），匹配的 DSP 1.5.2 头与 M7 库；来源及哈希见 dsp.md |
| pack/priority_ui.* | 原注释署名 Isaac；项目 MIT 不授予这部分额外许可，已从当前树移除，仅可在历史追溯 |
| Algorithm、ModuleDrivers 等包含原作者声明的文件 | 保留文件内声明；无明确授权的来源由维护者进一步确认 |

根目录旧判定报告是历史审计材料，不是当前验收结果。此次修复依据用户提供的 v2 §7
及任务硬约束；不导入其他整机工程源码。
