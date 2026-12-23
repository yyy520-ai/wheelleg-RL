# 构建

目标：STM32H723VGTx，Keil target `RM_Ground_Template`，ARMCC 5。
本机实测环境：uVision 5.43.1.0（`D:\k5`）/ ARMCC 5.06 update 5 (build 528)。
不同 uVision/ARMCC 小版本编出的镜像尺寸会有几十到几百字节差异，属环境差异，不是工程依赖变化。
需要安装对应 STM32H7 Device Pack（本机为 Keil.STM32H7xx_DFP 4.1.3），且 Keil 许可证允许当前程序规模。

```powershell
pwsh -NoProfile -File .\Scripts\build.ps1
pwsh -NoProfile -File .\Scripts\build.ps1 -Uv4Path 'C:\Keil_v5\UV4\UV4.exe'
```

路径优先级：显式参数、`KEIL_UV4_PATH`、PATH 中 UV4.exe、常见安装目录。
不存在的显式路径直接失败。`D:\k5\UV4\UV4.exe` 只适用于该位置确实安装 Keil 的机器。
脚本执行全量 Rebuild，要求 0 Error / 0 Warning，否则失败；超时默认 240 秒。
正常控制构建还会检查 HEX 是本次生成，再复制为 `RM_Ground_Template_profile9_ground.hex` 并输出 SHA256。
产物位于 `MDK-ARM/Build/default/`，日志为 `MDK-ARM/Build/build.log`，均不入库。
Keil 在构建时自动生成 `MDK-ARM/RTE/` 内容，不需提交。

源码变更后可运行 `pwsh -NoProfile -File .\Scripts\update-project.ps1` 同步分组；
默认不参与编译的模块和删除决策见 modules.md。当前只承诺一个 target，不承诺旧产物目录里的“变体”。

源码包：`pwsh -NoProfile -File .\Scripts\package.ps1 -OutputPath <新zip路径>`，包含 Docs 与许可证。
干净验证使用本地仓库克隆指定分支，构建该克隆；不依赖未提交文件，不访问远端。

## 发布说明

专用主机回归与测试夹具已从当前发布移除。构建使用上述Keil工程和脚本；实车通信由树莓派check_link验收，模型配置由validate-only校验。历史主机检查结果不代替本次目标编译和烧录。
