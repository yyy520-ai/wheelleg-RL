# v3 实车部署（Profile 9）

## Ubuntu 打包和传送

从仓库根目录生成上位机 ZIP。默认使用树莓派串口 `/dev/ttyUSB0`。

```bash
export RL_PYTHON="${RL_PYTHON:-$PWD/.venv/bin/python}"
./scripts/rl.sh python -m robot_link.make_ground_bundle \
  --policy-dir deploy/policy --config deploy/ground_config.json \
  --output outputs/releases/upper-v3.zip
read -rp "树莓派 IP " PI_HOST
scp outputs/releases/upper-v3.zip robot@"$PI_HOST":~/
ssh robot@"$PI_HOST"
```

若同名 ZIP 已存在，请指定新的输出路径并同步修改传送文件名。

## STM32 固件

车上的配套 Profile 9 固件可沿用。需要重建时，在 Windows 的 `下位机/` 工程目录执行以下命令。

```powershell
pwsh -NoProfile -File .\Scripts\build.ps1 -Uv4Path 'C:\Keil_v5\UV4\UV4.exe'
```

产物为 `MDK-ARM/Build/default/RM_Ground_Template_profile9_ground.hex`。 [构建](../下位机/Docs/build.md) · [烧录](../下位机/Docs/flash.md)

## 树莓派检查和运行

解包后在该目录启动 Python 模块。树莓派推理依赖 NumPy、ONNX Runtime、pyserial。

```bash
mkdir -p ~/wheelleg-v3
unzip -o ~/upper-v3.zip -d ~/wheelleg-v3
cd ~/wheelleg-v3
~/wheelleg/.venv/bin/python -m robot_link.ground_control --config ground_config.json --validate-only
~/wheelleg/.venv/bin/python -m robot_link.check_link --profile 9 --serial /dev/ttyUSB0 --seconds 10
```

校验阶段遥控保持 OFF。`--validate-only` 校验权重和策略契约，全程不打开串口。`check_link` 只发握手与 ACK，确认 `communication_ok=true`、约 100 Hz 完整状态帧和零解析错误。串口设备变化时同步更新检查命令和 `ground_config.json`。

完成机械零位校准后，在空旷地面运行。启动时先双开关向下，再切换至左下右中，等待终端进入 RUN。

```bash
~/wheelleg/.venv/bin/python -m robot_link.ground_control --config ground_config.json --run
```

| 遥控 | 功能 |
| --- | --- |
| 顶部双下 | OFF，停止输出 |
| 顶部左中右下 | ZERO，按机械零位流程校准 |
| 顶部左下右中 | RL |
| 右摇杆上下 ch[1] | 前后速度 |
| 右摇杆左右 ch[0] | 转向 |
| 右摇杆回中 | 减速并保持停车位置和航向 |

默认 RUN 上限 30 秒。`--continuous` 可取消时长限制，停机保护仍生效。结束时检查 `outputs_disabled_observed=true`。

控制日志滚动保存到 `logs-length/`。每次更新可在树莓派导出回放。

```bash
~/wheelleg/.venv/bin/python -m robot_link.trial_report \
  --log logs-length/ground.jsonl --timeline replay.html --output trial-summary.json
```
