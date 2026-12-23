# 用发布策略跑 MuJoCo

在桌面终端从仓库根目录执行。已有训练环境可设置 `RL_PYTHON` 指向其 Python。

```bash
./scripts/rl.sh watch --keyboard --continuous --episode-seconds 120
```

| 按键 | 动作 |
| --- | --- |
| W / S | 前进 / 后退 |
| A / D | 左转 / 右转，可与 W/S 同按 |
| 松开方向键或空格 | 速度和转向指令回中 |
| P / R / Q | 暂停 / 重置 / 退出 |

点击窗口获取键盘焦点。默认键盘速度 0.06 m/s，转向 0.3 rad/s，可用 `--speed`、`--yaw-rate` 调整至策略上限。按需使用 `--travel-limit` 调大仿真回放的路径误差上限。

```bash
./scripts/rl.sh watch --headless --episodes 1
./scripts/rl.sh evaluate --episodes 4 --seed 10000
```

两条命令默认运行 `deploy/` 对应的 ONNX、地面 MJCF 和标定参数，全程只在本地仿真。评估报告写入 `outputs/evaluation-local.json`。新训练的 PPO 策略可用 `watch --run <目录>` 或 `evaluate <目录>` 单独比较。
