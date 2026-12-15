# ONNX仿真与键盘

当前后端是MuJoCo，支持加载PPO检查点或部署ONNX；尚未接入第二种物理引擎。下面使用唯一保留的v2模型和部署共用的观测、IK与PD，不连接串口。

## 启动

在Ubuntu桌面终端执行：

```bash
cd /home/y/rl
export RL_PYTHON="$PWD/.venv-gpu/bin/python"
./scripts/rl.sh watch --run checkpoints/latest \
  --engine onnx --viewer image --keyboard --continuous \
  --episode-seconds 120 --travel-limit 5 \
  --motion-amplitude-mm 5 --motion-period 6 \
  --camera-distance 0.45 --camera-fixed-height
```

`checkpoints/latest`自动配套 `deploy/policy/`。自己训练的新run从其 `deployment/`读取ONNX；也可用 `--policy-dir`指定，但spec必须与run一致。无需在命令中填写已删除的旧run路径。

## 按键

先点击仿真窗口，使用英文输入法。

| 按键 | 功能 |
| --- | --- |
| 按住W/S | 前进/后退，默认±0.06m/s；松开回中 |
| 按住A/D | 左转/右转，默认±0.3rad/s；松开回中 |
| 组合按键 | 可边走边转，相反方向互相抵消 |
| 1 / 2 | 同步升降 / 左右交替升降 |
| 0 | 2秒平滑取消腿部动作 |
| 空格 | 移动目标回中并取消动作 |
| R | 重置本回合 |
| P | 暂停/继续，暂停时清除移动键 |
| Q或Esc | 退出；关窗口或终端Ctrl+C也可退出 |

回中仍按契约限加速度减速，不强制清零轮速度。切到其他窗口会清除移动键；空格按住时保持零指令。

启动动作要求站立至少5秒、释放运动键、轮速≤1rad/s、横滚/俯仰≤5°。按键后看窗口/终端的启动或拒绝提示。动作中再按1/2只取消当前动作，平滑退出后再选下一动作；持续按住数字键不重复触发。移动键也会取消动作。

上述命令用±5mm、6秒周期、默认18秒动作窗口。每回合120秒或跌倒/接地、路径误差超5m等终止条件后自动重置；continuous只让它持续开始新回合。5m是相对指令路径的位置误差，不是总行程；回放允许(0,20]m，训练/正式评估环境仍限制(0,1]m。

## 看清动作与调整

窗口底部显示左右腿参考/实测毫米偏移。`--camera-fixed-height`只跟随水平位置，避免镜头跟着机身升降掩盖动作；`--camera-distance`允许0.2–3m。

最新模型参考最大每腿±5mm、腿长往返约1cm；周期只允许6–10秒。可用 `--motion-amplitude-mm 3`先看小幅，也可用 `--motion-duration 12`缩短动作窗口。再扩大幅度需要更新机构工作空间、契约并重新训练，不直接改spec。

移动速度可在契约范围内调整，例如 `--speed 0.04 --yaw-rate 0.2`，最高分别0.15m/s和0.5rad/s。

## 无窗口运行

```bash
./scripts/rl.sh watch --run checkpoints/latest --engine onnx \
  --headless --episodes 1 --episode-seconds 1 --travel-limit 5
```

键盘模式使用image窗口，Linux经EGL渲染；没有图形桌面的SSH会话不能直接显示Tk窗口。原生MuJoCo窗口可用 `--viewer native`做自动回放。改为 `--engine ppo`可读取保留的训练检查点。
