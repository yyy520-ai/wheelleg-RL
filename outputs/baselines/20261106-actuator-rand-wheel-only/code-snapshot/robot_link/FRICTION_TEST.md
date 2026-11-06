# 轮子起转/转动阻力测试（架空）

目的：测两轮在低速段的**起转阻力**（静摩擦）和**转动阻力**（动摩擦 + 粘滞），左右轮、正反向分开测。结果用于仿真加摩擦，以及上位机的摩擦补偿。

单位都是**命令力矩 N·m**，和策略输出的是同一个量，不是实测轴力矩。

## 测试内容

一次运行跑完整套，左右轮同时测（架空状态下两轮互不影响）。段与段之间只发零力矩，不发 STOP，所以中途不需要重新拨档。

| 阶段 | 做法 | 默认参数 |
|---|---|---|
| 起转 breakaway | 从 0 开始慢慢加力矩，速度 > 0.3 rad/s 并连续保持 3 帧即判定起转，记下起转那一刻的力矩；然后以 2 rad/s 转过 1/8 圈到下一个测量位置，停稳后再测 | 每个方向 8 次（一整圈），加力矩速度 0.2 N·m/s，上限 0.8 |
| 转速保持 speed | 上位机做 PI 闭环把轮速控在目标值，取后半段的平均力矩 | 0.5 / 1 / 2 / 4 / 8 rad/s，每档 3 秒 |

正反两个方向各跑一遍。默认配置最长约 4 分钟，实际一般 1.5～2 分钟。

## 保留的保护

- 遥控双下、遥控失联、MCU 状态或反馈数据失效、硬件故障、CRC 错误 → 立即 STOP
- 任一轮 |速度| ≥ 25 rad/s → STOP（反馈符号异常时会触发这一条）
- 力矩上限 0.8 N·m；下位机 30 ms 收不到新命令自动清零
- 程序结束或 Ctrl+C 都会发 STOP

## 部署（Windows → Pi）

```powershell
cd E:\RL
ssh robot@192.168.5.3 "mkdir -p /home/robot/wheelleg/upper-friction-20261105/robot_link"
scp robot_link/*.py robot@192.168.5.3:/home/robot/wheelleg/upper-friction-20261105/robot_link/
```

## 现场步骤

1. 机体架空固定，两轮悬空、转动不碰任何东西；如果 `wheelleg-ground` 服务还在跑，先停掉：`sudo systemctl stop wheelleg-ground`
2. 遥控先双下，再启动程序：

```bash
cd /home/robot/wheelleg/upper-friction-20261105
/home/robot/wheelleg/.venv/bin/python -m robot_link.upper_v2 \
  --serial /dev/ttyUSB0 --mode friction-test --log logs/friction-01.jsonl
```

3. 拨左下右中，腿站稳后测试自动开始。控制台每 0.5 秒打印一次进度（`progress` 字段）。全部测完会自动 STOP，有异常随时双下即可。
4. 分析（在 Pi 上或拷回电脑都可以）：

```bash
/home/robot/wheelleg/.venv/bin/python -m robot_link.analyze_friction logs/friction-01.jsonl --plot
```

会输出 `friction-01-summary.json` 和 `friction-01-plot.png`。

## 常用变体

- 只测单个轮：`--probe-wheel left`
- 只测起转、多测几次：`--friction-phase breakaway --friction-trials 16`
- 只测转速：`--friction-phase speed --friction-speeds 0.3 0.5 1 2 4`
- 先做短的冒烟测试：`--friction-trials 2 --friction-speeds 1 4`

建议同一配置重复跑 2～3 次（日志文件名换一下），看结果是否一致。

## 怎么看结果

- **breakaway median**：起转力矩。左右轮、正反向的差异就是需要分别补偿的部分。
- **angle/torque**：起转力矩随转角变化明显的话（比如左轮"某段阻尼突然变小"），说明是减速箱啮合或装配问题，补偿只能取中间值，更好的办法是修机械。
- **fit：torque = 动摩擦 + 粘滞系数 × 速度**：转起来以后的阻力。
- **breakaway / coulomb**：静摩擦和动摩擦的比值。比值越大，起转那一下冲得越猛，越容易出现"倾很多才起转、起转就飞快"。
- **(stick-slip)** 标记：这一档 PI 控不平稳，轮子转转停停。低速档出现这个是正常现象，这些点不参与拟合。
- **MuJoCo per wheel**：仿真模型 `*腿轮_joint` 可以直接参考的 `frictionloss` / `damping` 值。

速度保持段的 PI 增益在 [friction_test.py](friction_test.py) 开头（`KP_NM_PER_RAD_S` / `KI_NM_PER_RAD`），是按转动惯量约 0.005 kg·m² 估算的。如果高速档的 speed_std 也很大（明显振荡），把 KP 减半再测。

离线自检：`python -m robot_link.check_friction_test`（用虚拟摩擦轮完整跑一遍流程，不连接任何硬件）。
