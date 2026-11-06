# ground-heading-v4-20261106

策略：`outputs/wheelleg-ppo/20261106-heading-v4` 的 best_model（1,769,474 步），观测 V4，共 21 维（V3 的 18 维 + 航向 + 两轮行程）。
仿真条件：实测摩擦、轮系惯量、16 ms 延迟。6 种条件各 30 回合全部合格；ONNX 闭环 30/30。

运行方式与 11-03 的 ground-free 版相同（control_mode `ground_trial`）：
- 力矩上限 0.8 N·m；任一轮轮速达到 20 rad/s 就停；没有倾角门限和时间限制。
- 航向和轮子行程以第一条 RUN 命令对应的那帧状态为零点，每次拨到 RL 都重新从 0 开始。

启动：`./run_ground.sh`。遥控先拨双下，启动后拨左下右中；停止用双下或 Ctrl+C。
日志：`logs/ground.jsonl`，每帧状态和每条命令都会记录，超过 100 MB 自动轮转，最多保留 4 个备份。
下位机不需要改动。
