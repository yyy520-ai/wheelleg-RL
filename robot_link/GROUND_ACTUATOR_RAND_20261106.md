# ground-actuator-rand-20261106

策略：`outputs/wheelleg-ppo/20261106-actuator-rand` 的 best_model（3,997,700 步），从 heading-v4 续训而来。观测仍是 V4，21 维，spec 和上一版一模一样。
训练时额外随机化：每回合加 0–15 ms 额外延迟、两轮力矩增益 0.8–1.25、减速箱间隙 0–1.5°；动作变化惩罚 2.0。
仿真验收：15 种条件各 30 回合全部合格；在 +10 ms 等条件下，heading-v4 会出现 6 Hz 振荡、力矩打满，这版没有。ONNX 闭环 30/30。
已知问题：如果延迟恒定为 11–12 ms 或 21 ms，可能出现 22 Hz / 14 Hz 的力矩抖动。实测延迟主要是 16–17 ms，不在这个区间。

运行方式和 ground-heading-v4-20261106 完全相同（control_mode `ground_trial`）：
- 力矩上限 0.8 N·m；任一轮轮速达到 20 rad/s 就停；没有倾角门限和时间限制。
- 航向和轮子行程以第一条 RUN 命令对应的那帧为零点。

启动：`./run_ground.sh`。遥控先拨双下，启动后拨左下右中；停止用双下或 Ctrl+C。
日志：`logs/ground.jsonl`。
下位机不需要改动。
