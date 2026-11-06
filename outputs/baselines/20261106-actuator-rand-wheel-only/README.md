# 基准：20261106-actuator-rand（仅两轮 RL，四关节 PD）

冻结于 2026-11-06。以后的腿部 RL 实验都以它为对照和续训起点。

- 策略：`best_model.zip`（3,997,700 步），SHA256 `ccd5d524…b63f`；ONNX `deployment/policy.onnx` `ea51e05b…72b4`。
- 观测 V4（21 维），动作 2 维（两轮力矩，×2.8 N·m，实物夹到 ±0.8）。四个髋关节由 MC02 本地 PD 保持站姿（Kp 50，Kd 0.8，±3.5 N·m，目标 0）。
- 仿真验收：15 种条件 × 30 回合全部合格（`acceptance/CHECK_20261106.md`）。
- 实物：第一次测试平衡了 57.5 s，正常停驱。8 Hz 极限环还在，力矩打满约 50%；分析指向轮系机械不刚（`hardware-test-01/ANALYSIS.md`）。
- Pi 上的部署：`/home/robot/wheelleg/upper-ground-actuator-rand-20261106`，部署包 `upper-ground-actuator-rand-20261106.zip`。
- `code-snapshot/`：冻结时的 `wheelleg_rl`、`robot_interface`、`robot_link` 源码；`source/`：训练时 run 目录里拷贝的源码。
- 校验：`sha256sum -c SHA256SUMS`。
