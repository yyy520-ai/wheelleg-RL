# 旧策略在实测轮摩擦下的仿真复现（2026-11-06）

策略：`outputs/wheelleg-ppo/20261102-body-gyro-v3/best_model.zip`（当前实物部署策略）。20 回合，种子 10000 起，初始俯仰 ±3°。

- `old-policy-no_friction_cap2.8.json`、`old-policy-no_friction_cap0.8.json`：无摩擦，均 100% 合格
- `old-policy-measured_friction_cap0.8.json`、`old-policy-random_friction_cap0.8.json`：加摩擦后 0% 合格，20/20 超出 1 m 行程，平均航向偏差约 39°
- `old-policy-trace.png`：种子 10001 一回合的俯仰/力矩/轮速/漂移对比，红线为起转时刻

摩擦参数：`wheelleg_rl/wheel_friction_20261105.json`；说明见 PROGRESS.md 2026-11-06。
