# v3 训练与导出

仿真环境用 MuJoCo 采样，PPO 的网络更新可用 CUDA。通过 `RL_PYTHON` 选择环境，或让脚本查找本机的 Conda 环境。依赖见 `requirements.in` 和 `requirements.gpu.txt`。

```bash
export RL_PYTHON="$PWD/.venv-gpu/bin/python"
"$RL_PYTHON" -c 'import torch; print(torch.__version__, torch.cuda.is_available())'
./scripts/train-night.sh --from-scratch --device cuda --steps 8388608
```

脚本默认创建新训练目录，启用停车奖励、独立种子验证、ONNX 导出与上位机打包。采样进度看 `TRAIN_PROGRESS`，评估进度看 `EVAL_PROGRESS`。模型质量以路径、停车、起停响应和运行故障指标为准。

将 `RUN_DIR` 设为训练产物目录。继续训练时将 `--init-run` 指向自己保存的 PPO 训练目录。保留发布 ONNX 用于部署与比较，它由两个 PPO actor 合成，无法作为单个 PPO 优化器的续训点。

```bash
./scripts/rl.sh evaluate "$RUN_DIR" --episodes 16 --seed 152000 --randomized --workers 4
./scripts/rl.sh export "$RUN_DIR" --output-dir outputs/new-export --validation-episodes 4
```

`wheelleg_rl.arc_trial_candidate` 使用两份训练检查点合成策略。实验编号 V7 和 V10 分别对应基线和轮力矩修正分支。复现融合需要原训练目录，仓库提供合成后的 ONNX 和配对仿真结果。 [左弧评估](evidence/arc-simulation.json)
