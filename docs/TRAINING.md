# GPU训练、评估与导出

## 环境

推荐Linux、Python3.12。已有 `.venv-gpu` 时直接使用，无需重新安装或切换Conda：

```bash
export RL_PYTHON="$PWD/.venv-gpu/bin/python"
./scripts/rl.sh python -c 'import torch; print(torch.__version__, torch.cuda.is_available()); print(torch.cuda.get_device_name(0))'
```

新电脑可建立环境：

```bash
python3.12 -m venv .venv-gpu
.venv-gpu/bin/python -m pip install --upgrade pip
.venv-gpu/bin/python -m pip install -r requirements.gpu.txt
.venv-gpu/bin/python -m pip install -r requirements.in
```

`requirements.gpu.txt`记录CUDA13.0 PyTorch配置，需要匹配驱动；`requirements.linux.txt`记录CPU环境，不要用其中的CPU torch覆盖GPU环境。PPO网络更新在GPU，MuJoCo采样和多数评估在CPU。请求CUDA但不可用会报错，不静默回退CPU。

`RL_PYTHON`优先指定解释器；训练命令其次选择项目 `.venv-gpu`；其他入口兼容Conda `ma`。所有命令在项目根目录运行。

## 从最新舞蹈版本继续训练

`checkpoints/latest`已是验收后的v2模型。整夜脚本默认启用 `--dance-training`，继承该模型的actor，重置critic和优化器，保留发布模型。正式训练由操作者运行：

```bash
cd /home/y/rl
mkdir -p outputs
export RL_PYTHON="$PWD/.venv-gpu/bin/python"
WHEELLEG_LOG="outputs/dance-$(date +%Y%m%d-%H%M%S).log"
nohup systemd-inhibit --what=sleep --mode=block \
  --who=wheelleg-training --why="Leg dance training" \
  env RL_PYTHON="$RL_PYTHON" PYTHONUNBUFFERED=1 \
  ./scripts/train-night.sh \
  --init-run checkpoints/latest --device cuda \
  --steps 33554432 --max-train-hours 8 \
  --envs 8 --n-steps 2048 --batch-size 256 \
  --curriculum-start 0.6 \
  --learning-rate 0.00002 --final-learning-rate 0.000003 \
  --wheel-std-start 0.015 --wheel-std-end 0.006 \
  --eval-interval 1048576 --eval-episodes 4 --eval-seed 150000 \
  --holdout-episodes 16 --holdout-seed 151000 --seed 2026121601 \
  > "$WHEELLEG_LOG" 2>&1 < /dev/null &
tail -F "$WHEELLEG_LOG"
```

最多学习/开发验证8小时或33554432步，先到者结束，独立评估、配对比较、ONNX核验和打包另计，通常需额外约1–2小时，随CPU速度变化。每环境每轮2048步，8环境合计16384步。Ctrl+C退出tail不停止后台训练；保持接电。

`TRAIN_PROGRESS`、`CURRICULUM`、`EVAL_PROGRESS`显示进度，`OVERNIGHT_COMPLETE`表示全流程结束，不表示策略合格。新目录为 `outputs/wheelleg-ppo/pd-dance-时间戳/`；没有本地完成指针时，评估/观看回退到 `checkpoints/latest`。

直接调用训练器要明确v2模式和初始化来源：

```bash
./scripts/rl.sh train-length --run-dir outputs/my-dance-run \
  --init-run checkpoints/latest --dance-training --robust \
  --device cuda --history-frames 5 --steps 2097152 --envs 8 --n-steps 2048
```

完全从头训练可用 `--from-scratch`，不同时传 `--init-run`。`--init-critic`仅适用于观测和奖励完全相同的契约，改变任务时省略。

## 当前训练设计

- 每帧33维、5帧历史、4动作：两轮力矩与两个腿长残差。
- 参考最大±5mm、周期6–10秒，IK为标称±13mm，残差固定±8mm。旧区间插值保留，零参考时继承原物理输出。
- 姿态、位置、航向、速度/转向跟踪、动作变化、关节姿态和停车位置/速度共同约束；停车目标不因回中重置。
- 动作回合约50%，其余保留站立、短推、制动和混合行驶。腿长跟踪权重4、尺度1.5mm，横滚跟踪权重1，课程逐渐推到5mm。
- 轮摩擦来自 `calibration/wheel-friction.json`，轮惯量0.0044kg·m²，轮力矩限0.8N·m，延迟采用实测配置。
- 鲁棒化包含额外延迟0–15ms、轮力矩增益0.8–1.25、间隙0–1.5°、质量/惯量±5%、重心前后±3mm、俯仰偏差±0.5°和角速度偏差±0.005rad/s。随机化范围属于工程假设，不是全套实测辨识结果。

## 评估与打包

```bash
export RL_PYTHON="$PWD/.venv-gpu/bin/python"
./scripts/rl.sh evaluate checkpoints/latest --episodes 16 --seed 152000 --randomized --workers 4
./scripts/rl.sh export checkpoints/latest --output-dir outputs/export-latest --validation-episodes 4
```

单独evaluate默认是零指令站立；训练结束流程会进行多场景独立验收，不能拿站立结果替代移动/动作验收。导出会核验PyTorch/ONNX数值与闭环表现，并绑定spec元数据。

为已保留的ONNX重新打包当前上位机源码：

```bash
mkdir -p outputs
./scripts/rl.sh python -m robot_link.make_ground_bundle \
  --policy-dir deploy/policy --config deploy/ground_config.json \
  --output outputs/upper-dance-latest.zip
```

打包器拒绝覆盖已有ZIP，重复执行请换文件名。新训练run的部署来源为该run的 `deployment/` 与 `deployment/ground_config.json`。

## 判断结果

查看acceptance和配对比较，不能只看回报或模型日期。当前发布保留 [验收结论](../checkpoints/latest/acceptance.json)、[评估摘要](../checkpoints/latest/evaluation-summary.json) 与 [配对摘要](../checkpoints/latest/parking-comparison-summary.json)。

舞蹈要求站立通过、每条腿幅度比例0.8–1.2、最差腿长RMSE≤1.5mm、横滚跟踪RMSE≤1.5°、双轮接地≥95%、关节饱和≤2%、关节偏转≤0.45rad及闭环误差≤0.5mm。独立站立/停车/响应基线保护也需通过，才给出 `dance_ready=true`。

部分行驶与起停尚未合格，不能将dance_ready当作全场景移动合格。`same_actor_as_initial=true`说明没有选出更优actor；当前发布就是这种情况。继续训练不保证改善，候选应与原版同种子比较。

专用单元测试和回归脚本已按要求移除；实际训练评估、模型验收和ONNX校验保留。
