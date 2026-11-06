# 已训练轮足PPO推理包

本包来自本目录记录的最佳仿真策略，尚未在树莓派或实物上验证。

依赖仅为NumPy与ONNX Runtime；树莓派使用ARM64版本，不要复制Windows虚拟环境。
在本目录运行`python infer_sample.py`可读取样例状态并打印力矩请求，不会发送电机指令。

实际状态调用顺序：`load_spec → HeadingTracker()(state) → build_observation(state, spec) → PolicyRuntime.infer(obs)`。
输入float32 [1,18]（V4航向策略为[1,21]，状态需先经过HeadingTracker，每个控制周期开始时reset），输出归一化动作float32 [1,2]；infer同时返回两轮输出轴力矩N·m。
力矩已按±2.8N·m缩放，不能再次乘减速比。M3508/C620电流换算系数仍需实测确认。

训练假设策略100Hz，四关节PD每1ms运行，Kp=50、Kd=0.8、限幅±3.5N·m。
关节/轮子顺序、零点、单位、方向、机身坐标及固定缩放以policy_spec.json和共用观测模块为准。
上一周期力矩应填写下位机回报的当前生效力矩。仿真已建模轮摩擦、轮系惯量和约16 ms控制延迟（见run目录config.json）。

本包未实现串口协议、时间戳新鲜度检查、失联/跌倒保护或下位机电机控制，不能直接连接电机运行。
模型与检查点校验值见manifest.json；仿真ONNX验证结果见上一级onnx-validation.json。
