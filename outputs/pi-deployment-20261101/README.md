# 树莓派真实策略部署与耗时实测

日期：2026-11-01（Asia/Hong_Kong）。通过SSH在 robot@192.168.5.3（wheelleg-pi）部署并实测。

策略来源：E:/RL/outputs/wheelleg-ppo/20261101-calibrated-pd-wheels/deployment。
树莓派版本目录：`/home/robot/wheelleg/policy-20261101`。
当前入口：`/home/robot/wheelleg/current-policy`，符号链接指向上述目录。
`/home/robot/wheelleg/CURRENT_POLICY.txt` 记录当前实际路径。此前根目录只有合成测试模型，未发现正在运行的真实策略服务；本次部署没有设置开机启动或电机控制服务。

已上传ONNX、冻结接口、竖直标定参考、标定换算模块、离线推理程序、200组仿真状态与Windows参考输出、测试脚本。14个文件SHA256检查通过，200组树莓派输出与Windows输出最大差为0。

## 性能

| 测试 | 中位数 | P95 | 最大值 |
|---|---:|---:|---:|
| 单次ONNX Session.run，10000次 | 0.022556 ms | 0.024889 ms | 0.076056 ms |
| 连续计算：标定换算＋观测＋推理＋力矩缩放，10000次 | 0.168519 ms | 0.178205 ms | 0.247519 ms |
| 100Hz定时循环中的上述计算，3000次 | 0.270370 ms | 0.275446 ms | 0.399500 ms |

100Hz循环运行约30秒，实测99.99981Hz，跳周期0、计算完成超过本周期截止时间0。启动间隔P95为10.002762ms，最大10.055037ms。模型Session加载约91.15ms（一次性初始化）。循环计算中位数约占10ms周期的2.7%，这不是整机CPU占用率。

测试前后温度均约55.4°C，`get_throttled=0x0`。结果仅代表本次负载与短时测试，不是硬实时保证。

## 复测

树莓派终端执行：

```bash
~/wheelleg/.venv/bin/python ~/wheelleg/current-policy/infer_sample.py
~/wheelleg/.venv/bin/python ~/wheelleg/current-policy/benchmark_pi_policy.py
```

benchmark会在版本目录更新pi-benchmark.json，测试约30秒加初始化和连续计时。

测试使用录制的仿真状态和合成编码器偏置/方向，未读取真实传感器，未包含TCP/UART传输、MC02或电机输出。真实电机方向、上电定位读数、速度单位仍须核实；计算速度满足100Hz的余量不等于实际控制闭环已经验证。

本地原始报告：pi-benchmark.json。原始早期合成网络保留，没有作为新策略替代品使用。
