# 2026-11-02 策略推理与真实 MCU 通信时序

**10 秒短测通过：993 次真实策略推理产生993条TEST_ONLY请求，正式回报全部匹配且接受，MCU接收请求约100.09 Hz。** 波特率460800、profile6、源状态起算30 ms。腿与轮的输出使能全程0，未发送RUN。

原始日志：[mc02-policy-test-20261102-01.jsonl](../outputs/robot-link/mc02-policy-test-20261102-01.jsonl)。机器汇总：[mc02-policy-test-20261102-summary.json](../outputs/robot-link/mc02-policy-test-20261102-summary.json)。

## 使用的策略与路径

- Pi 5 当前策略：`/home/robot/wheelleg/current-policy`，实际指向 `policy-20261101-motor-directions`。
- ONNX SHA256：`739a0be4068585594e25f2d6b58446a7ac6ee4dd965919fcff2dc7ea8cdc7e92`，已与本地部署包核对。
- 正式观测构建与运行器：`decode_full → policy_state → build_observation → PolicyRuntime.infer`，CPUExecutionProvider，线程数1；无二次坐标/减速比转换。
- 新测试入口：[policy_comm_test.py](policy_comm_test.py)。复用下位机独立客户端的帧解析和正式回报对账，通过新增 `Probe.make_request()` 在推理后构建TEST请求。生产 `upper_v2/full_v2` 的控制门控未变。
- 推理输入来自实际FULL_STATE的数值；上一动作仍用真实已提交CAN的历史，不用本次TEST输出回灌。

## 实测结果

频率按稳定收发跨度计算，10秒总时长包含HELLO等待，所以总数993而非1000。

| 指标 | 结果 |
|---|---:|
| FULL_STATE / 推理 / 请求 / 正式匹配回报 / 接受 | 993 / 993 / 993 / 993 / 993 |
| MCU FULL源时间统计频率 | 100.020 Hz |
| Pi 实发控制请求频率 | 100.081 Hz |
| MCU 正式回报中的请求接收频率 | 100.091 Hz |
| MCU 请求接收间隔 p50 / p95 / max | 11 / 12 / 13 ms |
| MCU 收到请求时源状态年龄 p50 / p95 / max | 8 / 8 / 14 ms |
| 请求发送到正式回报 RTT p50 / p95 / max | 5.814 / 10.823 / 13.743 ms |
| MCU 回报排队 p50 / p95 / max | 0 / 5 / 8 ms |
| 接收时剩余源期限 min / p50 | 16 / 22 ms |
| 相邻接受请求的期限覆盖余量最小值 | 9 ms |
| 缺报 / 拒绝 / 无效回报 / CRC错误 / 队列溢出 | 全部0 |
| 最后回报的测试租约到期次数 / 计算出的连续覆盖空窗 | 0 / 0 |
| 全程腿 / 轮 / STATUS输出使能非零帧数 | 0 / 0 / 0 |

MCU接收请求频率使用同一会话的 `(N-1)/(最后mcu_receive_us-首次mcu_receive_us)`。所有MCU时间量化为1 ms。Pi RTT只减Pi自己的时钟，源年龄/排队/覆盖只用MCU时钟。

## 推理耗时

没有事先暖机。策略运行器加载耗时96.882 ms，在串口测试计时前完成。第一条真实反馈触发首次推理，其观测构建0.359 ms、运行器推理5.319 ms，合计 **5.678 ms**。

以下常规统计排除上述首次调用，包含剩余992次：

| 阶段 | 中位数 | P95 | 最大值 |
|---|---:|---:|---:|
| 解码与观测构建 | 0.135 ms | 0.140 ms | 0.207 ms |
| 策略运行器推理 | 0.081 ms | 0.086 ms | 0.142 ms |
| 观测构建＋推理 | 0.216 ms | 0.226 ms | 0.349 ms |
| FULL解析完成至请求发送时间戳 | 0.255 ms | 0.266 ms | 0.398 ms |
| pyserial.write调用 | 0.025 ms | 0.026 ms | 0.041 ms |

运行器推理包括ONNX执行、输出检查和力矩限幅；串口write耗时是主机调用时间，不是上线时间。请求帧头Pi时间戳在推理后、编码/写入前记录，RTT包含少量编码与提交开销，不混入推理耗时。MCU源状态年龄自然包含状态上传、Pi调度/观测构建/推理及命令回程。

993条请求均携带实际非零策略结果：右轮约−0.04380～−0.02354 N·m，左轮约0.01689～0.03584 N·m；仅作为TEST数据校验，未被执行。

## 结论与测量边界

当前策略计算开销小，真实链路加入推理后仍达到约100 Hz，30 ms源期限保留；无需因本轮推理耗时放宽到60 ms。首次推理也在期限内，后续控制启动时可在开放输出前完成模型加载与暖机。

**全部993帧的完整观测有效位仍为0，腿模型有效掩码为0，IMU有效、轮模型掩码为3。** 为测算力，本专用profile6测试使用收到的有限诊断数值，原始有效位如实保留并计数；没有伪造姿态或放开生产控制门控。因此本轮验证的是推理与通信时序，不验证动作质量、电机执行、标定结果或站立平衡。

每次仅对最新FULL推理；推理后重新检查输入、会话/epoch与解析错误，旧结果不积压发送。任一输出使能位出现时测试退出。本轮没有推理错误、过期跳过或被新状态替代的请求。

测试已退出，串口已释放，树莓派保持运行。本轮只进行了一次10秒真实策略测试。

## 后续复现

```bash
cd /home/robot/wheelleg/upper-v2-20261101
/home/robot/wheelleg/.venv/bin/python -m robot_link.policy_comm_test \
  --serial /dev/ttyUSB0 --policy-dir /home/robot/wheelleg/current-policy \
  --seconds 10 --log /home/robot/wheelleg/logs/mc02-policy-test-next.jsonl
```

日志使用新文件名，防止多轮统计混在一起。需保留 `/home/robot/wheelleg/comm_test_client.py`，本轮已同步支持 `make_request()` 的版本。该入口只有TEST_ONLY，没有RUN参数。
