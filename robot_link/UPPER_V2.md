# MC02 v2 上位机

2026-11-02：已支持正式 **RUN**，默认460800/profile5/monitor。首次动作步骤和上下位机分工见 [GROUND_TEST_RUNBOOK.md](GROUND_TEST_RUNBOOK.md)。当前实体MCU的纯通信锁仍在，本轮只部署并监视，没有实物RUN。

| 模式 | 行为 |
|---|---|
| monitor（默认） | HELLO/事件ACK和反馈诊断，不发COMMAND |
| shadow | 有效完整反馈下运行策略，不发COMMAND |
| test | 正式控制门控下发TEST_ONLY，不执行轮力矩 |
| run | profile5/460800，匹配正式策略，完整反馈及腿PD使能后发送轮RUN |
| stop | 显式STOP，退出轮与独立腿PD；须双下重新入档 |

RUN需`--policy-dir`。只有RUN在开始发送后的退出/反馈失效时自动尝试STOP；monitor/shadow/test普通退出不改变独立腿PD。程序默认不后台启动、不自启。

```bash
cd /home/robot/wheelleg/upper-run-20261102
/home/robot/wheelleg/.venv/bin/python -m robot_link.upper_v2 --serial /dev/ttyUSB0 --mode monitor --seconds 5 --log logs/preflight.jsonl
```

控制固件与现场核对完成后的短时RUN命令见操作表。旧profile2仍提供角度监视；profile3保留50 Hz，profile4为历史未实施的60 ms提案，这些profile不允许本上位机RUN。纯通信profile6由`comm_test_client.py`和`policy_comm_test.py`处理，不是执行通道。

## 坐标与期限

- FULL_STATE是`dm_cw_m3508_ccw_v2`模型坐标，不再加q_ref、除减速比或转换IMU轴；profile2 JOINT_STATE才需要加q_ref。
- COMMAND引用FULL帧头sequence/time及mode/zero epochs，一帧最多一次，不使用载荷feedback_sequence，不续租旧动作。
- 源状态+30 ms是MCU最终到期时刻。Pi只估算年龄下界，不跨设备时钟相减。最新反馈处理、推理后复查、运行中失效锁存与STOP已接入。
- RUN要求腿输出位bit2已开，但不要求轮bit3已开；下位机另外检查PD RUNNING和target_reached。后者未上传且仅代表目标斜坡完成。

## 日志语义

`readiness`区分关节参考、完整观测、腿输出和轮输出；`diagnostic_gates`列出阻塞项。`command_run`只统计完成写入的RUN，`run_write_attempts`包括失败/部分写尝试。RUN退出的`stop_result`分别记录STOP写入与随后新状态的输出关闭观察。

profile5没有逐请求接受回报：`command_acceptance_known=false`、`control_ready=false`，不把写入、FULL轮输出位或CAN提交历史等同于每条动作实际执行。`upper_run_gates_pass`只表示上位机可见门槛通过。

实测性能见[真实策略时序报告](POLICY_COMM_TEST_20261102.md)：profile6下993次推理与请求全接受、MCU接收约100.09 Hz，常规构建＋推理中位0.216 ms、首次5.678 ms、源年龄最大14 ms。测量时腿观测未标为有效，不能代替控制动作验收。
