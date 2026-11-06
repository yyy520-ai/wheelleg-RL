# 2026-11-02 MCU 与树莓派串口实测记录

后续已完成加入真实策略推理的独立短测，993条请求全部接受、MCU控制请求约100.09 Hz，见[策略推理实测](POLICY_COMM_TEST_20261102.md)。本文以下保留此前不含推理的通信基线。

**结果：真实 MCU 与树莓派纯通信短测通过。** 用户烧录新版并重新上电后，在 460800 8N1 / profile 6 下完成 10 秒测试；980 条零力矩 TEST_ONLY 全部有正式回报且被接受，源时间统计约 100 Hz，CRC/缺报/拒绝/测试租约中断均为 0。没有运行策略推理或电机闭环。

本轮已读取下位机对话「了解项目历史对话 (2)」最新两轮，使用 `MC02_COMM_TEST_ONLY=1` 专用固件与配套测试脚本。接线为 MCU UART10 经 CH340 接树莓派 `/dev/ttyUSB0`，SSH 为 `robot@192.168.5.3`。

## 正式实测结果

原始逐条回报：`outputs/robot-link/mc02-comm-test-20261102-03.jsonl`。

机器可读汇总：`outputs/robot-link/mc02-comm-test-20261102-summary.json`。

| 指标 | 结果 |
|---|---:|
| 请求 / 正式匹配回报 / 接受 | 980 / 980 / 980 |
| 单次会话 / CONTROL_STATUS / FULL_STATE | 1 / 99 / 980 |
| MCU 源时间间隔统计频率 | 100.020 Hz |
| Pi 请求速率 | 100.025 Hz |
| MCU 源时间间隔 min / p50 / p95 / max | 8 / 10 / 12 / 12 ms |
| MCU 接收时源状态年龄 min / p50 / p95 / max | 7 / 8 / 8 / 9 ms |
| Pi 请求至正式回报 RTT p50 / p95 / max | 6.007 / 9.303 / 9.409 ms |
| MCU 回报构建排队 p50 / p95 / max | 0 / 5 / 5 ms |
| 请求接收时剩余源期限 | 21～23 ms |
| 相邻接受请求的期限覆盖余量 | 9～15 ms，979 个间隔均大于 0 |
| 拒绝 / 缺报 / 无效回报 / 回报队列溢出 | 0 / 0 / 0 / 0 |
| Pi 与 MCU 帧头 / 整帧 CRC 错误 | 均为 0 |
| 最后回报的 test_expired_count | 0 |
| FULL 腿 / 轮 enabled 非零帧数 | 0 / 0 |
| STATUS output_enabled 非零帧数 | 0 |

MCU 时间量化为 1 ms。RTT 只减 Pi 自己的时钟；源年龄、排队与覆盖余量只使用 MCU 时钟。覆盖余量按 `前一接受请求 reference_sample_us + 30000 - 下一请求 mcu_receive_us` 计算，最小 9 ms；没有把 MCU 和 Pi 的时钟直接相减。测试结束后最后一条测试租约自然到期是正常行为，最后回报不覆盖停止发包后的那次到期。

980 帧而非 1000 帧是因为 10 秒包含握手等待；稳定阶段速率由相邻源时刻跨度计算。最新 FULL 显示 IMU 有效、轮模型掩码 3、腿模型掩码 0、完整观测无效；这不妨碍纯通信测试，但不能据此宣称控制观测已经就绪。

**本次结果支持保留 460800 / 100 Hz / 源状态起算 30 ms，不需要为本条通信链路放宽到 60 ms。** 本轮只有零力矩 TEST_ONLY，不含 ONNX 推理，不验证电机执行、实际平衡或长时间可靠性。测试程序已退出，串口已释放，树莓派保持运行。

## 脚本与固件

已部署脚本：`/home/robot/wheelleg/comm_test_client.py`；虚拟环境：`/home/robot/wheelleg/.venv/bin/python`。

脚本小改动仅补充同会话 FULL 源时间间隔/频率、腿轮与 STATUS 输出位计数、最新 FULL 有效性；不改变 TEST 发送、协议或门控。现有客户端离线检查及新增统计定向检查通过，部署文件 SHA256 已核对为 `6D945A97105AF8A47DAD6E0B59E8AE1AC62D55F3DB7566D25A135EB81004E4AD`。

用户确认烧录并重新上电的目标产物：`下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template_comm_test.hex`。本地 HEX SHA256：`198967BB66FB037CB8757C78E4F33FB3EFF9619F49537873814708D4FC999FF8`；本轮未从 MCU Flash 读回做二进制比对，线上 profile 6 和 REPORT.flags bit0 已证实运行纯通信模式。

## 启动问题及解决过程

- SSH 已连到 `robot@192.168.5.3`；树莓派枚举出 CH340 `/dev/ttyUSB0`，检查时没有其他上位机程序占用。
- 已部署下位机配套 `Scripts/comm_test_client.py` 到 `/home/robot/wheelleg/comm_test_client.py`，使用已有虚拟环境及 pyserial。
- 首次在 460800 下运行 10 秒：收到 1401 个无法组成 WL 帧的字节，无有效握手、无 COMMAND 请求、无正式回报。日志：`outputs/robot-link/mc02-comm-test-20261102-01.jsonl`。
- 被动读取各 2 秒：460800 下是重复的 `f8/78/80/00` 等字节；115200 下出现完整 `57 4c 02 01` HELLO，载荷为 `(1,1,2,100,2.8)`。
- 随后在 115200 下做 3 秒仅握手诊断（不发送 TEST/STOP/RUN）：解析到 6 个 CRC 正确的 HELLO，发送 profile 6 HELLO_ACK 后仍只收到 HELLO，没有 STATUS/FULL/REPORT。

## 首轮诊断（已解决）

首轮线上发送速率是 **115200**，与最新交付的纯通信固件 **460800** 不一致。用户随后确认之前忘记烧录，已补烧。补烧后第一次 10 秒没有收到字节（`-02.jsonl`），用户重新上电后恢复 460800 HELLO，随后正式 `-03.jsonl` 测试通过。

最初的 HELLO 只证明 MCU→Pi 接收方向；最终 980 条请求与回报对账已经验证双向链路。本助手没有烧录下位机，烧录与重新上电由用户完成。

## 后续复现命令（本轮已完成，无需重复运行）

接线为 UART10 PE3 TX→USB-TTL RX、PE2 RX←TX、GND 共地。目标 HEX：

`下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template_comm_test.hex`

当前文件 SHA256：`198967BB66FB037CB8757C78E4F33FB3EFF9619F49537873814708D4FC999FF8`。

后续确需复现时使用新的日志文件名：

```bash
cd /home/robot/wheelleg
.venv/bin/python comm_test_client.py --serial /dev/ttyUSB0 --baud 460800 --seconds 10 --log logs/mc02-comm-test-next.jsonl
```

检查正式回报逐条匹配、源年龄严格小于 30 ms、CRC/缺报/队列溢出，以及稳定反馈频率。RTT 仅使用 Pi 时钟；源年龄/排队使用 MCU 时钟（1 ms 分辨率）。不要用旧上位机 profile 5 或控制版的「进入 RL」步骤替代本次纯通信流程。
