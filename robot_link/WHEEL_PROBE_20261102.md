# 2026-11-02 架空轮链路核对与探测记录

当前已完成两轮架空初步链路核对：用户确认左右轮均明显转动，正电流时从输出轴看向电机均为逆时针，且正常停驱。最终保持OFF，串口已释放，没有下一次自动试跑。尚未进行自由下地或平衡验收；本轮没有修改模型、重新训练或加入摩擦补偿。

## 右、左单轮结果

两次均为确定性单轮探测，另一轮请求保持0；采用0.4 N·m/s斜坡、上限0.8 N·m、保持0.3秒、采样轮速到2 rad/s触发停止。都在到达0.8 N·m之前由速度条件结束，不含策略推理。

| 项目 | 右单轮 | 左单轮 |
|---|---:|---:|
| RUN请求数 / 活动FULL数 | 110 / 110 | 88 / 87 |
| 首末RUN写入跨度 | 1.088008 s | 0.868629 s |
| RUN写入频率 | 100.183 Hz | 100.158 Hz |
| 实际最大请求 | 0.435180 N·m | 0.347428 N·m |
| 活动FULL最高采样轮速 | 2.530305 rad/s | 2.121311 rad/s |
| OFF后的最后FULL速度 | 2.895672 rad/s | 2.246736 rad/s |
| 用户目视 | 明显转动、逆时针、正常停驱 | 明显转动、逆时针、正常停驱 |

两次`exit_reason=wheel_probe_speed_limit`，STOP写出后新STATUS/FULL均为OFF、`last_reason=7`、腿轮输出位0、两轮CAN力矩历史为0；CRC/帧头/解析错误及STATUS.tx_errors均0。速度条件是停驱触发值，不是瞬时机械限速；OFF后仍有短时惯性速度不等于继续驱动。右侧只读采样随后记录rpm 60、−24、0，再之后26个采样均0；用户也确认左右正常停驱。

右轮最后连续加速段为8个FULL、首末69 ms，速度从0.098158到2.530305 rad/s，CAN历史0.407498→0.435125 N·m；此前0.199～0.211 N·m也出现过短促速度段后归零。左轮最后连续正速度段为11个FULL、首末100 ms，速度从0.087252到2.121311 rad/s，CAN历史0.302996→0.342935 N·m；此前0.175～0.183 N·m也有短促段。**0.435/0.347 N·m是达到速度条件前后的请求值，不能当成精确静摩擦阈值；N·m来自命令/模型换算，并非实测力矩。**

机械手转反馈：两轮都能转过完整一圈，右轮起转更费力，转起来后阻力感觉相近；用户未发现右轮装配干扰或卡线。方向最初未看清，后续用户补充确认右轮也为逆时针，当前两轮正方向均已确认。

右单轮电流trace共189点、14点owned/state2，右提交码和反馈码随斜坡增长，左提交码保持0。cycles/confirmed从1931/1930到2151/2150，新增220批提交及220批确认；差1为之前保留，错误/expiry/faultstage没有增加。采样非原子、间隔中位76.97 ms，只判断多点趋势，不将raw反馈码直接换算N·m。没有提供左单轮独立电流trace，不能借用右trace当作左轮电流测量。

## 当前程序与部署

探测程序支持right/left/both选取，peak≤0.8 N·m；默认仍为both/0.4 N·m。最新探测目录为`/home/robot/wheelleg/upper-probe-right-20261102`，右、左两次均使用该目录。原策略RUN保留在`/home/robot/wheelleg/upper-run-20261102`。本页不是继续输出指令；最终OFF、串口已释放、没有自动试跑。

## 历史：首次双轮0.4 N·m探测

首次双轮同正向探测132条RUN、134个接受FULL，其中131个轮输出位开启；首末RUN 1.309013秒、100.075 Hz，计时正常完成后主动STOP。最高采样速度未达到2 rad/s，该次没有触发速度停止路径。

左轮>+0.05 rad/s连续26帧/250 ms，首次CAN历史约0.202998 N·m，峰值1.548721 rad/s；随后在历史力矩继续从0.315007增至0.399990 N·m时，连续52帧/511 ms速度为0。右轮仅两帧>0.05 rad/s，活动绝对峰0.125425 rad/s；用户当时只能看右轮，报告基本没动。**保留“左轮暂态响应后又停”的原始现象，不把0.203 N·m作为固定静摩擦参数。** 后续单轮成功不抹去该记录，也不代表已识别完整摩擦模型。

## 历史：低力矩电流证据

03-current运行272条RUN、约100.042 Hz，正常STOP；只读采样109点、21点owned/state2，右/左提交电流码中位[-471,416]、反馈码中位[-481,423]，活动raw rpm均0，反馈年龄0～1 ms。采样非原子、间隔中位128.5 ms，只支持小电流已建立的趋势。cycles/confirmed从1125/1125到1669/1668，tx_errors/expiry/faultstage均0，正常STOP可取消最后在途批次，差1不构成CAN失败证据。

## 原始记录与统计

- 右单轮：[RUN日志](../outputs/robot-link/wheel-probe-right-20261102-01.jsonl)、[电流trace](../outputs/robot-link/wheel-probe-right-current-20261102-01.jsonl)、[独立统计](../outputs/robot-link/wheel-probe-right-20261102-01-summary.json)
- 左单轮：[RUN日志](../outputs/robot-link/wheel-probe-left-20261102-01.jsonl)、[独立统计](../outputs/robot-link/wheel-probe-left-20261102-01-summary.json)
- 首次双轮：[逐帧日志](../outputs/robot-link/wheel-probe-20261102-01.jsonl)、[统计](../outputs/robot-link/wheel-probe-20261102-01-summary.json)
- 03低力矩：[RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-03-current.jsonl)、[电流trace](../outputs/robot-link/canfix-current-trace-20261102-01.jsonl)、[前三次canfix统计](../outputs/robot-link/canfix-wheel-run-summary.json)

profile5没有逐命令正式执行回报；命令写出、CAN历史、电机编码器速度和用户目视分开记录。采样极值不等于连续时间全部极值，尚未完成自由下地、平衡或长期运行验收。
