# 2026-11-02 首次扶持测试现场记录

## 2026-11-02 当前：两轮架空初步链路核对完成，最终OFF

右/左单轮探测分别110/88条RUN、约100.183/100.158 Hz；最大请求0.435180/0.347428 N·m时达到速度条件，活动峰值2.530305/2.121311 rad/s。两次均触发速度停止并正常STOP，新状态OFF、reason7、腿轮输出位0、CAN力矩历史0。用户确认左右均明显转动，正电流从输出轴看向电机均逆时针，正常停驱。**架空初步轮链路核对完成，尚未自由下地或进行平衡验收。** 这些N·m是命令/模型换算值，不能当成精确静摩擦或测得的力矩。

两轮手转均能完整一圈，右轮起转较费力，转起后感觉相近；未发现右轮装配干扰或卡线。最新探测目录`/home/robot/wheelleg/upper-probe-right-20261102`支持单轮选取、peak≤0.8，默认both/0.4；原策略RUN仍在`/home/robot/wheelleg/upper-run-20261102`。**最终保持OFF，串口已释放，没有下一次自动试跑；未改模型、重训或加入摩擦补偿。** 详情与原始统计见[轮探测报告](WHEEL_PROBE_20261102.md)。以下为此前低力矩/双轮探测等历史记录，不代表当前未通过。

## 2026-11-02 探测前记录：03小电流反馈已建立，尚未起转

canfix已由用户下载、重上电并重新标零，103920字节Flash与AXF匹配，本次启动`zero_epoch=1`。第三次低力矩RUN（03-current）写出272条请求，首末跨度2.708858秒、100.042 Hz；正常计时结束并主动STOP，随后新STATUS/FULL为OFF、`last_reason=7`、腿轮输出位0，CRC/帧头/解析错误0。`--seconds 3`含握手，并非完整3秒输出。

配套只读CMSIS-DAP采样共109点，其中21点`owned=1/state=2`；右/左提交电流码中位为[-471,416]，C620反馈原始电流码中位为[-481,423]，这些活动样本的原始转子rpm均0、反馈年龄0～1 ms。全程采样`tx_errors/expiry_zero_count/can_fault_stage=0`。首末`cycles/confirmed_batches`从1125/1125到1669/1668；正常STOP可能取消最后在途批次，**差1不能单独判为CAN失败**。采样非原子，间隔中位128.5 ms、最大366.1 ms，只用于多点趋势；反馈码不直接换算N·m，不据此推断逐帧峰值或精确电流跟踪。

结果支持小电流已经建立但仍未带动起转，与起转力矩不足或机械阻力一致；结合用户双下时起转需用点力，静摩擦是可能因素，尚未精确测量其阈值，也未完全排除其他故障。**该阶段机械响应与方向尚未通过。** 该阶段随后准备了有上限wheel-probe：0→0.4 N·m用1秒，保持0.3秒，轮速到2 rad/s停止；其后先执行一次双轮探测，再分别执行右/左单轮探测；最终结果见顶部报告。腿1.0 rad/s、Kp50/Kd0.8/±3.5 N·m、四PD＋两轮RL及30 ms源期限保持。

此前01/02各282条RUN、首末2.807891/2.808604秒、100.075/100.050 Hz，均正常STOP；01调试563批提交/563批确认、错误0。01用户漏看后明确要求02重试，02用户报告两轮无明显转动，每次仅5个活动FULL样本且轮速均0。它们说明短时传输/STOP通过，不能代替机械动作验收。

本次：[03 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-03-current.jsonl)、[只读电流采样](../outputs/robot-link/canfix-current-trace-20261102-01.jsonl)、[累计统计](../outputs/robot-link/canfix-wheel-run-summary.json)。此前：[01 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-01.jsonl)、[02 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-02.jsonl)、[01实板读取](../outputs/robot-link/first-wheel-run-canfix-20261102-01-debug.json)。详细过程见[CAN记录](FIRST_WHEEL_RUN_CAN_20261102.md)。

canfix恢复CAN1/2自动重发、锁存失败现场，并修正独立RemoteIO陈旧句柄问题；原首故障定位和原因推断见CAN记录，不能因复测传输通过追认原始仲裁事件已被捕获。

## 首次轮RUN失败与用户修正观察（canfix前历史）

- 用户换机载电池、遥控充电后重上电并重新竖直ZERO，本轮 `zero_epoch=1`。此前rate10复测的 `zero_epoch=2` 是旧上电周期，不能混作本轮参考代次。用户已确认机体固定、两轮悬空且可自由转动。
- 腿PD入站姿后，执行计划3秒的 `upper_v2 --mode run`。实际只写出2条RUN：右/左 `[-0.12001767,+0.09546043]`、`[-0.12651661,+0.09500908] N·m`，mode_epoch=3、zero_epoch=1、源TTL30 ms。
- 随后收到下位机状态变化：mode_epoch=4、OFF、rl_requested=0、last_reason=5（CAN_ERROR）。上位机 `exit_reason=state_or_epoch_invalidated`，锁存停发，并写出1条零力矩STOP；没有自动重入。
- STOP的 `packet_written=true`、`outputs_disabled_observed=true`：写出后新STATUS/FULL显示OFF、腿轮输出位0；最终 `previous_wheel_torque_nm=[0,0]`、`wheel_velocity_rad_s=[0,0]`。但MCU已先因故障退出，**这不能代替主动STOP结束正常RUN的验收，也没有逐命令接收ACK**。
- `wheel_output_seen=false`，未采样到轮输出授权。用户确认“两轮没有动作，右后大腿动一下”；右后腿的动作可能是失能后的自然回落，不计作轮响应或方向通过。
- 串口CRC、帧头、partial-timeout均0。`rejected=250` 是建立新HELLO会话前，上位机过滤仍在发送的旧会话帧，不是MCU拒绝RUN计数；`superseded=9` 主要在STOP后观察阶段形成，不表示9条待执行动作积压。
- 首条RUN在进程开始约2.174秒后发出，第二条间隔约6.830 ms；约2.708 ms后写STOP。`run_send_rate_hz≈146.4` 只来自两帧，不能用于报告稳定控制频率；计划3秒正常运行未完成。
- 上述串口日志本身只能确认CAN_ERROR；后续实板调试读数已将其定位到轮首批完成检查，见本页顶部。当时尚未重试；之后两次canfix传输/STOP结果见顶部，原始具体总线事件仍未确证。
- 日志：`outputs/robot-link/first-wheel-run-20261102-01.jsonl`。用户现已确认双下，两轮无动作。

以下rate10、rate06与更早记录为本轮换电重启之前的历史结果。

## rate10实物结果（canfix前历史）

- 用户Keil下载并重上电，重新竖直设零最终zero_epoch=2、四关节各有效掩码15。用户反馈“更顺畅，无明显过冲，双下正常”。
- 日志实际记录13段腿PD活动，mode_epoch=5/7/…/29；均为flags55、完整有效、RC在线、各掩码有效，关节反馈年龄≤1ms、无关节/驱动故障，tx_errors始终6。
- 首段100ms角度差分速度中位 `[+.9956,−.9933,+.9956,−.9954] rad/s`；进入±0.02rad时刻为 `[1.41,.93,.93,1.41] s`，rate06相应为 `[2.33,1.54,1.54,2.33] s`。
- 13段未采样到q越过零目标；存在小幅收敛回摆，最大约0.001947rad（0.112°），首段最大0.001291rad。首段末0.5秒角度波动约1～2编码LSB。q仍是电机编码器换算的等效输出角，未测独立连杆角/执行力矩。
- 共17960 FULL、平均100.001Hz，源间隔7～13ms，CRC/帧头/解析错误0。最终epoch30/OFF、腿轮输出关闭；RC在线位在最后一次退出后约1.82秒才清除，活动期间没有RC离线。
- 180秒monitor自然结束（duration_complete），未发送RUN/TEST/STOP。日志：`outputs/robot-link/ground-rate10-20261102-01.jsonl`；汇总：`outputs/robot-link/ground-rate10-summary.json`。

- `MDK-ARM/Build/default/RM_Ground_Template_ground_test_rate10.hex`，SHA256 `48C0E6B81CD32DFC10DD6B215DEC5767AB97ADB7F97AF0F10BFC7F3F16FD09F1`；通用HEX/AXF与ground_test.hex已同步。用户可在当前Keil工程F8下载，或F7后F8；无需另装HEX烧录软件。
- 仅将入站姿目标斜坡0.6→1.0 rad/s；竖直参考到零目标最长约1.40秒，Kp50/Kd0.8/±3.5 N·m、反馈和遥控语义不变。rate06命名HEX仍保留。
- Keil控制目标0错误/0警告，实际适配层斜坡/限幅/退出/重新入档检查通过；实物结果为上述架空腿PD核对，尚不代表轮平衡或负载下性能通过。
- 该斜坡仅从入档实测姿态推进到固定站姿0，不是电机速度限制或闭环带宽。训练和当前ONNX只有两轮动作，不读取该参数；将来四关节加入RL需单独确定目标角/力矩动作、插值和限速，并在训练与实机保持一致。

## rate06实物结果

- 用户Keil下载并重上电后重新ZERO，zero_epoch=1，四关节参考/位置/速度/模型掩码15。首次出发q约 `[-1.4014,+0.9231,-0.9231,+1.4013] rad`。
- 用户报告“抖动减轻，双下正常退出”。日志实际记录5段腿输出，mode_epoch=3/5/7/9/11，持续5.75/1.81/1.64/1.93/4.31秒，后4段从中间姿态重新入档；最终epoch12/OFF。
- 14322 FULL全部接受，源时间平均100.001Hz，CRC/帧头/解析错误0。活动段均有效，关节反馈年龄≤1ms、故障0，tx_errors保持6未增长；五次退出均OFF且腿轮输出关闭。
- 首段100ms角度差分速度中位约 `[+.595,−.597,+.597,−.599] rad/s`，最长关节2.33秒进入±0.02rad；没有采样到角度过零，最大反向回摆约0.000715rad（0.041°），首段末1秒角度峰峰值约1～2个编码LSB。
- 原始dq仍有约1.55rad/s尖峰，不能单凭它认定机械振动。q来自电机轴编码换算，未测独立输出轴、实际力矩或饱和状态；旧2Hz日志不能用于计算同精度的抖动改善百分比。
- 完整日志：`outputs/robot-link/ground-rate06-20261102-01.jsonl`；量化结果：`outputs/robot-link/ground-rate06-summary.json`。monitor以SIGINT正常退出，记录end；RUN/TEST/STOP均未发送。

## rate06构建与部署记录（已完成）

- 文件：`下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template_ground_test_rate06.hex`。
- SHA256：`8723CF53D5F7BD389FE74840300D8422D030B16EF55041916F20E4213CDBA7FB`。
- 相对已实测rcfix版，控制行为仅改 `MC02_HIP_TARGET_RATE_RAD_S: 0.3 → 0.6`；保留线性目标斜坡、Kp50/Kd0.8/±3.5 N·m、原速度反馈和遥控映射。竖直到目标0最长约2.34秒，斜坡完成不等于实测到位。
- 曾准备五次平滑转场，但根据用户关于低速爬行的反馈已撤回源码，未烧录到实物。当前rate06不含该转场。
- Keil控制目标仍显式 `MC02_COMM_TEST_ONLY=0`，0错误/0警告；PD核心、实际适配层的限幅/退出/重入定向检查通过。
- 通用 `.hex` 与 `_ground_test.hex` 已同步为rate06；已实测 `_ground_test_rcfix.hex` 仍保留0.3版本，纯通信HEX也未改。
- 用户已完成烧录、重新设零与上述对比。Pi monitor启用 `--log-full-state` 逐FULL留存q/dq、有效位和源时间/序号；没有额外提高协议帧率，也不发送RUN。
- Pi逐帧记录开关已部署到 `/home/robot/wheelleg/upper-run-20261102`，更新包20文件哈希全部一致，CLI已识别开关。短时假通道确认关闭时不记逐FULL、打开时保留全部4帧且不发COMMAND；RUN原生命周期检查通过。烧录后启动180秒限时monitor并在核对完退出状态后提前结束，完整日志已回传本地。

## 已完成：修正版ZERO与三次架空腿PD

- 用户重烧rcfix并运行后，物理左中右下实际触发ZERO；最终 `zero_epoch=2`、reference/position/velocity/model masks均15、tracking15、zero_wait0、故障0。竖直模型角约 `[-1.401369,+0.923083,-0.923103,+1.401349] rad`。
- 三次PD活动mode_epoch为5/7/9，最终10/OFF。活动FULL.flags=55（含腿使能，不含轮使能），停止后flags=19，腿轮均关闭。用户实物确认趋向站姿、双下可退出。
- `ground-pd-20261102-02.jsonl` 收到11943 FULL、1202 STATUS，CRC/帧头错误0；`tx_errors=6`为已有累计值，三次过程未增加，未见新增关节/驱动故障。
- 用户说明抖动仅在向站姿运动时出现，站稳后基本安静。稳态关节误差约0.005～0.010 rad；当前日志只保存2Hz快照，无法确定振动频率或根因。
- 速度链路是1ms时间戳的原始位置差分，输出轴一个编码刻度约1.9865e-5 rad，产生约0.019865 rad/s速度台阶。已确认量化存在，不能据此认定它或低速摩擦就是根因。rate06仅是一次单变量对比。
- 上位机全程monitor/ACK，RUN/TEST/STOP计数均0；轮策略动作和上位机实体STOP仍待后续合适条件下验证。

以下为此前检查经过。

## 已完成的现场检查

- 烧录后最初UART没有字节；用户重新上电后恢复460800 HELLO。
- 3秒profile5 monitor收到295个FULL、30个STATUS，CRC与帧头错误0；遥控在线、双下OFF、腿轮输出0。
- tracking_mask=15，四关节已收到反馈；reference_mask/hip_model_valid_mask=0，尚未设零。IMU有效、两轮模型掩码3。

## 发现并修复的遥控左右映射问题

用户按照“物理左中、右下”操作设零，并再次确认是正常手持遥控器、看着摇杆时的左侧。线上记录却出现 `mode=2 / RL_ENTER / mode_epoch=1`，随后回双下 `mode=0 / RL_EXIT / mode_epoch=2`；`zero_epoch=0`、`zero_state=0`始终未变。该次没有启动ZERO，也没有腿输出（参考无效），上位机没有发送RUN。

生产接入原本把原始`rc.s[0]`当物理左、`s[1]`当右，与这台实物相反。现将`mc02_remote.cpp`接入改为**物理左=s[1]、物理右=s[0]**；原始DBUS位解码不变，RemoteCore的“左中右下ZERO、左下右中RL”语义不变。

`Scripts/check-remote.py`新增从独立物理位打包→真实DBUS解码→ISR/队列→生产Remote_Poll的9档检查，确认左中右下完成ZERO路径、左下右中进入RL。相关STOP、掉线与双下重入检查通过。Keil控制目标编译0错误/0警告。

## 修正版固件

- 明确命名：`下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template_ground_test_rcfix.hex`。
- SHA256：`AC160F4B9F09AEECD1AD39137D326DCCFB17BE2BEC9919B6350CD4F1CAB90F5C`。
- 通用`RM_Ground_Template.hex`及`RM_Ground_Template_ground_test.hex`均同步为修正版。
- 修正前控制HEX备份：`outputs/robot-link/firmware/RM_Ground_Template_ground_test_pre-rcfix.hex`，SHA256 `96B66045074CB5CBC23C52AEA6AD309856FFD1E85D8C77BB87A44820CEDA1B36`。不要再用此备份做现场动作测试。
- 旧纯通信HEX原样保留，SHA256 `198967BB66FB037CB8757C78E4F33FB3EFF9619F49537873814708D4FC999FF8`。

此rcfix版已由用户烧录，ZERO、架空腿PD方向与双下退出已有上述现场结果；运动抖动仍待rate06对比，轮RUN和实体STOP尚未验证。

日志已保存到 `outputs/robot-link/ground-preflight-20261102-01.jsonl`、`ground-preflight-20261102-02.jsonl`、`ground-zero-20261102-01.jsonl`、`ground-zero-20261102-02.jsonl`、`ground-pd-20261102-01.jsonl`、`ground-pd-20261102-02.jsonl`。
