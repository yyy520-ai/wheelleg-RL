# 上下位机部署

当前模型已保留在 `checkpoints/latest/` 和 `deploy/`，不需要寻找旧训练目录。以下分为Ubuntu电脑、Windows电控电脑、树莓派，注意不要在树莓派执行Ubuntu项目路径。

## 1. 电控固件

最新v2舞蹈动作继续使用此前配套profile9固件，没有改变线协议或电控角度/速度/力矩限制。如果车上是已经跑通的这套profile9，可先沿用；只有需要更新固件时才在Windows重新构建烧录。

把完整 `下位机/`复制到Windows，例如 `D:\wheelleg\下位机`，在PowerShell执行：

```powershell
cd D:\wheelleg\下位机
pwsh -NoProfile -File .\Scripts\build.ps1 -Uv4Path 'C:\Keil_v5\UV4\UV4.exe'
```

按实际安装位置替换Keil路径。脚本全量Rebuild、检查0 Error/0 Warning与本次HEX时间，正常控制 `MC02_COMM_TEST_ONLY=0`，生成：

```text
MDK-ARM/Build/default/RM_Ground_Template_profile9_ground.hex
```

构建与烧录详见 [build.md](../下位机/Docs/build.md) 和 [flash.md](../下位机/Docs/flash.md)。源码包不包含旧HEX，本次整理不等于重新完成目标板编译或烧录。Drivers、Middlewares、启动文件与链接脚本都是工程依赖。

## 2. Ubuntu电脑打包与传送

现成的最新上位机包可在本地 `outputs/releases/upper-dance-latest.zip`找到；从Gitee克隆的干净目录没有outputs，可重新生成：

```bash
cd /home/y/rl
mkdir -p outputs/releases
export RL_PYTHON="$PWD/.venv-gpu/bin/python"
./scripts/rl.sh python -m robot_link.make_ground_bundle \
  --policy-dir deploy/policy --config deploy/ground_config.json \
  --output outputs/releases/upper-dance-latest.zip
```

打包器不覆盖已有ZIP，重复打包请换名称。包内是最新源码与锁定ONNX/spec，不包含训练环境或电控HEX。

在Ubuntu电脑传送并登录：

```bash
env -u LD_LIBRARY_PATH /usr/bin/scp -S /usr/bin/ssh \
  outputs/releases/upper-dance-latest.zip robot@10.42.0.64:~/upper-dance-latest.zip
env -u LD_LIBRARY_PATH /usr/bin/ssh robot@10.42.0.64
```

按当前网络地址替换IP。

## 3. 树莓派解压和离线校验

下面在 `robot@wheelleg-pi`执行，沿用已安装的推理环境：

```bash
mkdir -p ~/wheelleg-dance-latest
unzip -o ~/upper-dance-latest.zip -d ~/wheelleg-dance-latest
cd ~/wheelleg-dance-latest
~/wheelleg/.venv/bin/python -m robot_link.ground_control \
  --config ground_config.json --validate-only --leg-motion remote \
  --motion-amplitude-mm 3 --motion-period 6 --motion-duration 12
```

首次建立树莓派环境只需要numpy、onnxruntime、pyserial，不安装训练用torch/MuJoCo。validate-only不打开串口。

默认设备是 `/dev/ttyUSB0`。名称变化时先查看真实设备，再同时更新config与检查命令；可查看 `ls /dev/ttyUSB* /dev/ttyACM* /dev/serial/by-id/* 2>/dev/null`。

## 4. 通信与标定

保持顶部左右开关都向下（OFF）：

```bash
~/wheelleg/.venv/bin/python -m robot_link.check_link \
  --profile 9 --serial /dev/ttyUSB0 --seconds 10
```

通过条件为communication_ok=true、完整状态约100Hz且解析/无效帧错误为0。此命令只发握手/通信ACK。仅有status或ACK、串口灯闪不能证明完整通信；如果缺少full，核对是否使用238字节状态帧配套固件。

按原流程在正确机械零位完成标定，确认关节参考有效、遥控在线、无故障；已经有效标定无需重复触发ZERO。未校准OFF状态的reference_mask=0不等于串口坏，但不能直接作为RUN就绪证明。

## 5. 首轮地面实机

首次使用±3mm、6秒周期、12秒动作窗口，保留默认30秒总运行上限：

```bash
cd ~/wheelleg-dance-latest
~/wheelleg/.venv/bin/python -m robot_link.ground_control \
  --config ground_config.json --run --leg-motion remote \
  --motion-amplitude-mm 3 --motion-period 6 --motion-duration 12
```

先双开关向下保持约1秒，再切为左下右中RL。依次经历WAIT_OFF、WAIT_RL、WAIT_STABLE、RUN；地面站稳5秒后，拨轮先回中，再拨至约70%行程保持0.2秒后回中。

| 键位 | 功能 |
| --- | --- |
| 顶部双下 | OFF，停止输出 |
| 顶部左中右下 | ZERO，按正确机械零位流程校准 |
| 顶部左下右中 | RL |
| 右摇杆上下ch[1] | 前后速度 |
| 右摇杆左右ch[0] | 转向 |
| 第五通道拨轮正向ch[4]>0 | 同步升降 |
| 拨轮反向ch[4]<0 | 左右交替 |
| 动作中再拨一下/推动行驶杆 | 平滑取消动作 |

拨轮方向以通道数值为准，可加 `--motion-rc-sign -1`交换两种动作。持续拨住不重复；拨轮回中后动作继续执行。终端显示启动、取消或拒绝原因。

第一轮只做同步升降，右摇杆保持回中，在有空间和防倾倒措施的地面观察卡顿、异响、抖动和承载跟踪。看过日志、重复稳定后再试交替和5mm，不在无防坠桌面运行移动动作。

需要同一次RUN多次动作时可显式加 `--continuous`，它只取消总时长上限，保护仍有效。正常结束应看到fault=false、outputs_disabled_observed=true。现场日志写入logs-length并滚动保存，不提交Git。
