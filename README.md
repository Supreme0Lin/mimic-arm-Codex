# Mimic Arm Codex

ESP32-S3 六总线舵机驱动和 Python 上位机接口，基于 `mimic-arm` 的独立源码副本。
原工程没有参与本副本的构建，也没有被修改。旧实验主程序保存在 `legacy/main_experiments.c`，不加入固件编译。

当前交付包含可构建的固件、六关节控制组件、二进制上位机协议、Python 客户端和 C/Python 仿真测试。
已经完成软件编译与模拟验证；真实接线、舵机固件差异、带载稳定性和保护效果须按 `docs/commissioning.md` 逐项验收，不能由模拟测试替代。

常用命令、参数和示例见 [上位机命令速查表](docs/commands.md)。
使用当前板载 USB 转串口完成从烧录到小步往返，见 [UART0 完整实例](docs/first_run_uart0.md)。

## Linux 图形上位机

已提供原生 GTK 3 六轴协同控制台：串口连接、10 Hz 六轴实时状态（含转速与负载百分比）、行程目标滑块（支持可选实时跟随）、精细点动（0.1°～10°）、夹爪快捷开合、手动牵引姿态示教与多关键帧序列运行、图形化参数与调速配置、停止保持、故障清除、扭矩释放和日志导出。
连接不自动使能，仿真模式不打开实物串口。安装与实物操作说明见 [Linux 图形上位机](docs/linux_gui.md)。

```bash
# Ubuntu/Debian 首次安装 GUI 依赖
sudo apt install python3-gi gir1.2-gtk-3.0
# 启动窗口，选择串口后连接
bash tools/run_gui.sh
# 或先编译 C 模拟器，再体验仿真模式
make build
bash tools/run_gui.sh --simulate
```

## 工程结构

| 路径 | 作用 |
| --- | --- |
| `controller/components/sts` | FT-SCS 帧编解码、校验、六舵机同步写打包 |
| `controller/components/sts_bus` | 有界串口事务、流式找帧、错误应答及通信恢复 |
| `controller/components/arm_driver` | 六关节配置、全行程坐标、目标限速、反馈与故障状态 |
| `controller/components/host_protocol` | CRC16、会话、序号、重试应答缓存、主机命令 |
| `controller/main/main.c` | ESP-IDF UART、USB、NVS 平台适配与调度 |
| `host/mimic_arm.py` | Linux/POSIX Python 标准库客户端及命令行 |
| `host/mimic_arm_gui.py`、`host/gui_backend.py` | Linux GTK 3 界面与独占串口的后台执行者 |
| `tests`、`host/tests`、`tools/simulator.c` | 单元测试和真实 C 驱动串口仿真 |
| `docs` | 协议、首次上机和验证记录 |

## 软件构建与测试

本机已用 ESP-IDF 6.1、ESP32-S3 工具链验证。组件声明要求 ESP-IDF >= 5.3，其他版本仍需重新构建验证。

```bash
cd /home/lin/mimic-arm-Codex
make test
```

测试不会访问机械臂串口，不会烧录。Python 仅依赖标准库；主机需 CMake、C 编译器、Make、Python 3。

```bash
# 激活本机已有 ESP-IDF。脚本末尾可能因 IDE 同步返回非零，下一行仍可执行。
source /home/lin/.espressif/tools/activate_idf_v6.1.sh
idf.py -C controller build
```

编译产物为 `controller/build/mimic_arm_codex.bin`。
需要烧录时，在完成首次上机准备后自行执行 `idf.py -C controller -p /dev/ttyACM0 flash`。
不要同时运行 `idf.py monitor` 和上位机客户端占用同一个串口。

## 硬件接口

- 舵机 UART1：TX GPIO17、RX GPIO18、1 Mbps；沿用原工程已验证的单总线适配板，不能把单线舵机总线当普通双线 UART 直接接到 GPIO。
- 默认上位机接口：ESP32-S3 **原生 USB Serial/JTAG**，Linux 通常是 `/dev/ttyACM0`。板上的 USB 转 UART 接口不是此默认协议口。
- 普通 ESP 日志走 UART0，已关闭 USB 次级控制台，USB 只传二进制协议。启动 ROM 文本会被协议解析器跳过。
- 可在 `idf.py -C controller menuconfig` 的 **Mimic Arm Codex** 中切换到独立 UART2（默认 TX15/RX16、115200），并设置总线回声选项。
- 板载 UART0 下载口可使用 `bash tools/uart0_firmware.sh build` 构建独立配置，再用 `bash tools/uart0_firmware.sh flash PORT` 烧录。此配置使用 TX43/RX44、115200，关闭 UART 文本控制台；需核对板内接线。完整步骤见上面的 UART0 实例。
- 主机和舵机总线分开，由固件单一任务独占舵机通信，避免请求与反馈相互清空。

## 最小读取示例

确认目标端口后，读取状态和配置：

```bash
python3 host/mimic_arm.py --port /dev/ttyACM0 state
python3 host/mimic_arm.py --port /dev/ttyACM0 config
python3 host/mimic_arm.py --port /dev/ttyACM0 watch --hz 10 --duration 10
```

默认初始化只读取状态，不自动使能或自动关闭扭矩。若启动时发现舵机已有扭矩，会报告 `BOOT_TORQUE_ON` 并阻止运动使能。
新会话接管正在 ACTIVE 的控制器时会请求 HOLD，因此同一机械臂只应由一个客户端控制。

## 运动接口

完成 `docs/commissioning.md` 的准备后，先用小角度点动：

```bash
# 会使能六个执行器持位，只改变逻辑关节 5 的目标；--enable 必须显式给出。
python3 host/mimic_arm.py --port /dev/ttyACM0 jog --joint 5 --delta 0.5 --enable
```

程序通过连续三次反馈确认到位后退出。退出时默认请求 HOLD，保留扭矩支撑，不会自动释放关节。
需要释放全部扭矩时，先机械支撑，再显式调用：

```bash
python3 host/mimic_arm.py --port /dev/ttyACM0 stop --release
```

长期控制建议直接使用 Python API，单位统一为度，数组顺序为配置表中的六个关节槽位：

```python
from mimic_arm import ArmClient

with ArmClient('/dev/ttyACM0') as arm:
    state = arm.state()
    angles = [j['angle_deg'] for j in state['joints']]
    arm.enable()                 # 原位保持、检查模式和回读，然后启用心跳线程
    angles[4] += 0.5
    arm.set_targets(angles)       # 接受目标不等于实际到位
    arrived = arm.wait_reached(timeout=10)
    arm.stop()                   # HOLD；release=True 才关闭扭矩
```

API 导入时可将 `host` 加入 `PYTHONPATH`。一个连接中的命令被串行化，客户端自动每约 200 ms 发送心跳。

## 标定与限位

- 默认六轴零位、方向和实测行程继承原工程；各端内缩 3°，腕部保留 `[-8.5°, 6.2°]` 实验窗口。
- 反馈和下发均沿实测行程展开，支持跨编码器零点；不会在超过半圈时自动改成另一条机械路径。
- 所有目标使用**同一套软件坐标**。夹爪也用标定角度，尚未约定 0～100% 开合映射。
- 对外配置 `speed` 统一使用 **0.0146 RPM 细档单位**，默认 200；平台根据舵机 phase bit2 自动折算粗档，向下取整，允许 50～32767。状态提供原生 `speed_raw`、`phase` 和客户端换算的 `speed_rpm`。
- 默认目标坡度为 10°/s（同时自动受各轴舵机硬件速度档上限约束）；固件采用**六轴关节空间等时协同插补**与动态速度档匹配，多轴按最慢轴比例平顺同步推进、同时到点，消除低速阶段走停抖动（注意：属于关节空间线性协同，不包含笛卡尔直线逆解或碰撞检测）。
- `acceleration=10` 是舵机寄存器原始量；温度、电压阈值应按实际电机型号核对。

可以导出配置、修改 JSON，再在**六轴已确认关闭扭矩**时应用与保存：

```bash
python3 host/mimic_arm.py --port /dev/ttyACM0 config > calibration.json
# 编辑 calibration.json，单位为毫度的字段带 mdeg 后缀。
python3 host/mimic_arm.py --port /dev/ttyACM0 apply-config calibration.json --save
```

配置先整组校验，再原子应用；NVS 保存带版本与 CRC，重启加载时再校验。无效 NVS 使用编译默认值，不自动擦除存储。
不会自动修改舵机 EEPROM、ID、PID、相位或硬件保护参数。

## 故障处理边界

控制器检查六轴反馈有效性、200 ms 新鲜度、软件限位、设备状态、温度、电压和扭矩状态。
默认 1 秒心跳租约到期、持续跟随误差超过 2° 达 1 秒，或到位等待超时，会锁存故障并停止推进目标。
故障保持只向仍有新鲜反馈且扭矩开启的轴发送当前位置；已关闭扭矩的轴不再写目标，避免隐式使能。
`hold_sent_mask` 表示保持帧发送成功的轴，**不表示物理急停已确认**。失联轴无法由软件保证停住，应有独立电源切断或硬件急停手段。

恢复时先查明原因；`clear-fault` 只清除满足条件的锁存故障，不会自行恢复运动，仍需显式使能。
未接入逆运动学、视觉、ROS 或 LeRobot；这些均不影响当前关节目标/状态驱动接口的使用。
