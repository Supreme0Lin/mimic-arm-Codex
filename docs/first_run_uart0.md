# 完整实例：现有 USB 下载口 → 读取状态 → 腕部 0.5° 往返

本例用于你当前枚举为 `1a86:55d3 / USB Single Serial` 的 USB 转串口设备。增加了 UART0 固件配置：通过板载下载串口进行上位机通信，115200 波特率；舵机总线仍用 UART1、TX17/RX18、1 Mbps。

**适用接线：USB 转串口连接到 ESP32-S3 的 UART0，TX GPIO43 / RX GPIO44。** 这两个管脚来自 ESP32-S3 的标准映射；USB 设备身份本身不能证明板内接线。如果这是开发板原本用于 UART 下载和日志的口，通常可沿用；自制板或改过接线的板需先核对。无需另外连接原生 USB 口。

本次已验证 UART0 固件编译与示例的串口仿真，没有代你烧录、通电或操作实物。

## 1. 准备

固定机械臂底座，支撑重力关节，腕部留出活动空间，先不夹持物体。**先关闭舵机电源，只保留 ESP32 的 USB 供电**。沿用原舵机总线适配板与共地接法。

退出串口监视器、`idf.py monitor` 和其他控制客户端。下面步骤在同一个终端中逐段执行；每段成功后再继续。

## 2. 确认工程与端口

```bash
cd /home/lin/mimic-arm-Codex
ls -l examples/first_run.py tools/uart0_firmware.sh
ls -l /dev/serial/by-id/
```

本机检查时，你当前设备的稳定路径是下面这个；如果设备已更换，以刚才列表为准：

```bash
export ARM_PORT=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF9108422-if00
readlink -f "$ARM_PORT"
test -e "$ARM_PORT" && echo 'PORT_OK：串口存在'
```

预期解析为 `/dev/ttyACM0` 或当前实际编号，并出现 `PORT_OK`。没有出现就先处理端口，不继续烧录。

## 3. 激活工具链并编译 UART0 固件

```bash
source /home/lin/.espressif/tools/activate_idf_v6.1.sh
idf.py --version
bash tools/uart0_firmware.sh build
```

预期能看到 ESP-IDF 版本，编译最后出现 `Project build complete`。

此脚本使用独立的 `controller/sdkconfig.uart0` 与 `controller/build-uart0/`，不会把默认 USB 构建配置改成 UART0。镜像为：

```text
controller/build-uart0/mimic_arm_codex.bin
```

UART0 模式关闭应用文本控制台和 bootloader 文本日志，使此口用于二进制协议；ROM 启动信息仍可能出现，客户端会跳过这些文本。不要以没有 `Ready:` 日志判断固件没有运行。

## 4. 烧录一次

仍保持舵机电源关闭。执行：

```bash
bash tools/uart0_firmware.sh flash "$ARM_PORT"
```

预期看到写入进度、写入校验成功、复位等信息，且命令正常退出。**烧录失败就停在这一步，保存完整错误；不要继续运动命令。**

本例后续更新也使用这个脚本烧录 UART0 版本。直接运行旧示例中的 `idf.py -C controller ... flash` 可能重新烧入默认原生 USB 版本，再次造成接口不匹配。

如果烧录提示连接失败，保持舵机断电，按照开发板的 BOOT/RESET 方法进入下载模式再重试；不需要擦除整片 Flash。具体按键方式以开发板说明为准。

## 5. 舵机断电时，先验证上位机握手

等 ESP32 启动完成，执行：

```bash
python3 examples/first_run.py --port "$ARM_PORT"
python3 host/mimic_arm.py --port "$ARM_PORT" config
```

第一条预期出现：

```text
CONNECTED：已收到 ESP32 协议回复。
...状态 JSON...
READ_ONLY：未请求使能或点动。
```

第二条返回包含 `heartbeat_ms` 和六个 `joints` 的配置 JSON。舵机没有供电时，状态中 `online_mask` 为 0、角度为 `null`、`mode` 为 `DISABLED` 都可以；此阶段只验证电脑和 ESP32 的协议通信。

若仍出现 `no response to command 1`，先核对烧录是否成功、是否用了 UART0 脚本、端口是否存在及是否被占用，再核对板载转串口是否确实接 GPIO43/44。仅加大等待时间不能修复通道不匹配。

## 6. 接通舵机电源，只读检查

保持机械支撑，接通符合舵机型号的独立电源，等待反馈稳定，然后执行：

```bash
python3 host/mimic_arm.py --port "$ARM_PORT" state
python3 host/mimic_arm.py --port "$ARM_PORT" watch --hz 5 --duration 5
```

准备首次运动时应逐项确认：

| 字段 / 项目 | 首次运动前的要求 |
| --- | --- |
| `online_mask` | 63，六轴均可读 |
| `fault` | `NONE` |
| `mode` | 通常为 `READY`；健康的 `HOLD` 也允许显式使能 |
| `joints[].angle_deg` | 六轴都有有效角度，且与装配位置相符 |
| `joints[].sample_age_ms` | 六轴均不超过 200 ms |
| 电压 / 温度 | 与电源、型号和环境相符 |
| 初次上电扭矩 | 应确认六轴关闭；若报告 `BOOT_TORQUE_ON`，先按下文故障流程处理 |
| 腕部目标 | 当前角度 +0.5° 必须仍在配置限位内；默认腕部 −8.5°～+6.2° |

软件标定默认继承原工程，不能替代实物核对。模式检查要求位置模式 0、分辨率 1、单圈反馈、硬件角度范围 0～4095；不匹配会拒绝使能。不要为消除报错而直接改舵机 EEPROM。

## 7. 运行一次腕部小步往返

完成上面的检查后，执行这一条：

```bash
python3 examples/first_run.py --port "$ARM_PORT" --jog --enable --joint 5 --delta 0.5
```

它在**同一个连接**内完成以下动作：

1. 读状态、检查反馈与目标限位。
2. 显式使能六轴原位保持；仅改变逻辑槽位 5 的目标。
3. 从使能后的腕部角度增加 0.5°，等待连续三次反馈到位。
4. 返回使能后的起点，再次等待到位。
5. 请求 HOLD，打印最终状态，保留扭矩支撑。

预期依次看到：

```text
CONNECTED：已收到 ESP32 协议回复。
ENABLE：六轴持位；随后仅改变所选轴目标。
MOVE：槽位 5，<当前角度>° -> <当前角度+0.5>°
OUTBOUND_REACHED：小步到位。
RETURN_REACHED：返回起点。
HOLD：往返结束，保留扭矩；尚未释放。
```

观察腕部确实小幅动作、返回；最终应没有故障，`mode` 为 `HOLD`。每段的 `REACHED` 依据 ±4 编码器格、连续三次反馈判定，允许少量误差，不代表精确回零。

示例限制 `--delta` 的绝对值不超过 1°，默认 0.5°。本次先用槽位 5；不建议在未经逐轴验收时直接给六轴较大的绝对目标。

**示例运行期间不要另开 `state/watch` 或其他客户端。** 新客户端会建立新会话并请求 HOLD，使当前示例中断。示例已在内部读取并打印状态，无需额外开监视程序。

## 8. 结束与释放

正常结束后的 HOLD 已保留扭矩。如果只想再次请求保持：

```bash
python3 host/mimic_arm.py --port "$ARM_PORT" stop
```

需要关闭扭矩时，先支撑机械臂，再执行：

```bash
python3 host/mimic_arm.py --port "$ARM_PORT" stop --release
python3 host/mimic_arm.py --port "$ARM_PORT" state
```

关闭成功应报告 `release confirmed`；随后六轴在线且反馈新鲜的情况下，`torque_mask` 应为 0。结束后可关闭舵机电源。

## 遇到错误时停在哪一步

| 错误 / 状态 | 对应处理 |
| --- | --- |
| `idf.py: command not found` | 回到第 3 步激活 ESP-IDF，确认 `idf.py --version` |
| 烧录连接失败 | 舵机保持断电，检查下载口、占用及 BOOT/RESET 操作；保存完整错误 |
| `no response to command 1` | 第 5 步尚未通过；核对 UART0 镜像、端口、接线与占用 |
| `online_mask` 不为 63 | 主机握手已通，检查舵机电源、总线、唯一 ID 和 1 Mbps 配置 |
| `BOOT_TORQUE_ON` | 启动读取发现有轴已带扭矩；支撑后请求 `stop`，查明旧目标/启动行为；确认安全且反馈合法后才 `clear-fault` |
| `NOT_READY` / `LIMIT` | 核对反馈新鲜度、标定和实际位置，不用放宽限位来绕过问题 |
| 使能返回 `CONFIG` | 核对舵机模式、分辨率、相位和硬件角度范围 |
| `HEARTBEAT` / 等待超时 | 示例如已使能会尝试 HOLD；检查通信与跟随情况，不自动重复运动 |

`clear-fault` 不会恢复运动，仍需要再次显式使能。STOP 和心跳保护均依赖通信与执行器，不能替代独立断电或硬件急停。

相关文件：[命令速查表](commands.md)、[首次上机验收](commissioning.md)、[示例脚本](../examples/first_run.py)。RTS/DTR 与 Linux HUPCL 的行为依据：[乐鑫 Boot Mode Selection](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/advanced-topics/boot-mode-selection.html)。客户端已禁用硬件流控及关闭时挂断，具体板载自动复位行为仍需实物确认。
