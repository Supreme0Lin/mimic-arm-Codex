# 上位机命令速查表

对应本工程 `host/mimic_arm.py`。命令在 Linux 终端执行，角度单位为度；配置 JSON 中带 `mdeg` 的字段单位为毫度，1000 毫度 = 1 度。

## 先设置调用方式

先按固件配置连接协议口：默认使用 ESP32-S3 原生 USB；沿用板载 USB 转串口时，先完成 [UART0 完整实例](first_run_uart0.md) 中的构建与烧录。之后在终端执行：

```bash
cd /home/lin/mimic-arm-Codex
arm() { python3 host/mimic_arm.py --port /dev/ttyACM0 "$@"; }
```

将 `/dev/ttyACM0` 换成实际协议端口。`arm` 是当前终端中的快捷函数，新终端需要重新定义；后面的示例均使用此函数。

完整调用格式为：

```text
python3 host/mimic_arm.py --port 串口路径 [--baudrate 115200|1000000] 子命令 [子命令参数]
```

`--port` 放在子命令前面。默认协议端口是原生 USB Serial/JTAG；选择 UART0 或 UART2 模式时，使用对应适配器端口，默认波特率为 115200。

## 命令表

| 用途 | 命令 / 使用格式 | 说明 |
| --- | --- | --- |
| 查看帮助 | `arm --help` | 查看全部子命令，不连接设备 |
| 查看某命令帮助 | `arm jog --help` | 其他子命令同理，不连接设备 |
| 单次状态 | `arm state` | 返回六轴位置、角度、速度、负载百分比、电压、温度、扭矩和故障等 JSON |
| 连续状态 | `arm watch --hz 10 --duration 10` | 持续约 10 秒，按所设间隔请求状态 |
| 读取配置 | `arm config` | 返回标定、限位、速度、心跳等配置 JSON |
| 导出配置 | `arm config > calibration.json` | 保存当前配置到文件 |
| 临时应用配置 | `arm apply-config calibration.json` | 六轴均关闭扭矩且有新鲜反馈时允许；重启后恢复上次保存值或默认值 |
| 应用并保存配置 | `arm apply-config calibration.json --save` | 应用后自动等待新鲜扫描并保存到 ESP32 的 NVS，重启后加载 |
| 单关节相对点动 | `arm jog --joint N --delta D --enable --timeout 30` | 槽位 N 从当前角度改变 D 度；其他槽位目标取当前反馈 |
| 六关节绝对目标 | `arm move --angles A1 A2 A3 A4 A5 A6 --enable --timeout 30` | 六个角度按逻辑槽位 1～6 排列，等时协同插补推进 |
| 平顺回标定零位 | `arm home --enable --timeout 30` | 六轴等时协同回到软件标定 `0°` 姿态 |
| 停止并保持 | `arm stop` | 请求当前位置保持，保留已使能轴的扭矩 |
| 关闭全部扭矩 | `arm stop --release` | 显式释放六轴，先机械支撑重力关节 |
| 清除故障 | `arm clear-fault` | 原因排除、通信与反馈合法后清除锁存；不会自动使能或恢复运动 |

`N`、`D`、`A1`～`A6` 是需要替换的占位符。`move` 的零度指软件标定零位；这六个值是绝对目标，不能当作相对增量，也不能把全零当作已验证的安全姿态。

## 参数说明

| 参数 | 范围 / 默认值 | 含义 |
| --- | --- | --- |
| `--joint` | 1～6，必填 | 逻辑槽位；默认分别对应舵机 ID 1～6，修改配置后以配置中的 ID 为准 |
| `--delta` | 度，必填 | 相对当前反馈的角度变化；正负方向由标定方向决定 |
| `--angles` | 恰好 6 个角度，必填 | 六轴绝对目标，单位度；包括夹爪，不是百分比 |
| `--enable` | 运动命令必填 | 使能六个执行器持位，然后发送运动目标；点动也会使能全部六轴 |
| `--timeout` | 默认 30 秒 | 上位机等待到位的最长时间；不会延长固件自身的保护超时 |
| `--hz` | 大于 0、不超过 20；默认 10 | `watch` 的请求频率设置；实际频率受通信耗时影响 |
| `--duration` | 大于 0；默认 10 秒 | `watch` 的持续时间 |
| `--save` | 可选 | 将应用后的配置保存到 NVS |
| `--release` | 可选 | `stop` 时关闭六轴扭矩；省略则保持 |

当前没有独立的 `enable`、`heartbeat` 或速度设置子命令。`move/jog --enable` 完成使能，运动期间客户端自动发送心跳。速度通过配置文件中的 `speed`、`rate_mdeg_s` 等字段设置，单位见 [README](../README.md#标定与限位)。

## 常用示例

先读状态和配置：

```bash
arm state
arm config
arm watch --hz 5 --duration 10
```

完成 [首次上机验收准备](commissioning.md) 后，腕部小步往返；下面是两次独立操作，每步到位后再执行下一步：

```bash
arm jog --joint 5 --delta 0.5 --enable --timeout 10
arm jog --joint 5 --delta -0.5 --enable --timeout 10
```

每条点动均以执行时的反馈为起点，量化、到位容差和负载可能使往返后的位置存在小差异；不要连续运行点动来代替回零。

停止与恢复的常用命令：

```bash
arm stop
```

需要关闭扭矩时，先支撑机械臂，再执行：

```bash
arm stop --release
```

查明并排除故障原因、恢复合法状态后，执行：

```bash
arm clear-fault
arm state
```

是否可以重新运动，应根据状态决定；不要把清故障命令放进自动重试运动的循环。

## 状态怎么读

| 字段 | 含义 |
| --- | --- |
| `mode` | `DISABLED` 未就绪 / 扭矩释放后；`READY` 反馈健康待使能；`ACTIVE` 控制已使能；`HOLD` 保持状态；`FAULT` 故障锁存 |
| `fault` | `NONE` 无锁存故障；其他值应先查明原因 |
| `online_mask` | 最近一轮有效反馈掩码；63 表示六轴都有有效反馈，还需检查反馈年龄 |
| `reached_mask` | 连续三次反馈处于目标 ±4 编码器格内的轴掩码；63 表示六轴满足此条件 |
| `torque_mask` | 最近反馈中扭矩值为 1 的轴掩码；63 为全部开启，0 为全部关闭；还需检查在线状态和反馈年龄 |
| `hold_sent_mask` | 保持帧发送成功的轴掩码，不代表物理停机已确认 |
| `overruns` | 反馈循环延迟 / 超时计数 |
| `joints[].angle_deg` | 当前标定角度；`null` 表示不能转换为有效角度 |
| `joints[].desired_deg` | 当前记录的期望角度；结合模式判断，未使能时不代表正在执行的目标 |
| `joints[].sample_age_ms` | 反馈年龄；运动要求不超过 200 ms |
| `joints[].valid` | 最近一轮是否成功读取该轴；还需检查反馈年龄 |
| `joints[].error` | 舵机返回的错误位 |

`move/jog` 成功返回的 JSON 是到位时的快照，可能显示 `ACTIVE`；随后客户端退出会请求 HOLD。退出或等待超时时默认尝试保持，保留扭矩，不会自动释放带载轴。固件另有独立的心跳超时保护。

## 使用时记住

- 同一机械臂只使用一个上位机连接。每次命令行调用会创建新会话；在运动期间另开 `state/watch` 等命令也会接管会话并请求 HOLD。持续控制时应在同一个 Python `ArmClient` 连接中读状态、发目标。
- 不要让 `idf.py monitor` 与客户端同时占用协议串口。
- `stop`、心跳超时均为软件保持策略，不能保证失联舵机执行，也不能替代独立断电或硬件急停。
- 默认腕部限位为 −8.5°～+6.2°，其他轴以 `arm config` 返回的 `min_mdeg/max_mdeg` 为准；实际装配和标定仍需验收。
