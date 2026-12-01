# 上位机协议 v1

所有多字节数值均为小端。物理通道默认 ESP32-S3 原生 USB Serial/JTAG，可切换独立 UART2 或关闭文本控制台后的板载 UART0；UART 模式为 115200 波特率。
包内不包含文本日志。请使用一个客户端、一条未完成请求；同一机械臂不支持多个控制者同时操作。

## 帧格式

| 偏移 | 长度 | 内容 |
| --- | --- | --- |
| 0 | 2 | 固定 A5 5A |
| 2 | 1 | 协议版本 1 |
| 3 | 1 | 命令；响应为命令 OR 0x80 |
| 4 | 2 | uint16 请求序号 |
| 6 | 2 | payload 长度，最大 512 |
| 8 | N | payload |
| 8+N | 2 | CRC16/CCITT-FALSE，初值 FFFF，多项式 1021，覆盖偏移2起的6+N字节 |

校验向量：ASCII `123456789` 的 CRC 为 `29B1`；线上的 CRC 低字节先传。
CRC 错误或错误版本不响应；噪声、超长包会被丢弃并重新找帧。
半包超过 200 ms 不再接收字节时，设备会丢弃未完成包。

## 会话与重试

HELLO 的 payload 是随机 uint32 nonce。之后每条请求的 payload 都先放这个 nonce，再放命令数据。
所有响应的 payload 是 `result:u8 + 当前nonce:u32 + 响应数据`。主机须核对响应命令、序号、nonce 和 CRC。
新 nonce 的 HELLO 会结束旧控制会话；若设备正在 ACTIVE，则请求 HOLD，不直接释放扭矩。

同一会话内序号按 uint16 递增，允许 65535→0。超时重试必须使用完全相同的序号和内容。
设备缓存最后一次请求及响应；完全相同的重复请求只返回缓存，不重新使能或写目标。
同序号不同内容、倒退序号被拒绝。最多一条请求在途；不支持流水线请求后再重试旧命令。
重连后旧 nonce 的控制帧不再执行。重复请求不续租心跳。
本协议用于本地可信串口，不包含网络认证或加密。

## 命令

下表“数据”均不含公共 nonce；HELLO 除外。

| ID | 命令 | 请求数据 | 成功响应数据 |
| --- | --- | --- | --- |
| 01 | HELLO | nonce:u32 | version:u8=1, joints:u8=6 |
| 02 | GET_STATE | 空 | 142字节状态 |
| 03 | ENABLE | 空 | 空；原位保持并逐轴核对扭矩后使能 |
| 04 | SET_TARGETS | 6个 int32 毫度目标 | 空；仅表示目标已通过检查并接受 |
| 05 | STOP | 0=保持，1=释放扭矩 | 空；失败时 result=IO |
| 06 | CLEAR_FAULT | 空 | 空；重新检查状态后清除，不使能 |
| 07 | HEARTBEAT | 空 | 空 |
| 08 | GET_CONFIG | 空 | 170字节配置 |
| 09 | SET_CONFIG | 170字节配置 | 空；仅六轴扭矩全关且状态新鲜时允许 |
| 0A | SAVE_CONFIG | 空 | 空；同样要求扭矩全关，保存到NVS |

result：0 OK、1 INVALID、2 BAD_STATE、3 RANGE、4 IO、5 FAULTED、6 SEQUENCE、7 CONFIG、8 NOT_READY、9 BUSY。
ENABLE、有效目标和显式 HEARTBEAT 更新控制租约；读取状态不续租。
六个目标先全部转换和检查，任一不合格整组拒绝。目标取整到编码器格数后再次校验限位。

## 状态 142 字节

头部16字节：`uptime_ms:u32, mode:u8, fault:u8, online_mask:u8, reached_mask:u8,
 torque_mask:u8, hold_sent_mask:u8, overrun_count:u16, last_host_ms:u32`。

随后六条21字节记录：`position:u16, angle_mdeg:i32, desired_mdeg:i32, sample_age_ms:u16,
 speed_raw:i16, load_raw:i16, voltage_raw:u8, temperature:u8, servo_error:u8, torque:u8, phase:u8`。
掩码 bit0～bit5 对应六个逻辑关节槽位；物理 ID 由配置指定。位置无效时 angle_mdeg 为 INT32_MIN。
online_mask 表示本轮收到了有效位置/扭矩反馈；上层还要检查 sample_age_ms 和 fault。
电压单位0.1V；速度/负载采用STS符号位解码后的数值，速度物理单位由phase bit2区分。
时钟是设备单调毫秒 uint32，会在约49.7天回绕，差值按无符号减法计算。

mode：0 DISABLED、1 READY、2 ACTIVE、3 HOLD、4 FAULT。
fault：0 NONE、1 COMMUNICATION、2 LIMIT、3 DEVICE、4 HEARTBEAT、5 MOTION_TIMEOUT、6 TORQUE、7 BOOT_TORQUE_ON、8 CONFIG。
到位要求连续三次位置误差≤4格；读取到位标志时仍须检查在线掩码、新鲜度和故障状态。

## 配置 170 字节

开头 `heartbeat_ms:u16`，随后六条28字节记录：

`id:u8, direction:i8, zero:u16, range_start:u16, range_span:u16,
 min_mdeg:i32, max_mdeg:i32, speed:u16, acceleration:u8, max_temp:u8,
 min_voltage:u8, max_voltage:u8, rate_mdeg_s:u32, reserved:u16=0`。

heartbeat允许300～5000ms；ID唯一且在1～253；direction为±1；零位须在有效行程中。
软件限位须在实测行程内；speed统一细档单位50～32767；acceleration为1～254；目标坡度0.1～50°/s。
配置应用后旧状态失效，等待下一次反馈后才能继续；保存调用不隐含应用或使能。

## 总线事务说明

舵机协议仍使用FEETECH FT-SCS；同步写地址0x29、每轴7字节，一组六轴帧56字节，无普通ACK。
位置/速度/负载/电压/温度从0x38连读8字节，扭矩从0x28读取。采用有界逐ID读取，避免依赖固件可选的同步读支持。
状态中保留每个关节的采样年龄，不把顺序读取描述成同一物理时刻的采样。
出现超时、短帧、错误校验或异常应答后，先等待至少两倍应答期限的总线静默；连续噪声有界失败。
运行故障锁存，不会因下一个包成功就自动重新使能。
原始舵机应答不含请求序号，恢复机制依赖实际舵机应答时延有界；任意无限延迟的旧应答无法仅靠原协议绝对区分，需在真实链路测量并确认20ms期限。

参考：[FEETECH协议](https://ftservo.github.io/ftservo-wiki/reference/protocol/ft-scs/)、[STS内存表](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-sts/)。
