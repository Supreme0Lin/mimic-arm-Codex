# 软件验证记录

日期：2026-11-16。目标：ESP32-S3 六总线舵机驱动与 Linux 上位机状态/目标接口。
本记录区分软件验证与实物验收，不把仿真运动当作机械臂已通过台架测试。

## Linux 图形上位机补充验证

- 增加 GTK 3 桌面界面、串口后台执行者和复用实际 C 驱动的 PTY 仿真模式。
- `make test`：3 个 C 测试程序、21 个 Python 后台/协议/集成测试通过；无图形显示时另有 3 个窗口测试明确跳过。
- 在独立 Xvfb 显示上另行运行 3 个窗口测试，全部通过，并检查真实渲染截图。覆盖连接、使能、点动、停止、断开重连、编辑值保留和非法输入。
- 新增后台测试覆盖 UI 存活超时保持、链路断开、停止取消待发送动作、连接不使能、越限/非有限目标拒绝及显式扭矩释放。
- 未烧录或驱动实物；GUI 的真实串口、实际舵机行为与带载停止效果仍需按台架清单验收。
- 使用方法与测试命令见 [Linux 图形上位机](linux_gui.md)。

## 已执行

- CMake Debug 构建，新增 C 核心使用 `-Wall -Wextra -Werror -Wpedantic`。
- 3 个 CTest 测试程序全部通过：新驱动测试、原协议测试、原校准测试。
- 新驱动测试包含 121782 次断言：六轴有效编码器位置往返、边界拒绝、整组原子校验、编码器回绕、限速、启动状态（含迟到舵机的首次扭矩检查）、心跳、失联、温度、跟随失败、扭矩失败及写失败。
- FT-SCS 测试涵盖56字节六轴同步帧、缓冲不足、重复ID、空指针、错误校验、噪声、碎片收包、错误ID、无参数设备错误帧、迟到帧恢复、缺失回声及持续噪声的有界失败。
- 主机协议测试涵盖 CRC16 标准向量、坏帧、10万字节畸形流、序号回绕、重复应答缓存、同序号不同内容和会话接管。
- 13 个 Python 单元/串口PTY集成测试通过：实际 C 模拟器与真实 Python 客户端通信，覆盖六轴目标和反馈、独立心跳看门狗、连续停止/使能的心跳重启、丢失ENABLE应答的原样重试、配置校验/应用及半帧超时恢复；新增完整实例的默认查询、腕部往返和越限目标在使能前拒绝验证。
- 新增 C 核心以 AddressSanitizer 与 UndefinedBehaviorSanitizer 重新构建，C测试和使用该模拟器的13个Python测试通过。运行环境受ptrace约束，关闭了LeakSanitizer；新增C核心没有动态内存分配。
- ESP-IDF 6.1 / Xtensa ESP32-S3 完整固件构建已通过。
- 备用 UART2 上位机模式与总线回声开启组合，用同一 ESP32-S3 编译器完成语法检查。
- 板载 UART0 模式（TX43/RX44、115200、无文本控制台）使用独立 sdkconfig 与构建目录，ESP-IDF 6.1 完整固件构建通过。默认原生 USB 模式仍单独构建验证。
- 初次交付时，原工程快照中记录的66个文件哈希保持一致。副本的编译缓存不复用原路径。
- 本轮 UART0 实例更新时，检测到原工程 `controller/main/main.c` 与初次快照已有差异；本轮未写入原工程目录，保留该文件现状。`verify_original.py` 仍会如实报告与初次快照的差异，不会恢复或覆盖文件。

## 复现命令

```bash
make test
cmake -S . -B build/sanitized -DMIMIC_SANITIZE=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build build/sanitized -j2
ASAN_OPTIONS=detect_leaks=0 ctest --test-dir build/sanitized --output-on-failure
ASAN_OPTIONS=detect_leaks=0 MIMIC_SIMULATOR="$PWD/build/sanitized/simulator" \
  PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s host/tests -v
```

## 未执行

没有烧录、连接或操作实际机械臂。实际反馈周期、USB驱动差异、舵机固件兼容、NVS掉电保存、跨零点机械路径、带载保持和硬件急停效果均须按 `commissioning.md` 验收。
