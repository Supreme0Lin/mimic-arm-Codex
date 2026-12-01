## MimicArm 常用命令速查

### 1. 每天的固定流程

bash

```bash
# 开工
cd ~/mimic-arm-Codex
git status          # 确认没有未提交的修改，应显示"干净的工作区"
git pull            # 取回另一台电脑推送的最新提交

# 收工
git status          # 看看改了哪些文件
git add 文件或目录   # 把改动加入暂存区，例如 git add controller
git commit -m "说明" # 提交，说明写清这次做了什么
git push            # 推送到 GitHub
```

**口诀：开工先 pull，收工必 push。**

### 2. Git：查看信息

| 命令                              | 作用                                         |
| --------------------------------- | -------------------------------------------- |
| `git status`                      | 哪些文件被修改、哪些未跟踪                   |
| `git log --oneline -5`            | 最近 5 条提交，每条一行                      |
| `git log --oneline --graph --all` | 用字符画显示分支和分叉                       |
| `git diff`                        | 还没 `git add` 的具体改动                    |
| `git diff --staged`               | 已经 `git add`、还没提交的改动               |
| `git ls-files`                    | 所有被 Git 管理的文件                        |
| `git check-ignore -v 文件名`      | 这个文件为什么被忽略、命中 .gitignore 第几行 |
| `git remote -v`                   | 关联的远程仓库地址                           |

### 3. Git：常见情况处理

| 情况                              | 命令                     | 说明                         |
| --------------------------------- | ------------------------ | ---------------------------- |
| pull 前有未提交的修改，想先收起来 | `git stash`              | 临时存起来，工作区恢复干净   |
| 把收起来的修改放回来              | `git stash pop`          |                              |
| 放弃某个文件的修改                | `git restore 文件名`     | **修改永久丢失**，执行前确认 |
| 移动或重命名文件                  | `git mv 旧路径 新路径`   | 保留文件历史                 |
| 已提交过的文件移出 Git 管理       | `git rm --cached 文件名` | 不删本地文件；目录要加 `-r`  |

### 4. Git：首次设置（每台电脑一次）

bash

```bash
git config --global user.name "你的名字"
git config --global user.email "你的邮箱"
ssh-keygen -t ed25519 -C "lin@home"    # 三个提问都直接回车
cat ~/.ssh/id_ed25519.pub              # 复制公钥（带 .pub）添加到 GitHub
ssh -T git@github.com                  # 看到 Hi 用户名 即成功
git clone git@github.com:Supreme0Lin/mimic-arm-Codex.git ~/mimic-arm-Codex
```

**私钥 `id_ed25519`（不带 .pub）绝不能给任何人，也不能放进仓库。**

------

### 5. ESP-IDF 环境

bash

```bash
# 每个新终端都要执行一次，否则找不到 idf.py
source "/home/lin/.espressif/tools/activate_idf_v6.1.sh"

echo $IDF_PATH      # 验证：打印安装路径
idf.py --version    # 验证：打印 ESP-IDF v6.1
```

**让激活更省事**：在 `~/.bashrc` 末尾加一行

bash

```bash
alias get_idf='source "/home/lin/.espressif/tools/activate_idf_v6.1.sh"'
```

保存后执行一次 `source ~/.bashrc`，以后新终端里输入 `get_idf` 就能激活。

- `~/.bashrc`：每次打开终端时自动执行的配置文件
- `alias 短名='长命令'`：给长命令起个短名字

### 6. ESP32 固件：编译、烧录、监视

bash

```bash
cd ~/mimic-arm-Codex/controller

idf.py build                    # 编译默认原生 USB 固件，出现 Project build complete 即成功
idf.py -p /dev/ttyACM0 flash    # 仅烧录固件（注意：/dev/ttyACM0 为二进制协议口，不要与上位机同时挂 monitor）
idf.py -p /dev/ttyUSB0 monitor  # 如需查看文本日志，请在默认 USB 固件下连接独立 UART0 日志口查看
```

- **退出监视器：`Ctrl + ]`**
- **重要提醒**：不要在上位机（GUI 或 `mimic_arm.py`）使用的同一个协议串口上同时运行 `idf.py monitor`
- 烧录成功的标志：`Hash of data verified`
- 卡在 `Connecting....`：按住开发板的 BOOT 键，开始写入后松开

| 其他命令                    | 作用                                                       |
| --------------------------- | ---------------------------------------------------------- |
| `idf.py menuconfig`         | 图形化配置菜单，修改保存在 `sdkconfig`                     |
| `idf.py fullclean`          | 彻底删除编译产物，遇到莫名其妙的编译问题时用               |
| `idf.py size`               | 查看固件占用的 Flash 和内存                                |
| `idf.py set-target esp32s3` | 设置目标芯片。**本工程已设置好，不要再执行**，它会清空配置 |

### 7. 开发板连接（VMware 虚拟机）

1. 插上开发板
2. VMware 菜单：**虚拟机 → 可移动设备 → 选中开发板 → 连接（与主机断开连接）**
3. 查看设备名：

bash

```bash
ls /dev/ttyUSB* /dev/ttyACM*   # 芯片自带 USB 口通常是 ttyACM0，USB 转串口芯片通常是 ttyUSB0
sudo dmesg | tail -n 5         # 查看内核识别设备的日志
```

串口报 `Permission denied`：

bash

```bash
sudo usermod -aG dialout $USER   # -a 不能漏；之后注销重新登录才生效
```

------

### 8. 协议层：电脑上测试

bash

```bash
make -C ~/mimic-arm-Codex/controller/components/sts run     # 看到 All tests passed 即通过
make -C ~/mimic-arm-Codex/controller/components/sts clean   # 删除测试的编译产物
```

`-C 目录`：先进入该目录再执行 make，不改变你当前的位置。

### 9. host：交叉编译练习

bash

```bash
cd ~/mimic-arm-Codex/host
make          # x86 版本，输出到 build/x86_64-linux-gnu/
make arm      # ARM64 版本，输出到 build/aarch64-linux-gnu/
make run-arm  # 编译 ARM64 版本并用 qemu 运行
make -n       # 只打印将要执行的命令，不真正执行（调试 Makefile 用）
make clean    # 删除 build 目录
```

### 10. 排查问题的检查清单

| 现象                       | 先查什么                             | 命令                             |
| -------------------------- | ------------------------------------ | -------------------------------- |
| 结果和改过的代码对不上     | 文件是否保存（标签页上的白点）       | `grep -n "关键词" 文件名`        |
| 日志里出现代码里没写的内容 | 是否真的重新烧录了                   | 看有没有 `Hash of data verified` |
| 找不到 `idf.py`            | 当前终端是否激活了环境               | `get_idf`                        |
| 编译找不到头文件           | 组件 `CMakeLists.txt` 的依赖是否列全 | 检查 `PRIV_REQUIRES`             |
| 找不到串口设备             | 开发板是否连接到了虚拟机             | `ls /dev/ttyACM* /dev/ttyUSB*`   |
| 错误码 127                 | 命令名拼错或没安装                   | 检查拼写                         |

------

### 保存并提交

bash

```bash
mkdir -p ~/mimic-arm-Codex/docs
# 用 VS Code 新建 ~/mimic-arm-Codex/docs/commands.md，把上面的内容粘贴进去并保存
cd ~/mimic-arm-Codex
git add docs/commands.md
git commit -m "docs: add common commands cheatsheet"
git push
```