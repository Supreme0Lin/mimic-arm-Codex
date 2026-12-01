# 成品: 原料
# 	做法
# 	$@		成品				build/x86_64-linux-gnu/hello
# 	$<		第一个原料			build/x86_64-linux-gnu/hello.o
# 	$^		全部原料			build/x86_64-linux-gnu/hello.o
# 	$(@D)	成品所在的目录		build/x86_64-linux-gnu
# 	$(@F)	成品的文件名		hello

# ========== 1. 工具链 ==========
# 交叉编译前缀：默认为空（用本机 gcc）
# 编 ARM 版时传入 CROSS_COMPILE=aarch64-linux-gnu-，CC 就变成 aarch64-linux-gnu-gcc
CROSS_COMPILE ?=
CC := $(CROSS_COMPILE)gcc

# 问编译器自己的目标平台，用作输出目录名
ARCH := $(shell $(CC) -dumpmachine)
BUILD_DIR := build/$(ARCH)

$(info CC        = $(CC))
$(info ARCH      = $(ARCH))
$(info BUILD_DIR = $(BUILD_DIR))

ifeq ($(ARCH),)
$(error 编译器 $(CC) 无法运行，请检查名字是否拼错、是否已安装)
endif

# ========== 2. 编译选项 ==========
# -Wall -Wextra：打开常见警告   -O2：优化   -g：保留调试信息
CFLAGS := -Wall -Wextra -O2 -g

# ========== 3. 文件 ==========
TARGET := $(BUILD_DIR)/hello
OBJ    := $(BUILD_DIR)/hello.o

# ========== 4. 规则 ==========
# 默认目标：第一个规则就是直接敲 make 时执行的
# 把 all 放在最前面，作为"总目标"，以后程序变多了，只要往 all 后面加名字即可
all: $(TARGET)

# 链接：成品 hello ← 原料 hello.o
# $^ 表示所有依赖文件，$@ 表示目标文件,
$(TARGET): $(OBJ)
	$(CC) $^ -o $@

# 编译：成品 hello.o ← 原料 hello.c
# $< 表示第一个依赖文件，$@ 表示目标文件
$(OBJ): src/hello.c Makefile
	mkdir -p $(@D) 
	$(CC) $(CFLAGS) -c $< -o $@

# ========== 5. 快捷任务 ==========
# 编译 ARM 版：带上前缀，再调用一次 make
arm:
	$(MAKE) CROSS_COMPILE=aarch64-linux-gnu-

# 先编译 ARM 版，再用 qemu 运行
run-arm: arm
	qemu-aarch64 -L /usr/aarch64-linux-gnu build/aarch64-linux-gnu/hello

# 删除所有编译产物
clean:
	rm -rf build

JOINT_CAL_DIR := ../controller/components/joint_calibration

$(BUILD_DIR)/test_position_delta: src/test_position_delta.c $(JOINT_CAL_DIR)/joint_calibration.c $(JOINT_CAL_DIR)/joint_calibration.h Makefile
	mkdir -p $(@D)
	$(CC) $(CFLAGS) -std=c11 -I$(JOINT_CAL_DIR) $< $(JOINT_CAL_DIR)/joint_calibration.c -o $@

test-position: $(BUILD_DIR)/test_position_delta
	./$<

.PHONY: all arm run-arm clean test-position
