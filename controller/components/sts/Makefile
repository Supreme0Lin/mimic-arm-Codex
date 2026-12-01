CC = gcc
CFLAGS = -Wall -Wextra -g

TARGET = test_sts
OBJ = test_sts.o sts_protocol.o

all: $(TARGET)

# 链接：成品 test_sts ← 原料 两个 .o 文件
$(TARGET): $(OBJ)
	$(CC) $(CFLAGS) -o $@ $^

# 编译：任何 XXX.o ← XXX.c，头文件和 Makefile 也算原料
%.o: %.c sts_protocol.h Makefile
	$(CC) $(CFLAGS) -c $< -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET) $(OBJ)

.PHONY: all clean run