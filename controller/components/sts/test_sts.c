#include <stdio.h>
#include <string.h>
#include <assert.h>
#include "sts_protocol.h"

/* 测试 sts_build_ping 函数 */
int main(){
    uint8_t buf[16] = {0};
    //size_t是无符号整数类型，通常用于表示对象的大小，sizeof 返回的就是 size_t 类型
    size_t len;

    /* 测试 1：正常构造 PING 帧 */
    //memset 初始化 buf 为 0xAA
    memset(buf, 0xAA, sizeof(buf));    /* 下毒：填满 0xAA，暴露"读了没写过的字节" */

    len = sts_build_ping(1, buf, sizeof(buf));

    for (size_t i = 0; i < len; i++) {
        printf("%02X ", buf[i]);
    }
    printf("\n");

    assert(len == 6);
    assert(buf[5] == 0xFB);
    assert(buf[6] == 0xAA);            /* 第 7 个字节没被动过：函数没有越界写 */

    /* 测试 2：缓冲区不够大 */
    len = sts_build_ping(1, buf, 5);
    assert(len == 0);

    /* 测试 3：正常的 PING 应答 */
    {
        const uint8_t data[] = {0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC};
        sts_reply_t reply;

        assert(sts_parse_reply(data, sizeof(data), &reply) == STS_OK);
        assert(reply.id == 1);
        assert(reply.error == 0);
        assert(reply.param_len == 0);  
        printf("Test 3 passed.\n");      
    }

    /* 测试 4：带参数的应答 */
    {
        const uint8_t data[] = {0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0xF2};
        sts_reply_t reply;

        assert(sts_parse_reply(data, sizeof(data), &reply) == STS_OK);
        assert(reply.param_len == 2);
        assert(reply.params[0] == 0x00);
        assert(reply.params[1] == 0x08);  
        printf("Test 4 passed.\n");
    }

    /* 测试 5：校验和错误 */
    {
        const uint8_t data[] = {0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFD};
        sts_reply_t reply;

        assert(sts_parse_reply(data, sizeof(data), &reply) == STS_ERR_CHECKSUM);
        printf("Test 5 passed.\n");
    }

    /* 测试 6：帧被截断 */
    {
        const uint8_t data[] = {0xFF, 0xFF, 0x01, 0x02, 0x00};
        sts_reply_t reply;

        assert(sts_parse_reply(data, sizeof(data), &reply) == STS_ERR_SHORT);
        printf("Test 6 passed.\n");
    }

    /* 测试 7：帧头错误 */
    {
        const uint8_t data[] = {0x00, 0xFF, 0x01, 0x02, 0x00, 0xFC};
        sts_reply_t reply;

        assert(sts_parse_reply(data, sizeof(data), &reply) == STS_ERR_HEADER);
        printf("Test 7 passed.\n");
    }

    /* 测试 8：长度字段不合理 */
    {
        const uint8_t data[] = {0xFF, 0xFF, 0x01, 0x01, 0x00, 0xFF};
        sts_reply_t reply;

        assert(sts_parse_reply(data, sizeof(data), &reply) == STS_ERR_LENGTH);
        printf("Test 8 passed.\n");
    }

    /* 测试 9：读指令 */
    {
        const uint8_t expected[] = {0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE};
        assert(sts_build_read(1, STS_ADDR_PRESENT_POSITION, 2, buf, sizeof(buf)) == 8);
        assert(memcmp(buf, expected, sizeof(expected)) == 0);
        assert(buf[8] == 0xAA);              /* 第 9 个字节没被动过 */
        printf("Test 9 passed.\n");
    }

    /* 测试 10：小端序转换 */
    {
        uint8_t b[2];
        sts_u16_to_le(2048, b);
        assert(b[0] == 0x00);
        assert(b[1] == 0x08);
        assert(sts_le_to_u16(b) == 2048);
        printf("Test 10 passed.\n");
    }

    /* 测试 11：写指令 */
    {
        uint8_t b[2];
        const uint8_t expected[] = {0xFF, 0xFF, 0x01, 0x05, 0x03, 0x2A, 0x00, 0x08, 0xC4};
        sts_u16_to_le(2048, b);
        assert(sts_build_write(1, STS_ADDR_GOAL_POSITION, b, 2, buf, sizeof(buf)) == 9);
        assert(memcmp(buf, expected, sizeof(expected)) == 0);
        assert(buf[9] == 0xAA);              /* 第 10 个字节没被动过 */
        printf("Test 11 passed.\n");
    }    

    /* 测试 12：写指令缓冲区不够 */
    {
        uint8_t b[2];
        sts_u16_to_le(2048, b);
        assert(sts_build_write(1, STS_ADDR_GOAL_POSITION, b, 2, buf, 8) == 0);
        printf("Test 12 passed.\n");
    }

    /* 测试 13：关闭扭矩报文 */
    {
        uint8_t value = 0;
        memset(buf, 0xAA, sizeof(buf));
        const uint8_t expected[] = {0xFF, 0xFF, 0x64, 0x04, 0x03, 0x28, 0x00, 0x6C};
        assert(sts_build_write(100, STS_ADDR_TORQUE_ENABLE, &value, 1, buf, sizeof(buf)) == 8);
        assert(memcmp(buf, expected, sizeof(expected)) == 0);
        assert(buf[8] == 0xAA);              /* 第 9 个字节没被动过 */
        printf("Test 13 passed.\n");
    }    

    printf("All tests passed.\n");
    return 0;
}
