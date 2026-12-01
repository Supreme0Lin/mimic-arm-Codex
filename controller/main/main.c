/* ESP32-S3 平台适配层。只有 app_main 所在线程接触舵机总线；协议解析和
 * 整臂控制逻辑均可在主机运行测试，原来的实验代码保存在 legacy/。 */
#include "arm_driver.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host_protocol.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <string.h>
#define SERVO_UART UART_NUM_1
#if CONFIG_MIMIC_HOST_UART0
/* 板载 USB 转串口与二进制协议共用 UART0 时，关闭文本控制台以免混入日志。 */
#if !CONFIG_ESP_CONSOLE_NONE || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
#error "UART0 host protocol requires ESP_CONSOLE_NONE and no secondary console"
#endif
#define HOST_UART UART_NUM_0
#else
#define HOST_UART UART_NUM_2
#endif
static const char *TAG = "MimicCodex";
static sts_bus_t bus;
static arm_driver_t arm;
static hp_server_t server;
static hp_parser_t parser;
static hp_frame_t request;
static uint8_t response[HP_MAX_FRAME];
static bool storage_ready;
static bool phase_known[254];
static uint8_t phase_cache[254];
static uint32_t monotonic_ms(void *unused) {
    (void)unused;
    return (uint32_t)(esp_timer_get_time() / 1000);
}
static TickType_t ticks(uint32_t ms) {
    return pdMS_TO_TICKS(ms) + 1;
}
static int servo_write(void *unused, const uint8_t *p, size_t n, uint32_t timeout) {
    (void)unused;
    int sent = uart_write_bytes(SERVO_UART, p, n);
    if (sent != (int)n || uart_wait_tx_done(SERVO_UART, ticks(timeout)) != ESP_OK)
        return -1;
    return sent;
}
static int servo_read(void *unused, uint8_t *p, size_t n, uint32_t timeout) {
    (void)unused;
    return uart_read_bytes(SERVO_UART, p, (uint32_t)n, ticks(timeout));
}
static int16_t signed_magnitude(uint16_t v, unsigned sign) {
    uint16_t bit = (uint16_t)(1u << sign);
    int16_t magnitude = (int16_t)(v & (bit - 1));
    return (v & bit) ? (int16_t)-magnitude : magnitude;
}
static bool ok_or_servo_data(sts_status_t s, uint8_t expected) {
    return s == STS_OK || (s == STS_ERR_SERVO && bus.last_param_len == expected);
}
static sts_status_t read_feedback(void *unused, uint8_t id, arm_feedback_t *out) {
    (void)unused;
    uint8_t p[8] = {0}, torque = 0;
    sts_status_t s = sts_bus_read(&bus, id, 0x38, p, sizeof p);
    out->error = bus.last_servo_error;
    if (!ok_or_servo_data(s, sizeof p))
        return s;
    out->position = sts_le_to_u16(p);
    out->speed = signed_magnitude(sts_le_to_u16(p + 2), 15);
    out->load = signed_magnitude(sts_le_to_u16(p + 4), 10);
    out->voltage = p[6];
    out->temperature = p[7];
    s = sts_bus_read(&bus, id, 0x28, &torque, 1);
    out->error |= bus.last_servo_error;
    if (!ok_or_servo_data(s, 1))
        return s;
    out->torque = torque;
    if (!phase_known[id]) {
        s = sts_bus_read(&bus, id, 0x12, &phase_cache[id], 1);
        out->error |= bus.last_servo_error;
        if (!ok_or_servo_data(s, 1))
            return s;
        phase_known[id] = true;
    }
    out->phase = phase_cache[id];
    return STS_OK;
}
static sts_status_t check_mode(void *unused, uint8_t id) {
    (void)unused;
    uint8_t mode, phase, resolution, limits[4];
    sts_status_t s = sts_bus_read(&bus, id, 0x21, &mode, 1);
    if (s != STS_OK)
        return s;
    s = sts_bus_read(&bus, id, 0x12, &phase, 1);
    if (s != STS_OK)
        return s;
    s = sts_bus_read(&bus, id, 0x1e, &resolution, 1);
    if (s != STS_OK)
        return s;
    s = sts_bus_read(&bus, id, 0x09, limits, sizeof limits);
    if (s != STS_OK)
        return s;
    if (sts_le_to_u16(limits) != 0 || sts_le_to_u16(limits + 2) != 4095)
        return STS_ERR_INVALID_PARAM; /* 要求单圈完整硬件范围，统一由软件行程限位。 */
    /* 不自动改 EEPROM：型号/固件/舵机配置与本驱动约定不符时拒绝上扭矩。 */
    phase_cache[id] = phase;
    phase_known[id] = true;
    return mode == 0 && !(phase & 0x10u) && resolution == 1 ? STS_OK : STS_ERR_INVALID_PARAM;
}
static sts_status_t profiles(void *unused, const sts_profile_t *p, size_t n) {
    (void)unused;
    if (!p || !n || n > 6)
        return STS_ERR_INVALID_PARAM;
    sts_profile_t native[6];
    for (size_t i = 0; i < n; i++) {
        if (p[i].id >= 254 || !phase_known[p[i].id])
            return STS_ERR_NOT_INIT;
        native[i] = p[i];
        native[i].speed = sts_speed_to_native(p[i].speed, phase_cache[p[i].id]);
        if (!native[i].speed)
            return STS_ERR_INVALID_PARAM;
    }
    return sts_bus_sync_profiles(&bus, native, n);
}
static sts_status_t torque(void *unused, uint8_t id, bool enabled) {
    (void)unused;
    uint8_t v = enabled ? 1 : 0, check = 255;
    sts_status_t written = sts_bus_write(&bus, id, 0x28, &v, 1);
    /* ACK 丢失也回读实际状态；关闭/使能成功以回读一致为准。 */
    sts_status_t read = sts_bus_read(&bus, id, 0x28, &check, 1);
    if (read == STS_OK && check == v)
        return STS_OK;
    return written != STS_OK ? written : (read != STS_OK ? read : STS_ERR_SERVO);
}
static bool save_config(void *unused, const uint8_t *data, size_t n) {
    (void)unused;
    if (!storage_ready || n != ARM_CONFIG_WIRE_SIZE)
        return false;
    uint8_t blob[ARM_CONFIG_WIRE_SIZE + 4];
    blob[0] = 1;
    blob[1] = 0;
    memcpy(blob + 2, data, n);
    uint16_t crc = hp_crc16(blob, n + 2);
    blob[n + 2] = (uint8_t)crc;
    blob[n + 3] = (uint8_t)(crc >> 8);
    nvs_handle_t handle;
    if (nvs_open("mimic", NVS_READWRITE, &handle) != ESP_OK)
        return false;
    esp_err_t e = nvs_set_blob(handle, "calibration", blob, sizeof blob);
    if (e == ESP_OK)
        e = nvs_commit(handle);
    nvs_close(handle);
    return e == ESP_OK;
}
static bool load_config(arm_config_t *out) {
    if (!storage_ready)
        return false;
    nvs_handle_t h;
    if (nvs_open("mimic", NVS_READONLY, &h) != ESP_OK)
        return false;
    uint8_t b[ARM_CONFIG_WIRE_SIZE + 4];
    size_t n = sizeof b;
    esp_err_t e = nvs_get_blob(h, "calibration", b, &n);
    nvs_close(h);
    if (e != ESP_OK || n != sizeof b || b[0] != 1 || b[1] != 0)
        return false;
    uint16_t crc = (uint16_t)(b[n - 2] | ((uint16_t)b[n - 1] << 8));
    return hp_crc16(b, n - 2) == crc && arm_decode_config(b + 2, ARM_CONFIG_WIRE_SIZE, out);
}
static esp_err_t init_uart(uart_port_t port, int tx, int rx, int baud) {
    uart_config_t c = {.baud_rate = baud,
                       .data_bits = UART_DATA_8_BITS,
                       .parity = UART_PARITY_DISABLE,
                       .stop_bits = UART_STOP_BITS_1,
                       .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                       .source_clk = UART_SCLK_DEFAULT};
    esp_err_t e = uart_driver_install(port, 2048, 2048, 0, NULL, 0);
    if (e != ESP_OK)
        return e;
    e = uart_param_config(port, &c);
    if (e == ESP_OK)
        e = uart_set_pin(port, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (e != ESP_OK)
        uart_driver_delete(port);
    return e;
}
static int host_read(uint8_t *p, size_t n) {
#if CONFIG_MIMIC_HOST_USB
    return usb_serial_jtag_read_bytes(p, (uint32_t)n, 0);
#else
    return uart_read_bytes(HOST_UART, p, (uint32_t)n, 0);
#endif
}
static int host_write(const uint8_t *p, size_t n) {
#if CONFIG_MIMIC_HOST_USB
    return usb_serial_jtag_write_bytes(p, n, ticks(10));
#else
    return uart_write_bytes(HOST_UART, p, n);
#endif
}
void app_main(void) {
    esp_err_t e = nvs_flash_init();
    storage_ready = e == ESP_OK;
    /* 不自动擦除 NVS：损坏/版本不符时保留数据，使用默认配置并报告。 */
    if (!storage_ready)
        ESP_LOGW(TAG, "NVS unavailable: %s; using compiled calibration", esp_err_to_name(e));
    arm_config_t config;
    arm_default_config(&config);
    if (load_config(&config))
        ESP_LOGI(TAG, "Loaded calibrated configuration from NVS");
    if (init_uart(SERVO_UART, CONFIG_MIMIC_SERVO_TX_PIN, CONFIG_MIMIC_SERVO_RX_PIN, 1000000) !=
        ESP_OK) {
        ESP_LOGE(TAG, "Servo UART init failed");
        return;
    }
    sts_transport_t transport = {NULL, servo_write, servo_read, monotonic_ms};
#if CONFIG_MIMIC_SERVO_ECHO
    const bool echo = true;
#else
    const bool echo = false;
#endif
    if (sts_bus_init(&bus, &transport, 20, echo) != STS_OK)
        return;
#if CONFIG_MIMIC_HOST_USB
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 2048, .rx_buffer_size = 2048};
    if (usb_serial_jtag_driver_install(&usb) != ESP_OK) {
        ESP_LOGE(TAG, "Host USB init failed");
        return;
    }
#else
    if (CONFIG_MIMIC_HOST_TX_PIN == CONFIG_MIMIC_SERVO_TX_PIN ||
        CONFIG_MIMIC_HOST_TX_PIN == CONFIG_MIMIC_SERVO_RX_PIN ||
        CONFIG_MIMIC_HOST_RX_PIN == CONFIG_MIMIC_SERVO_TX_PIN ||
        CONFIG_MIMIC_HOST_RX_PIN == CONFIG_MIMIC_SERVO_RX_PIN ||
        init_uart(HOST_UART, CONFIG_MIMIC_HOST_TX_PIN, CONFIG_MIMIC_HOST_RX_PIN, 115200) !=
            ESP_OK) {
        ESP_LOGE(TAG, "Host UART pins/init invalid");
        return;
    }
#endif
    arm_io_t io = {NULL, read_feedback, check_mode, profiles, torque, monotonic_ms};
    arm_init(&arm, &config, &io);
    hp_server_init(&server, &arm, save_config, NULL);
    ESP_LOGI(TAG, "Ready: binary host protocol v1, six servos; explicit ENABLE required");
    uint32_t last = monotonic_ms(NULL) - ARM_POLL_MS;
    uint32_t last_rx = monotonic_ms(NULL);
    for (;;) {
        uint32_t t = monotonic_ms(NULL);
        if (t - last >= ARM_POLL_MS) {
            last = t;
            arm_tick(&arm);
        }
        uint8_t input[256];
        bool got_bytes = false;
        int n;
        while ((n = host_read(input, sizeof input)) > 0) {
            got_bytes = true;
            last_rx = monotonic_ms(NULL);
            for (int i = 0; i < n; i++)
                if (hp_feed(&parser, input[i], &request)) {
                    size_t size = hp_server_handle(&server, &request, response, sizeof response);
                    if (size && host_write(response, size) != (int)size)
                        ESP_LOGW(TAG, "Host response incomplete; client may retry same sequence");
                }
        }
        if (!got_bytes && parser.length && monotonic_ms(NULL) - last_rx > 200)
            parser.length = 0; /* 丢弃停在半帧的请求，不让错误长度永久阻塞解析。 */
        vTaskDelay(1);
    }
}
