/**
 * @file main.c
 * @brief ESP32-S3 | DS1307 (I2C) + SSD1306 (I2C) + BME280 (SPI)
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_log.h"

// ================================================================
// КОНФІГУРАЦІЯ ПІНІВ
// ================================================================

#define I2C_SDA_PIN         1
#define I2C_SCL_PIN         2
#define I2C_PORT            I2C_NUM_0

#define SSD1306_ADDR        0x3C
#define DS1307_ADDR         0x68

#define SPI_MOSI_PIN        11
#define SPI_MISO_PIN        13
#define SPI_CLK_PIN         12
#define SPI_CS_BME_PIN      10

static const char *TAG = "CLOCK_BME";

// ================================================================
// ШРИФТ 5×8
// ================================================================

static const uint8_t font5x8[43][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // [0]  ' '
    {0x00, 0x60, 0x60, 0x00, 0x00}, // [1]  '.'
    {0x00, 0x00, 0x00, 0x00, 0x00}, // [2]  резерв
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // [3]  '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // [4]  '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // [5]  '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // [6]  '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // [7]  '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // [8]  '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // [9]  '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // [10] '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // [11] '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // [12] '9'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // [13] ':'
    {0x00, 0x00, 0x00, 0x00, 0x00}, // [14] ';'
    {0x00, 0x00, 0x00, 0x00, 0x00}, // [15] '<'
    {0x00, 0x00, 0x00, 0x00, 0x00}, // [16] '='
    {0x00, 0x00, 0x00, 0x00, 0x00}, // [17] '>'
    {0x00, 0x00, 0x00, 0x00, 0x00}, // [18] '?'
    {0x00, 0x00, 0x00, 0x00, 0x00}, // [19] '@'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // [20] 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // [21] 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // [22] 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // [23] 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // [24] 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // [25] 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // [26] 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // [27] 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // [28] 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // [29] 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // [30] 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // [31] 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // [32] 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // [33] 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // [34] 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // [35] 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // [36] 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // [37] 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // [38] 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // [39] 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // [40] 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // [41] 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // [42] 'W'
};

// ================================================================
// СТРУКТУРИ ДАНИХ
// ================================================================

typedef struct {
    uint8_t sec, min, hour;
    uint8_t day, date, month, year;
} rtc_time_t;

typedef struct {
    float temperature; // °C
    float humidity;    // %RH
    float pressure;    // hPa
} bme280_data_t;

// ================================================================
// ГЛОБАЛЬНІ ЗМІННІ
// ================================================================

static const char *days[] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t oled_handle;
static i2c_master_dev_handle_t rtc_handle;

static spi_device_handle_t bme280_handle;

static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
static uint8_t  dig_H1, dig_H3;
static int16_t  dig_H2, dig_H4, dig_H5;
static int8_t   dig_H6;
static int32_t  t_fine; 

static bme280_data_t     bme_shared = {0};
static SemaphoreHandle_t bme_mutex  = NULL;

// ================================================================
// УТИЛІТИ: BCD ↔ DEC
// ================================================================

static uint8_t bcd_to_dec(uint8_t val) {
    return (val >> 4) * 10 + (val & 0x0F);
}

static uint8_t dec_to_bcd(uint8_t val) {
    // Приклад: 47 → (4 << 4) | 7 = 0x47
    return ((val / 10) << 4) | (val % 10);
}

// ================================================================
// I2C ІНІЦІАЛІЗАЦІЯ
// ================================================================

static void i2c_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .i2c_port          = I2C_PORT,
        .scl_io_num        = I2C_SCL_PIN,
        .sda_io_num        = I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t oled_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = SSD1306_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &oled_cfg, &oled_handle));

    i2c_device_config_t rtc_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = DS1307_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &rtc_cfg, &rtc_handle));

    ESP_LOGI(TAG, "I2C ініціалізовано: SDA=%d SCL=%d", I2C_SDA_PIN, I2C_SCL_PIN);
}

// ================================================================
// DS1307: ЧИТАННЯ / ЗАПИС ЧАСУ
// ================================================================

static void rtc_read_time(rtc_time_t *time) {
    uint8_t reg  = 0x00; 
    uint8_t data[7];

    i2c_master_transmit_receive(rtc_handle, &reg, 1, data, 7, -1);

    time->sec   = bcd_to_dec(data[0] & 0x7F); 
    time->min   = bcd_to_dec(data[1]);
    time->hour  = bcd_to_dec(data[2] & 0x3F);
    time->day   = bcd_to_dec(data[3]);         
    time->date  = bcd_to_dec(data[4]);
    time->month = bcd_to_dec(data[5]);
    time->year  = bcd_to_dec(data[6]);         
}

static void rtc_set_time(rtc_time_t *time) {
    uint8_t data[8];
    data[0] = 0x00; 
    data[1] = dec_to_bcd(time->sec);
    data[2] = dec_to_bcd(time->min);
    data[3] = dec_to_bcd(time->hour);
    data[4] = dec_to_bcd(time->day);
    data[5] = dec_to_bcd(time->date);
    data[6] = dec_to_bcd(time->month);
    data[7] = dec_to_bcd(time->year);
    i2c_master_transmit(rtc_handle, data, 8, -1);
}

static void rtc_set_from_compile_time(void) {

    const char *months_str = "JanFebMarAprMayJunJulAugSepOctNovDec";
    char mon_str[4];
    int  day, year, hour, min, sec;

    sscanf(__DATE__, "%3s %d %d", mon_str, &day, &year);
    sscanf(__TIME__, "%d:%d:%d",  &hour, &min, &sec);

    int month = 1;
    for (int i = 0; i < 12; i++) {
        if (strncmp(mon_str, months_str + i * 3, 3) == 0) {
            month = i + 1;
            break;
        }
    }

    rtc_time_t t = {
        .sec   = (uint8_t)sec,
        .min   = (uint8_t)min,
        .hour  = (uint8_t)hour,
        .day   = 7,                     
        .date  = (uint8_t)day,
        .month = (uint8_t)month,
        .year  = (uint8_t)(year - 2000),
    };
    rtc_set_time(&t);

    ESP_LOGI(TAG, "RTC встановлено: %02d:%02d:%02d %02d.%02d.%04d",
             hour, min, sec, day, month, year);
}

static bool rtc_needs_init(void) {

    rtc_time_t t;
    rtc_read_time(&t);
    return (t.year == 0 && t.month == 0);
}

// ================================================================
// SPI ІНІЦІАЛІЗАЦІЯ
// ================================================================

static void spi_bus_init(void) {
    spi_bus_config_t bus_cfg = {
        .mosi_io_num   = SPI_MOSI_PIN,
        .miso_io_num   = SPI_MISO_PIN,
        .sclk_io_num   = SPI_CLK_PIN,
        .quadwp_io_num = -1, 
        .quadhd_io_num = -1,
        .max_transfer_sz = 64,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = 1000000,   
        .mode           = 0,         
        .spics_io_num   = SPI_CS_BME_PIN,
        .queue_size     = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev_cfg, &bme280_handle));

    ESP_LOGI(TAG, "SPI ініціалізовано: MOSI=%d MISO=%d CLK=%d CS=%d",
             SPI_MOSI_PIN, SPI_MISO_PIN, SPI_CLK_PIN, SPI_CS_BME_PIN);
}

// ================================================================
// BME280: НИЗЬКОРІВНЕВІ SPI ФУНКЦІЇ
// ================================================================

static uint8_t bme280_read_reg(uint8_t reg) {
    uint8_t tx[2] = { reg | 0x80, 0x00 };
    uint8_t rx[2] = { 0 };

    spi_transaction_t t = {
        .length    = 16,        
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_transmit(bme280_handle, &t);
    return rx[1]; 
}

static void bme280_write_reg(uint8_t reg, uint8_t val) {
    uint8_t tx[2] = { reg & 0x7F, val }; 
    spi_transaction_t t = {
        .length    = 16,
        .tx_buffer = tx,
        .rx_buffer = NULL,
    };
    spi_device_transmit(bme280_handle, &t);
}

static void bme280_read_burst(uint8_t reg, uint8_t *buf, size_t len) {

    uint8_t tx[len + 1];
    uint8_t rx[len + 1];
    memset(tx, 0, sizeof(tx));
    tx[0] = reg | 0x80; 

    spi_transaction_t t = {
        .length    = (len + 1) * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_transmit(bme280_handle, &t);
    memcpy(buf, rx + 1, len); 
}

// ================================================================
// BME280: КАЛІБРУВАЛЬНІ КОЕФІЦІЄНТИ
// ================================================================

static void bme280_read_calibration(void) {
    uint8_t buf[26];

    bme280_read_burst(0x88, buf, 26);

    dig_T1 = (uint16_t)((buf[1]  << 8) | buf[0]);
    dig_T2 = (int16_t) ((buf[3]  << 8) | buf[2]);
    dig_T3 = (int16_t) ((buf[5]  << 8) | buf[4]);
    dig_P1 = (uint16_t)((buf[7]  << 8) | buf[6]);
    dig_P2 = (int16_t) ((buf[9]  << 8) | buf[8]);
    dig_P3 = (int16_t) ((buf[11] << 8) | buf[10]);
    dig_P4 = (int16_t) ((buf[13] << 8) | buf[12]);
    dig_P5 = (int16_t) ((buf[15] << 8) | buf[14]);
    dig_P6 = (int16_t) ((buf[17] << 8) | buf[16]);
    dig_P7 = (int16_t) ((buf[19] << 8) | buf[18]);
    dig_P8 = (int16_t) ((buf[21] << 8) | buf[20]);
    dig_P9 = (int16_t) ((buf[23] << 8) | buf[22]);
    dig_H1 = buf[25];

    uint8_t hbuf[7];
    bme280_read_burst(0xE1, hbuf, 7);

    dig_H2 = (int16_t) ((hbuf[1] << 8) | hbuf[0]);
    dig_H3 = hbuf[2];
    dig_H4 = (int16_t)((hbuf[3] << 4) |  (hbuf[4] & 0x0F));
    dig_H5 = (int16_t)((hbuf[5] << 4) | ((hbuf[4] >> 4) & 0x0F));
    dig_H6 = (int8_t)hbuf[6];

    ESP_LOGI(TAG, "Калібрування: T1=%u T2=%d P1=%u H1=%u",
             dig_T1, dig_T2, dig_P1, dig_H1);
}

// ================================================================
// BME280: КОМПЕНСАЦІЙНІ ФОРМУЛИ 
// ================================================================

static float bme280_compensate_temperature(int32_t adc_T) {
    int32_t var1 = (((adc_T >> 3) - ((int32_t)dig_T1 << 1)) * dig_T2) >> 11;
    int32_t var2 = (((((adc_T >> 4) - (int32_t)dig_T1) *
                       ((adc_T >> 4) - (int32_t)dig_T1)) >> 12) *
                    (int32_t)dig_T3) >> 14;
    t_fine = var1 + var2;
    return (float)((t_fine * 5 + 128) >> 8) / 100.0f;
}

static float bme280_compensate_pressure(int32_t adc_P) {
    int64_t var1 = (int64_t)t_fine - 128000;
    int64_t var2 = var1 * var1 * (int64_t)dig_P6;
    var2 += (var1 * (int64_t)dig_P5) << 17;
    var2 += (int64_t)dig_P4 << 35;
    var1  = ((var1 * var1 * (int64_t)dig_P3) >> 8) + ((var1 * (int64_t)dig_P2) << 12);
    var1  = (((int64_t)1 << 47) + var1) * (int64_t)dig_P1 >> 33;
    if (var1 == 0) return 0.0f; // Захист від ділення на нуль
    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = ((int64_t)dig_P9 * (p >> 13) * (p >> 13)) >> 25;
    var2 = ((int64_t)dig_P8 * p) >> 19;
    p = ((p + var1 + var2) >> 8) + ((int64_t)dig_P7 << 4);
    return (float)p / 25600.0f; // Па → гПа (hPa)
}

static float bme280_compensate_humidity(int32_t adc_H) {
    int32_t v = t_fine - 76800;
    v = (((adc_H << 14) - ((int32_t)dig_H4 << 20) - ((int32_t)dig_H5 * v)) + 16384) >> 15;
    v = v * (((((v * (int32_t)dig_H6) >> 10) *
               (((v * (int32_t)dig_H3) >> 11) + 32768)) >> 10) + 2097152);
    v = (v >> 15) * (int32_t)dig_H1;          // Виправлена формула (errata datasheet)
    v = v - (((v >> 15) * (v >> 15)) >> 7) * (int32_t)dig_H1 / 16;
    if (v < 0)          v = 0;
    if (v > 419430400)  v = 419430400;         // 100% × 2^22 × 1024 = 419430400
    return (float)(v >> 12) / 1024.0f;
}

// ================================================================
// BME280: ІНІЦІАЛІЗАЦІЯ
// ================================================================

static void bme280_init(void) {
  
    uint8_t chip_id = bme280_read_reg(0xD0);
    ESP_LOGI(TAG, "BME280 Chip ID: 0x%02X (очікується 0x60)", chip_id);
    if (chip_id != 0x60) {
        ESP_LOGE(TAG, "BME280 не відповідає! Перевір підключення SPI.");
        return;
    }

    bme280_write_reg(0xE0, 0xB6);
    vTaskDelay(pdMS_TO_TICKS(10));

    bme280_read_calibration();

    bme280_write_reg(0xF2, 0x01);

    bme280_write_reg(0xF4, 0x27);

    bme280_write_reg(0xF5, 0xA0);

    ESP_LOGI(TAG, "BME280 ініціалізовано: Normal mode, T×1, P×1, H×1");
}

// ================================================================
// BME280: ЗЧИТУВАННЯ ВИМІРІВ
// ================================================================

static void bme280_read_raw(bme280_data_t *out) {

    uint8_t raw[8];
    bme280_read_burst(0xF7, raw, 8);

    int32_t adc_P = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);
    int32_t adc_T = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
    int32_t adc_H = ((int32_t)raw[6] << 8)  |  (int32_t)raw[7];

    out->temperature = bme280_compensate_temperature(adc_T);
    out->pressure    = bme280_compensate_pressure(adc_P);
    out->humidity    = bme280_compensate_humidity(adc_H);
}

// ================================================================
// SSD1306: КОМАНДИ ТА ІНІЦІАЛІЗАЦІЯ
// ================================================================

static void oled_send_cmd(uint8_t cmd) {

    uint8_t buf[2] = { 0x00, cmd };
    i2c_master_transmit(oled_handle, buf, 2, -1);
}

static void oled_init(void) {
    uint8_t cmds[] = {
        0xAE,       
        0xD5, 0x80, 
        0xA8, 0x3F, 
        0xD3, 0x00, 
        0x40,       
        0x8D, 0x14, 
        0x20, 0x00, 
        0xA1,       
        0xC8,       
        0xDA, 0x12, 
        0x81, 0xCF, 
        0xD9, 0xF1, 
        0xDB, 0x40, 
        0xA4,       
        0xA6,       
        0xAF,       
    };
    for (int i = 0; i < (int)sizeof(cmds); i++) oled_send_cmd(cmds[i]);
}

static void oled_clear(void) {

    oled_send_cmd(0x21); oled_send_cmd(0x00); oled_send_cmd(0x7F);
    oled_send_cmd(0x22); oled_send_cmd(0x00); oled_send_cmd(0x07);

    uint8_t payload[17];
    payload[0] = 0x40;
    memset(payload + 1, 0x00, 16);
    for (int i = 0; i < 64; i++) {
        i2c_master_transmit(oled_handle, payload, 17, -1);
    }
}

static void oled_set_cursor(uint8_t col, uint8_t page) {
    oled_send_cmd(0xB0 + page);                 
    oled_send_cmd(0x00 | (col & 0x0F));         
    oled_send_cmd(0x10 | ((col >> 4) & 0x0F)); 
}

static void oled_print_char(char c) {
    uint8_t index;
    if      (c == ' ')               index = 0;
    else if (c == '.')               index = 1;
    else if (c >= '0' && c <= ':')   index = (uint8_t)(c - '0' + 3);
    else if (c >= 'A' && c <= 'W')   index = (uint8_t)(c - 'A' + 20);
    else return; 

    uint8_t buf[6];
    buf[0] = 0x40; 
    for (int i = 0; i < 5; i++) buf[i + 1] = font5x8[index][i];
    i2c_master_transmit(oled_handle, buf, 6, -1);

    uint8_t gap[2] = { 0x40, 0x00 }; 
    i2c_master_transmit(oled_handle, gap, 2, -1);
}

static void oled_print_str(const char *str) {
    while (*str) oled_print_char(*str++);
}

// ================================================================
// ВІДОБРАЖЕННЯ ДАНИХ НА ЕКРАНІ + ЛОГУВАННЯ
// ================================================================

static void display_update(const rtc_time_t *t, const bme280_data_t *b) {
    char time_str[16];
    char date_str[24];
    char th_str[20];  
    char pres_str[16];

    snprintf(time_str, sizeof(time_str), "%02d:%02d:%02d",
             t->hour, t->min, t->sec);

    snprintf(date_str, sizeof(date_str), "%s %02d.%02d.20%02d",
             days[t->day - 1], t->date, t->month, t->year);

    snprintf(th_str,   sizeof(th_str),   "T:%d RH:%d",
             (int)b->temperature, (int)b->humidity);

    snprintf(pres_str, sizeof(pres_str), "P:%d",
             (int)b->pressure);

    oled_set_cursor(30, 2); oled_print_str(time_str);
    oled_set_cursor(10, 4); oled_print_str(date_str);
    oled_set_cursor(0,  6); oled_print_str(th_str);
    oled_set_cursor(0,  7); oled_print_str(pres_str);

    ESP_LOGI(TAG, "Час: %s  Дата: %s  T:%.1f C  RH:%.1f%%  P:%.1f hPa",
             time_str, date_str,
             b->temperature, b->humidity, b->pressure);
}

// ================================================================
// FREERTOS ЗАДАЧА: BME280 (окремий потік зчитування сенсора)
// ================================================================

static void bme280_task(void *pvParameters) {
    ESP_LOGI(TAG, "bme280_task: старт (ядро %d, prio %d)",
             xPortGetCoreID(), uxTaskPriorityGet(NULL));

    bme280_data_t local = {0};

    while (1) {

        bme280_read_raw(&local);

        if (xSemaphoreTake(bme_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            bme_shared = local; 
            xSemaphoreGive(bme_mutex);
        } else {
            ESP_LOGW(TAG, "bme280_task: mutex timeout, пропускаємо запис");
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    vTaskDelete(NULL); 
}

// ================================================================
// FREERTOS ЗАДАЧА: ГОДИННИК + ДИСПЛЕЙ
// ================================================================

static void clock_task(void *pvParameters) {
    ESP_LOGI(TAG, "clock_task: старт (ядро %d, prio %d)",
             xPortGetCoreID(), uxTaskPriorityGet(NULL));

    rtc_time_t    rtc  = {0};
    bme280_data_t bme  = {0}; 

    while (1) {
       
        rtc_read_time(&rtc);

        if (xSemaphoreTake(bme_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            bme = bme_shared;
            xSemaphoreGive(bme_mutex);
        }

        display_update(&rtc, &bme);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    vTaskDelete(NULL);
}

// ================================================================
// ТОЧКА ВХОДУ
// ================================================================

void app_main(void) {
    ESP_LOGI(TAG, "=== Старт ===");

    i2c_init();
    spi_bus_init();
    oled_init();
    oled_clear();
    bme280_init();

    if (rtc_needs_init()) {
        ESP_LOGI(TAG, "RTC порожній — встановлюємо час компіляції");
        rtc_set_from_compile_time();
    } else {
        ESP_LOGI(TAG, "RTC вже налаштований — пропускаємо");
    }

    bme_mutex = xSemaphoreCreateMutex();
    if (bme_mutex == NULL) {
        ESP_LOGE(TAG, "Критична помилка: не вдалось створити mutex!");
        return;
    }

    BaseType_t res;
    res = xTaskCreate(bme280_task, "bme280_task", 4096, NULL, 5, NULL);
    if (res != pdPASS) {
        ESP_LOGE(TAG, "Не вдалось створити bme280_task!");
        return;
    }

    res = xTaskCreate(clock_task, "clock_task", 4096, NULL, 4, NULL);
    if (res != pdPASS) {
        ESP_LOGE(TAG, "Не вдалось створити clock_task!");
        return;
    }

    ESP_LOGI(TAG, "Задачі запущено. app_main завершується нормально.");
}