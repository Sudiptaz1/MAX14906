// MAX14906 ESP-IDF Driver (skeleton)
// NOTE: Fill in register addresses/bitfields and CRC polynomial from the official datasheet.
// This skeleton gives you a production-ready structure, SPI plumbing, error handling,
// and a validation strategy with Unity tests and a logic-analyzer checklist.

#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "MAX14906";

// ======== BEGIN: Datasheet-dependent definitions (TODO: fill) ========
// SPI mode & frame
#define MAX14906_SPI_MODE            SPI_MODE0   // TODO: verify (datasheet)
#define MAX14906_SPI_BITS_PER_WORD   8           // Most parts are 8-bit reg accesses
#define MAX14906_SPI_MAX_HZ          (10000000)  // 10 MHz typical; check datasheet

// Register map (placeholder addresses — replace with real ones)
#define MAX14906_REG_GLOB_CFG        0x00  // Global configuration
#define MAX14906_REG_DO_EN           0x01  // DO channel enable/mode
#define MAX14906_REG_DO_SET          0x02  // DO set/clear
#define MAX14906_REG_DI_READ         0x03  // DI readback
#define MAX14906_REG_FAULT1          0x04  // Fault/status bank 1
#define MAX14906_REG_FAULT2          0x05  // Fault/status bank 2
#define MAX14906_REG_CLR_FAULT       0x06  // Clear faults
#define MAX14906_REG_ID              0x7F  // Device ID (if available)

// Bitfields (examples — replace with correct bits)
#define MAX14906_GLOB_CFG_RST        (1<<7)
#define MAX14906_GLOB_CFG_DI_FILT_EN (1<<3)

// If device uses CRC, define here
#define MAX14906_USE_CRC             0      // set to 1 and fill function if required
// ======== END: Datasheet-dependent definitions ========

// Driver error codes
#define MAX14906_OK          ESP_OK
#define MAX14906_ERR_PARAM   ESP_ERR_INVALID_ARG
#define MAX14906_ERR_IO      ESP_FAIL

// Driver handle
typedef struct {
    spi_device_handle_t spi;
    gpio_num_t          pin_rst;   // optional reset pin
    bool                use_crc;
} max14906_t;

// ======== Low-level helpers ========
static esp_err_t max14906_spi_txrx(max14906_t *dev, const uint8_t *tx, uint8_t *rx, size_t n)
{
    if (!dev || !dev->spi || (!tx && !rx) || n==0) return MAX14906_ERR_PARAM;
    spi_transaction_t t = {0};
    t.length = n * 8;     // bits
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    return spi_device_transmit(dev->spi, &t);
}

static inline uint8_t max14906_crc8(uint8_t seed, uint8_t data)
{
#if MAX14906_USE_CRC
    // TODO: replace with polynomial from datasheet and optional init value
    // Example placeholder poly x^8 + x^2 + x + 1 (0x07)
    uint8_t crc = seed;
    crc ^= data;
    for (int i=0;i<8;i++) crc = (crc & 0x80) ? (crc<<1) ^ 0x07 : (crc<<1);
    return crc;
#else
    (void)seed; (void)data; return 0;
#endif
}

// Generic reg write/read (8-bit addr, 8-bit data). Adapt if the part requires command framing.
static esp_err_t max14906_write_reg(max14906_t *dev, uint8_t reg, uint8_t val)
{
    uint8_t frame[3];
    size_t n = 2; // addr + data
    frame[0] = reg & 0x7F;  // write op — verify MSB meaning
    frame[1] = val;
#if MAX14906_USE_CRC
    frame[2] = max14906_crc8(0, frame[0]);
    frame[2] = max14906_crc8(frame[2], frame[1]);
    n = 3;
#endif
    return max14906_spi_txrx(dev, frame, NULL, n);
}

static esp_err_t max14906_read_reg(max14906_t *dev, uint8_t reg, uint8_t *out)
{
    if (!out) return MAX14906_ERR_PARAM;
    uint8_t tx[3] = {0};
    uint8_t rx[3] = {0};
    size_t n = 2;
    tx[0] = reg | 0x80;   // read op — verify MSB meaning
    tx[1] = 0x00;
#if MAX14906_USE_CRC
    tx[2] = max14906_crc8(0, tx[0]);
    tx[2] = max14906_crc8(tx[2], tx[1]);
    n = 3;
#endif
    ESP_RETURN_ON_ERROR(max14906_spi_txrx(dev, tx, rx, n), TAG, "SPI xfer failed");
    *out = rx[1];         // verify position if device returns echo/CRC
    return MAX14906_OK;
}

// ======== Public API ========

esp_err_t max14906_install_spi(spi_host_device_t host, gpio_num_t cs, int clock_hz, max14906_t *out, gpio_num_t rst_pin)
{
    if (!out) return MAX14906_ERR_PARAM;
    memset(out, 0, sizeof(*out));

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = clock_hz>0 ? clock_hz : MAX14906_SPI_MAX_HZ,
        .mode = MAX14906_SPI_MODE,
        .spics_io_num = cs,
        .queue_size = 4,
        .flags = SPI_DEVICE_HALFDUPLEX, // change if full-duplex required
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(host, &devcfg, &out->spi), TAG, "add_device failed");
    out->pin_rst = rst_pin;
    out->use_crc = MAX14906_USE_CRC;

    if (rst_pin >= 0) {
        gpio_config_t io = {
            .pin_bit_mask = 1ULL << rst_pin,
            .mode = GPIO_MODE_OUTPUT,
            .pull_down_en = 0,
            .pull_up_en = 1,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "rst cfg fail");
        gpio_set_level(rst_pin, 1);
    }

    return MAX14906_OK;
}

esp_err_t max14906_reset(max14906_t *dev)
{
    if (!dev) return MAX14906_ERR_PARAM;
    if (dev->pin_rst >= 0) {
        gpio_set_level(dev->pin_rst, 0);
        vTaskDelay(pdMS_TO_TICKS(2));
        gpio_set_level(dev->pin_rst, 1);
        vTaskDelay(pdMS_TO_TICKS(5));
        return MAX14906_OK;
    }
    // Soft reset via register if supported
    uint8_t v=0;
    ESP_RETURN_ON_ERROR(max14906_read_reg(dev, MAX14906_REG_GLOB_CFG, &v), TAG, "read cfg fail");
    v |= MAX14906_GLOB_CFG_RST;
    return max14906_write_reg(dev, MAX14906_REG_GLOB_CFG, v);
}

esp_err_t max14906_config_defaults(max14906_t *dev)
{
    // Example: enable DI filter, set safe DO state
    uint8_t v=0;
    ESP_RETURN_ON_ERROR(max14906_read_reg(dev, MAX14906_REG_GLOB_CFG, &v), TAG, "read cfg fail");
    v |= MAX14906_GLOB_CFG_DI_FILT_EN; // TODO: adjust
    ESP_RETURN_ON_ERROR(max14906_write_reg(dev, MAX14906_REG_GLOB_CFG, v), TAG, "write cfg fail");

    // TODO: configure channel modes in MAX14906_REG_DO_EN
    return MAX14906_OK;
}

esp_err_t max14906_do_set(max14906_t *dev, uint8_t mask_on, uint8_t mask_off)
{
    // Example: write to SET then CLEAR registers if the device uses split regs
    // Here we assume a single register where 1=on, 0=off
    uint8_t val=0;
    ESP_RETURN_ON_ERROR(max14906_read_reg(dev, MAX14906_REG_DO_SET, &val), TAG, "read DO");
    val |= mask_on;
    val &= ~mask_off;
    return max14906_write_reg(dev, MAX14906_REG_DO_SET, val);
}

esp_err_t max14906_di_read(max14906_t *dev, uint8_t *val)
{
    return max14906_read_reg(dev, MAX14906_REG_DI_READ, val);
}

esp_err_t max14906_get_faults(max14906_t *dev, uint16_t *faults)
{
    uint8_t f1=0,f2=0;
    ESP_RETURN_ON_ERROR(max14906_read_reg(dev, MAX14906_REG_FAULT1, &f1), TAG, "fault1");
    ESP_RETURN_ON_ERROR(max14906_read_reg(dev, MAX14906_REG_FAULT2, &f2), TAG, "fault2");
    if (faults) *faults = ((uint16_t)f2<<8) | f1;
    return MAX14906_OK;
}

esp_err_t max14906_clear_faults(max14906_t *dev)
{
    return max14906_write_reg(dev, MAX14906_REG_CLR_FAULT, 0xFF); // write-1-to-clear pattern — verify
}

// ======== Example usage (app_main snippet) ========
/*
#include "driver/spi_master.h"
#include "esp_system.h"

max14906_t io;

void app_main(void)
{
    // 1) Init SPI bus
    spi_bus_config_t buscfg = {
        .mosi_io_num = GPIO_NUM_23,
        .miso_io_num = GPIO_NUM_19,
        .sclk_io_num = GPIO_NUM_18,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 0,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    // 2) Install device
    ESP_ERROR_CHECK(max14906_install_spi(SPI2_HOST, GPIO_NUM_5, 4000000, &io, GPIO_NUM_4));

    // 3) Reset & configure
    ESP_ERROR_CHECK(max14906_reset(&io));
    ESP_ERROR_CHECK(max14906_config_defaults(&io));

    // 4) Toggle DO0
    ESP_ERROR_CHECK(max14906_do_set(&io, 0x01, 0x00));
    vTaskDelay(pdMS_TO_TICKS(500));
    ESP_ERROR_CHECK(max14906_do_set(&io, 0x00, 0x01));

    // 5) Read DI
    uint8_t di=0; ESP_ERROR_CHECK(max14906_di_read(&io, &di));
    ESP_LOGI(TAG, "DI=0x%02X", di);

    // 6) Faults
    uint16_t fl=0; ESP_ERROR_CHECK(max14906_get_faults(&io, &fl));
    ESP_LOGI(TAG, "Faults=0x%04X", fl);
}
*/

// ======== Validation Plan (brief) ========
/*
1) Build-time checks
   - Add Unity tests that validate frame packing and (if used) CRC against datasheet examples.

2) Bring-up
   - Verify SPI mode/frequency with logic analyzer: CS, CLK, MOSI, MISO; check that read ID (0x7F) returns expected value.

3) Functional
   - Configure a channel as DO. Toggle at 1 Hz; scope the output pin and verify ON-resistance / voltage drop within spec.
   - Load tests: 100 mA/500 mA resistive load; read fault/status (overcurrent, thermal) while sweeping.
   - DI mode: feed 24 V through recommended resistor/threshold network; confirm input state and debounce timing.

4) Robustness
   - Brown-out: slowly ramp supply down; confirm fault bits and that outputs go to safe state.
   - EMI: fast edges on load; confirm SPI comms recovery and sticky-fault clearing.

5) Software
   - Unit tests for: do_set(), di_read(), get_faults(), clear_faults(), reset().
   - Add CI job to compile on ESP-IDF v5.x.
*/
