#include "MLX90640_I2C_Driver.h"
#include "pin_config.h"
#include "pio_i2c.h"
#include "i2c.pio.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/timer.h"
#include <stdbool.h>
#include <stddef.h>

_Static_assert(PIN_MLX_SCL == PIN_MLX_SDA + 1,
               "stock i2c.pio requires PIN_MLX_SCL == PIN_MLX_SDA + 1");

#define MLX_I2C_ICOUNT_LSB 10u
#define MLX_I2C_FINAL_LSB  9u
#define MLX_I2C_DATA_LSB   1u
#define MLX_I2C_NAK_LSB    0u
#define MLX_I2C_TIMEOUT_US 50000u
#define MLX_DMA_TIMEOUT_US 500000u

static uint32_t tx_cmd_read_ack = ((uint32_t)(0xFFu << MLX_I2C_DATA_LSB)) << 16;

static PIO mlx_pio = NULL;
static uint mlx_sm = 0;
static uint mlx_offset = 0;
static int mlx_freq_arg = 400;
static int dma_tx_chan = -1;
static int dma_rx_chan = -1;
static dma_channel_config dma_tx_cfg;
static dma_channel_config dma_rx_cfg;
static bool mlx_initialized = false;

static void i2c_rx_enable(PIO pio, uint sm, bool en) {
    if (en) {
        hw_set_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
    } else {
        hw_clear_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
    }
}

static void i2c_set_push_thresh(PIO pio, uint sm, uint thresh) {
    hw_write_masked(
        &pio->sm[sm].shiftctrl,
        (thresh << PIO_SM0_SHIFTCTRL_PUSH_THRESH_LSB) & PIO_SM0_SHIFTCTRL_PUSH_THRESH_BITS,
        PIO_SM0_SHIFTCTRL_PUSH_THRESH_BITS
    );
}

static bool i2c_put_with_timeout(PIO pio, uint sm, uint16_t data, uint32_t timeout_us) {
    uint32_t start = time_us_32();
    while (pio_sm_is_tx_fifo_full(pio, sm)) {
        if (pio_i2c_check_error(pio, sm) || (time_us_32() - start) > timeout_us) {
            return false;
        }
        tight_loop_contents();
    }
    if (pio_i2c_check_error(pio, sm)) {
        return false;
    }
    pio_sm_put(pio, sm, ((uint32_t)data) << 16);
    return true;
}

static bool i2c_start_timeout(PIO pio, uint sm, uint32_t timeout_us) {
    return i2c_put_with_timeout(pio, sm, 2u << MLX_I2C_ICOUNT_LSB, timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD0], timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD0], timeout_us) &&
           i2c_put_with_timeout(pio, sm, pio_encode_mov(pio_isr, pio_null), timeout_us);
}

static bool i2c_repstart_timeout(PIO pio, uint sm, uint32_t timeout_us) {
    return i2c_put_with_timeout(pio, sm, 4u << MLX_I2C_ICOUNT_LSB, timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD1], timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD1], timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD0], timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD0], timeout_us) &&
           i2c_put_with_timeout(pio, sm, pio_encode_mov(pio_isr, pio_null), timeout_us);
}

static bool i2c_stop_timeout(PIO pio, uint sm, uint32_t timeout_us) {
    return i2c_put_with_timeout(pio, sm, 2u << MLX_I2C_ICOUNT_LSB, timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD0], timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD0], timeout_us) &&
           i2c_put_with_timeout(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD1], timeout_us);
}

static bool i2c_wait_idle(PIO pio, uint sm, uint32_t timeout_us) {
    uint32_t start = time_us_32();

    // First wait for queued TX words to drain so a prior stall cannot cause early exit
    while (!pio_sm_is_tx_fifo_empty(pio, sm)) {
        if (pio_i2c_check_error(pio, sm) || (time_us_32() - start) > timeout_us) {
            return false;
        }
        tight_loop_contents();
    }

    uint32_t txstall_mask = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);
    pio->fdebug = txstall_mask;
    while (!(pio->fdebug & txstall_mask)) {
        if (pio_i2c_check_error(pio, sm) || (time_us_32() - start) > timeout_us) {
            return false;
        }
        tight_loop_contents();
    }
    return !pio_i2c_check_error(pio, sm);
}

static bool dma_wait_with_timeout(int chan, uint32_t timeout_us) {
    uint32_t start = time_us_32();
    while (dma_channel_is_busy(chan)) {
        if (pio_i2c_check_error(mlx_pio, mlx_sm) || (time_us_32() - start) > timeout_us) {
            return false;
        }
        tight_loop_contents();
    }
    return true;
}

static void i2c_recover_bus(void) {
    pio_sm_set_enabled(mlx_pio, mlx_sm, false);
    pio_sm_clear_fifos(mlx_pio, mlx_sm);
    pio_interrupt_clear(mlx_pio, mlx_sm);

    // Temporarily switch SDA/SCL to SIO open-drain mode to clear any stuck slave
    gpio_set_oeover(PIN_MLX_SDA, GPIO_OVERRIDE_NORMAL);
    gpio_set_oeover(PIN_MLX_SCL, GPIO_OVERRIDE_NORMAL);
    gpio_init(PIN_MLX_SDA);
    gpio_init(PIN_MLX_SCL);
    gpio_pull_up(PIN_MLX_SDA);
    gpio_pull_up(PIN_MLX_SCL);
    gpio_put(PIN_MLX_SDA, 0);
    gpio_put(PIN_MLX_SCL, 0);
    gpio_set_dir(PIN_MLX_SDA, GPIO_IN);
    gpio_set_dir(PIN_MLX_SCL, GPIO_IN);
    busy_wait_us(5);

    // Clock SCL up to 9 times until the slave releases SDA high
    for (int i = 0; i < 9 && !gpio_get(PIN_MLX_SDA); i++) {
        gpio_set_dir(PIN_MLX_SCL, GPIO_OUT);
        busy_wait_us(5);
        gpio_set_dir(PIN_MLX_SCL, GPIO_IN);
        busy_wait_us(5);
    }

    // Generate a clean STOP condition: SDA low -> SCL high -> SDA high
    gpio_set_dir(PIN_MLX_SDA, GPIO_OUT);
    busy_wait_us(5);
    gpio_set_dir(PIN_MLX_SCL, GPIO_IN);
    busy_wait_us(5);
    gpio_set_dir(PIN_MLX_SDA, GPIO_IN);
    busy_wait_us(5);

    // Hand pins back to PIO and restore configured clock divider
    i2c_program_init(mlx_pio, mlx_sm, mlx_offset, PIN_MLX_SDA, PIN_MLX_SCL);
    MLX90640_I2CFreqSet(mlx_freq_arg);
}

static int i2c_write_bytes(uint8_t slaveAddr, const uint8_t *buf, size_t len) {
    i2c_rx_enable(mlx_pio, mlx_sm, false);
    bool ok = i2c_start_timeout(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US) &&
              i2c_put_with_timeout(mlx_pio, mlx_sm, ((uint16_t)slaveAddr << 2) | (1u << MLX_I2C_NAK_LSB), MLX_I2C_TIMEOUT_US);

    for (size_t i = 0; ok && i < len; i++) {
        uint16_t final_bit = (i + 1u == len) ? (1u << MLX_I2C_FINAL_LSB) : 0u;
        uint16_t cmd = (((uint16_t)buf[i]) << MLX_I2C_DATA_LSB) | final_bit | (1u << MLX_I2C_NAK_LSB);
        ok = i2c_put_with_timeout(mlx_pio, mlx_sm, cmd, MLX_I2C_TIMEOUT_US);
    }

    if (ok) {
        ok = i2c_stop_timeout(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US) &&
             i2c_wait_idle(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US);
    }

    if (!ok) {
        i2c_recover_bus();
        return -MLX90640_I2C_NACK_ERROR;
    }
    return MLX90640_NO_ERROR;
}

void MLX90640_I2CInit(void) {
    if (mlx_initialized) {
        return;
    }

    bool claimed = pio_claim_free_sm_and_add_program_for_gpio_range(
        &i2c_program, &mlx_pio, &mlx_sm, &mlx_offset, PIN_MLX_SDA, 2, true
    );
    hard_assert(claimed);

    i2c_program_init(mlx_pio, mlx_sm, mlx_offset, PIN_MLX_SDA, PIN_MLX_SCL);

    dma_tx_chan = dma_claim_unused_channel(true);
    dma_rx_chan = dma_claim_unused_channel(true);

    dma_tx_cfg = dma_channel_get_default_config(dma_tx_chan);
    channel_config_set_transfer_data_size(&dma_tx_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&dma_tx_cfg, false);
    channel_config_set_write_increment(&dma_tx_cfg, false);
    channel_config_set_dreq(&dma_tx_cfg, pio_get_dreq(mlx_pio, mlx_sm, true));

    dma_rx_cfg = dma_channel_get_default_config(dma_rx_chan);
    channel_config_set_transfer_data_size(&dma_rx_cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&dma_rx_cfg, false);
    channel_config_set_write_increment(&dma_rx_cfg, true);
    channel_config_set_dreq(&dma_rx_cfg, pio_get_dreq(mlx_pio, mlx_sm, false));

    MLX90640_I2CFreqSet(400);
    mlx_initialized = true;
}

void MLX90640_I2CFreqSet(int freq) {
    if (freq <= 0) {
        return;
    }
    mlx_freq_arg = freq;

    float freq_hz = (freq <= 2000) ? ((float)freq * 1000.0f) : (float)freq;
    float div = (float)clock_get_hz(clk_sys) / (32.0f * freq_hz);
    if (div < 1.0f) {
        div = 1.0f;
    }
    pio_sm_set_clkdiv(mlx_pio, mlx_sm, div);
}

int MLX90640_I2CGeneralReset(void) {
    if (!mlx_initialized) {
        return -MLX90640_I2C_NACK_ERROR;
    }
    uint8_t cmd = 0x06;
    return i2c_write_bytes(0x00, &cmd, 1);
}

int MLX90640_I2CWrite(uint8_t slaveAddr, uint16_t writeAddress, uint16_t data) {
    if (!mlx_initialized) {
        return -MLX90640_I2C_NACK_ERROR;
    }

    uint8_t buf[4];
    buf[0] = (uint8_t)(writeAddress >> 8);
    buf[1] = (uint8_t)(writeAddress & 0xFFu);
    buf[2] = (uint8_t)(data >> 8);
    buf[3] = (uint8_t)(data & 0xFFu);

    return i2c_write_bytes(slaveAddr, buf, sizeof(buf));
}

int MLX90640_I2CRead(uint8_t slaveAddr, uint16_t startAddress, uint16_t nMemAddressRead, uint16_t *data) {
    if (!mlx_initialized) {
        return -MLX90640_I2C_NACK_ERROR;
    }
    if (nMemAddressRead == 0) {
        return MLX90640_NO_ERROR;
    }
    if (!data) {
        return -MLX90640_I2C_NACK_ERROR;
    }

    // Phase 1: Send 16-bit big-endian register address (no STOP)
    i2c_rx_enable(mlx_pio, mlx_sm, false);
    bool ok = i2c_start_timeout(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US) &&
              i2c_put_with_timeout(mlx_pio, mlx_sm, ((uint16_t)slaveAddr << 2) | (1u << MLX_I2C_NAK_LSB), MLX_I2C_TIMEOUT_US) &&
              i2c_put_with_timeout(mlx_pio, mlx_sm, (((uint16_t)(startAddress >> 8)) << MLX_I2C_DATA_LSB) | (1u << MLX_I2C_NAK_LSB), MLX_I2C_TIMEOUT_US) &&
              i2c_put_with_timeout(mlx_pio, mlx_sm, (((uint16_t)(startAddress & 0xFFu)) << MLX_I2C_DATA_LSB) | (1u << MLX_I2C_NAK_LSB), MLX_I2C_TIMEOUT_US) &&
              i2c_wait_idle(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US);

    if (!ok) {
        i2c_recover_bus();
        return -MLX90640_I2C_NACK_ERROR;
    }

    // Phase 2a: Repeated START + read address with autopush disabled
    ok = i2c_repstart_timeout(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US) &&
         i2c_put_with_timeout(mlx_pio, mlx_sm, ((uint16_t)slaveAddr << 2) | (1u << MLX_I2C_DATA_LSB) | (1u << MLX_I2C_NAK_LSB), MLX_I2C_TIMEOUT_US) &&
         i2c_wait_idle(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US);

    if (!ok) {
        i2c_recover_bus();
        return -MLX90640_I2C_NACK_ERROR;
    }

    // Drain stale RX words and reset ISR shift counter before enabling 16-bit autopush
    while (!pio_sm_is_rx_fifo_empty(mlx_pio, mlx_sm)) {
        (void)pio_i2c_get(mlx_pio, mlx_sm);
    }
    pio_sm_exec_wait_blocking(mlx_pio, mlx_sm, pio_encode_mov(pio_isr, pio_null));
    i2c_set_push_thresh(mlx_pio, mlx_sm, 16u);
    i2c_rx_enable(mlx_pio, mlx_sm, true);

    // Phase 2b: Start RX DMA (nMemAddressRead 16-bit words) and TX DMA (2*n - 1 ACK bytes)
    uint32_t ack_bytes = ((uint32_t)nMemAddressRead * 2u) - 1u;

    dma_channel_configure(
        dma_rx_chan,
        &dma_rx_cfg,
        data,
        &mlx_pio->rxf[mlx_sm],
        nMemAddressRead,
        true
    );

    dma_channel_configure(
        dma_tx_chan,
        &dma_tx_cfg,
        &mlx_pio->txf[mlx_sm],
        &tx_cmd_read_ack,
        ack_bytes,
        true
    );

    ok = dma_wait_with_timeout(dma_tx_chan, MLX_DMA_TIMEOUT_US);
    if (ok) {
        uint16_t final_cmd = (1u << MLX_I2C_FINAL_LSB) | (0xFFu << MLX_I2C_DATA_LSB) | (1u << MLX_I2C_NAK_LSB);
        ok = i2c_put_with_timeout(mlx_pio, mlx_sm, final_cmd, MLX_I2C_TIMEOUT_US) &&
             i2c_stop_timeout(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US) &&
             dma_wait_with_timeout(dma_rx_chan, MLX_DMA_TIMEOUT_US);
    }

    if (!ok) {
        dma_channel_abort(dma_tx_chan);
        dma_channel_abort(dma_rx_chan);
        i2c_recover_bus();
        return -MLX90640_I2C_NACK_ERROR;
    }

    ok = i2c_wait_idle(mlx_pio, mlx_sm, MLX_I2C_TIMEOUT_US);
    i2c_rx_enable(mlx_pio, mlx_sm, false);
    i2c_set_push_thresh(mlx_pio, mlx_sm, 8u);

    if (!ok) {
        i2c_recover_bus();
        return -MLX90640_I2C_NACK_ERROR;
    }

    return MLX90640_NO_ERROR;
}