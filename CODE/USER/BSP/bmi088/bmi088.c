#include "bmi088.h"

#include "dwt.h"

#include <string.h>

enum { ACC_ID=0x1e, GYRO_ID=0x0f, WHO_AM_I=0, ACC_DATA=0x12, GYRO_DATA=2 };
enum { IDLE, TRANSFER, ABORTING };
enum { DMA_DONE=1, DMA_ERROR, DMA_ABORTED };

_Alignas(32) static uint8_t bmi088_tx[32] __attribute__((section(".dma_buffer.bmi088")));
_Alignas(32) static uint8_t bmi088_rx[32] __attribute__((section(".dma_buffer.bmi088")));

static const bmi088_config_t bmi088_config = {
    .spi = &hspi2,
    .cs = { [BMI088_ACCEL] = BMI088_ACCEL__SPI_CS_Pin, [BMI088_GYRO] = BMI088_GYRO__SPI_CS_Pin },
    .interrupt = { [BMI088_ACCEL] = BMI088_ACCEL__INTERRUPT_Pin, [BMI088_GYRO] = BMI088_GYRO__INTERRUPT_Pin },
    .tx = bmi088_tx,
    .rx = bmi088_rx,
};

static bmi088_t bmi088 = { .config = &bmi088_config };

static void select(bmi088_t *self, bmi088_sensor_t sensor, bool active)
{
    HAL_GPIO_WritePin(GPIOC, self->config->cs[sensor], active ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static bool reg_read(bmi088_t *self, bmi088_sensor_t s, uint8_t reg, uint8_t *out, uint8_t count)
{
    uint8_t tx[8] = {reg | 0x80U}, rx[8];
    unsigned offset = s == BMI088_ACCEL ? 2U : 1U;
    select(self, s, true);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(self->config->spi, tx, rx, count + offset, 3);
    select(self, s, false);
    if (result != HAL_OK) return false;
    memcpy(out, rx + offset, count);
    return true;
}

static bool reg_write(bmi088_t *self, bmi088_sensor_t s, uint8_t reg, uint8_t v)
{
    const uint8_t tx[2] = {reg, v};
    select(self, s, true);
    HAL_StatusTypeDef result = HAL_SPI_Transmit(self->config->spi, tx, sizeof(tx), 3);
    select(self, s, false);
    self->sleep_ms(2); /* 同时满足加速度计休眠时的写入等待。 */
    return result == HAL_OK;
}

static bool configure(bmi088_t *self, bmi088_sensor_t s, uint8_t reg, uint8_t value, uint8_t mask)
{
    uint8_t readback;
    return reg_write(self, s, reg, value) && reg_read(self, s, reg, &readback, 1) &&
           (readback & mask) == (value & mask);
}

static int32_t signed16(const uint8_t *bytes)
{
    uint32_t value = bytes[0] | ((uint32_t)bytes[1] << 8);
    return value < 32768U ? (int32_t)value : (int32_t)value - 65536;
}

static bool identify(bmi088_t *self)
{
    uint8_t id;
    /* 首次访问后的 CSB1 上升沿使加速度计由 I2C 切换至 SPI。 */
    return reg_read(self, BMI088_ACCEL, WHO_AM_I, &id, 1) &&
           reg_read(self, BMI088_ACCEL, WHO_AM_I, &id, 1) && id == ACC_ID &&
           reg_read(self, BMI088_GYRO, WHO_AM_I, &id, 1) && id == GYRO_ID;
}

static bool accel_on(bmi088_t *self)
{
    if (!configure(self, BMI088_ACCEL, 0x7c, 0x00, 0x03) ||
        !configure(self, BMI088_ACCEL, 0x7d, 0x04, 0x04)) return false;
    self->sleep_ms(50);
    return true;
}

static bool self_test(bmi088_t *self)
{
    uint8_t pos[6], neg[6], gyro_result;
    if (!accel_on(self) || !configure(self, BMI088_ACCEL, 0x40, 0xac, 0xff) ||
        !configure(self, BMI088_ACCEL, 0x41, 0x03, 0x03) ||
        !reg_write(self, BMI088_ACCEL, 0x6d, 0x0d)) return false;
    self->sleep_ms(50);
    bool ok = reg_read(self, BMI088_ACCEL, ACC_DATA, pos, 6) &&
              reg_write(self, BMI088_ACCEL, 0x6d, 0x09);
    self->sleep_ms(50);
    ok = ok && reg_read(self, BMI088_ACCEL, ACC_DATA, neg, 6);
    bool released = reg_write(self, BMI088_ACCEL, 0x6d, 0x00);
    if (!ok || !released) return false;
    for (unsigned i=0; i<3; ++i) {
        int32_t delta = signed16(pos+2*i) - signed16(neg+2*i);
        if (delta * 24 < (i == 2 ? 16384 : 32768)) return false;
    }
    if (!reg_write(self, BMI088_GYRO, 0x3c, 1)) return false;
    for (unsigned i=0; i<10; ++i) {
        if (!reg_read(self, BMI088_GYRO, 0x3c, &gyro_result, 1)) return false;
        if (gyro_result & 2U) return (gyro_result & 4U) == 0U;
        self->sleep_ms(5);
    }
    return false;
}

static bool sensor_start(bmi088_t *self, void (*delay_ms)(uint32_t), void (*notify)(void))
{
    if (!delay_ms || !notify) return false;
    self->sleep_ms = delay_ms;
    self->cycles_per_ms = SystemCoreClock / 1000U;
    select(self, BMI088_ACCEL, false);
    select(self, BMI088_GYRO, false);
    HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC2, SYSCFG_SWITCH_PC2_CLOSE);
    self->sleep_ms(50);
    self->stats.status = BMI088_IDENTIFICATION;
    if (!identify(self)) return false;
    self->stats.status = BMI088_SELF_TEST;
    if (!self_test(self)) return false;
    self->stats.status = BMI088_CONFIGURATION;
    if (!reg_write(self, BMI088_ACCEL, 0x7e, 0xb6) ||
        !reg_write(self, BMI088_GYRO, 0x14, 0xb6)) return false;
    self->sleep_ms(50);
    if (!identify(self) || !accel_on(self) ||
        !configure(self, BMI088_ACCEL, 0x40, 0xab, 0xff) || /* 800 Hz，正常带宽 */
        !configure(self, BMI088_ACCEL, 0x41, 0x01, 0x03) || /* ±6 g */
        !configure(self, BMI088_ACCEL, 0x53, 0x0a, 0x1e) || /* INT1 推挽输出，高有效 */
        !configure(self, BMI088_GYRO, 0x0f, 0x01, 0x07) || /* ±1000 deg/s */
        !configure(self, BMI088_GYRO, 0x10, 0x82, 0x0f) || /* 采样 1 kHz，带宽 116 Hz */
        !configure(self, BMI088_GYRO, 0x16, 0x01, 0x03) ||
        !configure(self, BMI088_GYRO, 0x18, 0x01, 0x81)) return false;
    uint8_t error;
    if (!reg_read(self, BMI088_ACCEL, 0x02, &error, 1) || (error & 0x1dU)) return false;
    /* 启用数据就绪源时即可记录边沿。 */
    self->notify_owner = notify;
    if (!configure(self, BMI088_ACCEL, 0x58, 0x04, 0x44) ||
        !configure(self, BMI088_GYRO, 0x15, 0x80, 0x80)) {
        self->notify_owner = NULL;
        return false;
    }
    self->stats.status = BMI088_RUNNING;
    return true;
}

static void start_dma(bmi088_t *self, bmi088_sensor_t sensor, bmi088_drdy_t edge)
{
    uint8_t size = sensor == BMI088_ACCEL ? 20 : 7;
    self->config->tx[0] = 0x80U | (sensor == BMI088_ACCEL ? ACC_DATA : GYRO_DATA);
    self->active_edge = edge;
    self->active_sensor = sensor;
    self->dma_event = 0;
    self->started = dwt_get_cycles();
    self->state = TRANSFER;
    select(self, sensor, true);
    __DMB();
    if (HAL_SPI_TransmitReceive_DMA(self->config->spi, self->config->tx, self->config->rx, size) != HAL_OK) {
        self->dma_event = DMA_ERROR;
        self->notify_owner();
    }
}

static void decode(bmi088_t *self, bmi088_sample_t *out)
{
    const uint8_t *data = self->config->rx + (self->active_sensor == BMI088_ACCEL ? 2 : 1);
    float scale = self->active_sensor == BMI088_ACCEL ? 6.0f * 9.80665f / 32768.0f :
                                                  1000.0f * .01745329252f / 32768.0f;
    *out = (bmi088_sample_t){ .cycles=self->active_edge.cycles, .ms=self->active_edge.ms,
                             .sequence=self->active_edge.seq, .sensor=self->active_sensor };
    for (unsigned i=0; i<3; ++i) {
        int32_t counts=signed16(data+2*i);
        out->value[i]=counts*scale;
        out->saturated |= counts<=-32767 || counts==32767;
    }
    if (self->active_sensor == BMI088_ACCEL) {
        int32_t raw = (int32_t)data[16]*8 + (data[17] >> 5);
        if (raw >= 1024) raw -= 2048;
        out->temperature = 23.0f + raw * .125f;
    }
}

static bool sensor_poll(bmi088_t *self, bmi088_sample_t *out)
{
    if (self->stats.status != BMI088_RUNNING) return false;
    bool have_sample = false;
    if (self->state == TRANSFER) {
        uint32_t level = __get_PRIMASK();
        __disable_irq();
        uint8_t event = self->dma_event;
        uint32_t elapsed = (event == DMA_DONE ? self->completed : dwt_get_cycles()) - self->started;
        bool late = elapsed >= self->cycles_per_ms * 2U;
        bool abort = event == DMA_ERROR || (event == 0 && late);
        if (event == DMA_DONE) {
            self->state = IDLE;
        } else if (abort) {
            self->dma_event = 0;
            self->state = ABORTING;
            self->started = dwt_get_cycles();
        }
        __set_PRIMASK(level);

        if (event == DMA_DONE) {
            __DMB();
            if (late) {
                ++self->stats.timeouts;
                ++self->stats.lost[self->active_sensor];
            } else if (self->drdy[self->active_sensor].seq == self->active_edge.seq) {
                decode(self, out);
                have_sample = true;
            } else {
                ++self->stats.lost[self->active_sensor]; /* 读取期间可能已有新采样。 */
            }
        } else if (abort) {
            if (event == DMA_ERROR) ++self->stats.spi_error;
            else ++self->stats.timeouts;
            ++self->stats.lost[self->active_sensor];
            select(self, self->active_sensor, false);
            if (HAL_SPI_Abort_IT(self->config->spi) != HAL_OK) self->stats.status = BMI088_DMA_LOCKED;
        }
    }
    if (self->state == ABORTING) {
        if (self->dma_event == DMA_ABORTED && HAL_SPI_GetState(self->config->spi) == HAL_SPI_STATE_READY &&
            HAL_DMA_GetState(self->config->spi->hdmarx) == HAL_DMA_STATE_READY &&
            HAL_DMA_GetState(self->config->spi->hdmatx) == HAL_DMA_STATE_READY) {
            self->state = IDLE;
        } else if (dwt_elapsed_cycles(self->started) >= self->cycles_per_ms * 5U) {
            self->stats.status = BMI088_DMA_LOCKED;
        }
    }
    if (self->state != IDLE || self->stats.status != BMI088_RUNNING) return have_sample;

    uint32_t level = __get_PRIMASK();
    __disable_irq();
    bmi088_drdy_t edge[2] = {self->drdy[0], self->drdy[1]};
    __set_PRIMASK(level);
    bool accel = edge[BMI088_ACCEL].seq != self->consumed[BMI088_ACCEL];
    bool gyro = edge[BMI088_GYRO].seq != self->consumed[BMI088_GYRO];
    if (accel || gyro) {
        bmi088_sensor_t s = gyro && (!accel ||
            (edge[BMI088_ACCEL].cycles - edge[BMI088_GYRO].cycles) < 0x80000000U) ? BMI088_GYRO : BMI088_ACCEL;
        self->stats.lost[s] += edge[s].seq - self->consumed[s] - 1U;
        self->consumed[s] = edge[s].seq;
        if (dwt_elapsed_cycles(edge[s].cycles) < self->cycles_per_ms) {
            start_dma(self, s, edge[s]);
        } else {
            ++self->stats.lost[s];
            self->notify_owner(); /* 另一传感器可能有更近的边沿。 */
        }
    }
    return have_sample;
}

static bmi088_stats_t sensor_stats(const bmi088_t *self)
{
    bmi088_stats_t result = self->stats;
    for (unsigned i=0; i<2; ++i) result.drdy[i] = self->drdy[i].seq;
    return result;
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    bmi088_t *self = &bmi088;
    if (self->notify_owner == NULL) return;
    bmi088_sensor_t sensor;
    if (pin == self->config->interrupt[BMI088_ACCEL]) sensor = BMI088_ACCEL;
    else if (pin == self->config->interrupt[BMI088_GYRO]) sensor = BMI088_GYRO;
    else return;
    self->drdy[sensor].cycles = dwt_get_cycles();
    self->drdy[sensor].ms = HAL_GetTick();
    ++self->drdy[sensor].seq;
    self->notify_owner();
}

static void complete(bmi088_t *self, SPI_HandleTypeDef *spi, uint8_t event)
{
    if (spi != self->config->spi || self->dma_event != 0U ||
        self->state != (event == DMA_ABORTED ? ABORTING : TRANSFER)) return;
    /* HAL 在 SPI EOT 的中断完成回调中确认整个 DMA 事务结束。 */
    if (event == DMA_DONE) self->completed = dwt_get_cycles();
    select(self, self->active_sensor, false);
    self->dma_event = event;
    self->notify_owner();
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spi) { complete(&bmi088, spi, DMA_DONE); }
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi) { complete(&bmi088, spi, DMA_ERROR); }
void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *spi) { complete(&bmi088, spi, DMA_ABORTED); }

static const bmi088_ops_t bmi088_ops = {
    .start = sensor_start,
    .poll = sensor_poll,
    .stats = sensor_stats,
};

void bmi088_register(void)
{
    bmi088.ops = &bmi088_ops;
}

bool bmi088_start(void (*delay_ms)(uint32_t), void (*notify)(void))
{
    return bmi088.ops->start(&bmi088, delay_ms, notify);
}

bool bmi088_poll(bmi088_sample_t *out)
{
    return bmi088.ops->poll(&bmi088, out);
}

bmi088_stats_t bmi088_stats(void)
{
    return bmi088.ops->stats(&bmi088);
}
