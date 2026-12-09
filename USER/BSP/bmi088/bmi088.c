#include "bmi088.h"

#include "dwt.h"
#include "spi.h"

#include <string.h>

enum { ACC_ID=0x1e, GYRO_ID=0x0f, WHO_AM_I=0, ACC_DATA=0x12, GYRO_DATA=2 };
enum { IDLE, TRANSFER, ABORTING };
enum { DMA_DONE=1, DMA_ERROR, DMA_ABORTED };

typedef struct { uint32_t cycles, ms, seq; } drdy_t;
static volatile drdy_t drdy[2];
static uint32_t consumed[2], started, cycles_per_ms;
static drdy_t active_edge;
static bmi088_sensor_t active_sensor;
static bmi088_stats_t stats;
static volatile uint32_t completed;
static volatile uint8_t dma_event;
static volatile uint8_t state;
static void (*notify_owner)(void);
static void (*sleep_ms)(uint32_t);
_Alignas(32) static uint8_t bmi088_tx[32] __attribute__((section(".dma_buffer.bmi088")));
_Alignas(32) static uint8_t bmi088_rx[32] __attribute__((section(".dma_buffer.bmi088")));

static void select(bmi088_sensor_t sensor, bool active)
{
    uint16_t pin = sensor == BMI088_ACCEL ? BMI088_ACCEL__SPI_CS_Pin : BMI088_GYRO__SPI_CS_Pin;
    HAL_GPIO_WritePin(GPIOC, pin, active ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static bool reg_read(bmi088_sensor_t s, uint8_t reg, uint8_t *out, uint8_t count)
{
    uint8_t tx[8] = {reg | 0x80U}, rx[8];
    unsigned offset = s == BMI088_ACCEL ? 2U : 1U;
    select(s, true);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(&hspi2, tx, rx, count + offset, 3);
    select(s, false);
    if (result != HAL_OK) return false;
    memcpy(out, rx + offset, count);
    return true;
}

static bool reg_write(bmi088_sensor_t s, uint8_t reg, uint8_t v)
{
    const uint8_t tx[2] = {reg, v};
    select(s, true);
    HAL_StatusTypeDef result = HAL_SPI_Transmit(&hspi2, tx, sizeof(tx), 3);
    select(s, false);
    sleep_ms(2); /* Also meets the suspended accelerometer write delay. */
    return result == HAL_OK;
}

static bool configure(bmi088_sensor_t s, uint8_t reg, uint8_t value, uint8_t mask)
{
    uint8_t readback;
    return reg_write(s, reg, value) && reg_read(s, reg, &readback, 1) &&
           (readback & mask) == (value & mask);
}

static int32_t signed16(const uint8_t *bytes)
{
    uint32_t value = bytes[0] | ((uint32_t)bytes[1] << 8);
    return value < 32768U ? (int32_t)value : (int32_t)value - 65536;
}

static bool identify(void)
{
    uint8_t id;
    /* CSB1 rising after an initial access switches the accel from I2C to SPI. */
    return reg_read(BMI088_ACCEL, WHO_AM_I, &id, 1) &&
           reg_read(BMI088_ACCEL, WHO_AM_I, &id, 1) && id == ACC_ID &&
           reg_read(BMI088_GYRO, WHO_AM_I, &id, 1) && id == GYRO_ID;
}

static bool accel_on(void)
{
    if (!configure(BMI088_ACCEL, 0x7c, 0x00, 0x03) ||
        !configure(BMI088_ACCEL, 0x7d, 0x04, 0x04)) return false;
    sleep_ms(50);
    return true;
}

static bool self_test(void)
{
    uint8_t pos[6], neg[6], gyro_result;
    if (!accel_on() || !configure(BMI088_ACCEL, 0x40, 0xac, 0xff) ||
        !configure(BMI088_ACCEL, 0x41, 0x03, 0x03) ||
        !reg_write(BMI088_ACCEL, 0x6d, 0x0d)) return false;
    sleep_ms(50);
    bool ok = reg_read(BMI088_ACCEL, ACC_DATA, pos, 6) &&
              reg_write(BMI088_ACCEL, 0x6d, 0x09);
    sleep_ms(50);
    ok = ok && reg_read(BMI088_ACCEL, ACC_DATA, neg, 6);
    bool released = reg_write(BMI088_ACCEL, 0x6d, 0x00);
    if (!ok || !released) return false;
    for (unsigned i=0; i<3; ++i) {
        int32_t delta = signed16(pos+2*i) - signed16(neg+2*i);
        if (delta * 24 < (i == 2 ? 16384 : 32768)) return false;
    }
    if (!reg_write(BMI088_GYRO, 0x3c, 1)) return false;
    for (unsigned i=0; i<10; ++i) {
        if (!reg_read(BMI088_GYRO, 0x3c, &gyro_result, 1)) return false;
        if (gyro_result & 2U) return (gyro_result & 4U) == 0U;
        sleep_ms(5);
    }
    return false;
}

bool bmi088_start(void (*delay_ms)(uint32_t), void (*notify)(void))
{
    sleep_ms = delay_ms;
    cycles_per_ms = SystemCoreClock / 1000U;
    select(BMI088_ACCEL, false);
    select(BMI088_GYRO, false);
    HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC2, SYSCFG_SWITCH_PC2_CLOSE);
    sleep_ms(50);
    stats.status = BMI088_IDENTIFICATION;
    if (!identify()) return false;
    stats.status = BMI088_SELF_TEST;
    if (!self_test()) return false;
    stats.status = BMI088_CONFIGURATION;
    if (!reg_write(BMI088_ACCEL, 0x7e, 0xb6) ||
        !reg_write(BMI088_GYRO, 0x14, 0xb6)) return false;
    sleep_ms(50);
    if (!identify() || !accel_on() ||
        !configure(BMI088_ACCEL, 0x40, 0xab, 0xff) || /* 800 Hz, normal bandwidth */
        !configure(BMI088_ACCEL, 0x41, 0x01, 0x03) || /* ±6 g */
        !configure(BMI088_ACCEL, 0x53, 0x0a, 0x1e) || /* INT1 push-pull active high */
        !configure(BMI088_GYRO, 0x0f, 0x01, 0x07) || /* ±1000 deg/s */
        !configure(BMI088_GYRO, 0x10, 0x82, 0x0f) || /* 1 kHz, 116 Hz */
        !configure(BMI088_GYRO, 0x16, 0x01, 0x03) ||
        !configure(BMI088_GYRO, 0x18, 0x01, 0x81)) return false;
    uint8_t error;
    if (!reg_read(BMI088_ACCEL, 0x02, &error, 1) || (error & 0x1dU)) return false;
    /* Capture edges as soon as the data-ready sources are armed. */
    notify_owner = notify;
    if (!configure(BMI088_ACCEL, 0x58, 0x04, 0x44) ||
        !configure(BMI088_GYRO, 0x15, 0x80, 0x80)) {
        notify_owner = NULL;
        return false;
    }
    stats.status = BMI088_RUNNING;
    return true;
}

static void start_dma(bmi088_sensor_t sensor, drdy_t edge)
{
    uint8_t size = sensor == BMI088_ACCEL ? 20 : 7;
    bmi088_tx[0] = 0x80U | (sensor == BMI088_ACCEL ? ACC_DATA : GYRO_DATA);
    active_edge = edge;
    active_sensor = sensor;
    dma_event = 0;
    started = dwt_get_cycles();
    state = TRANSFER;
    select(sensor, true);
    __DMB();
    if (HAL_SPI_TransmitReceive_DMA(&hspi2, bmi088_tx, bmi088_rx, size) != HAL_OK) {
        dma_event = DMA_ERROR;
        notify_owner();
    }
}

static void decode(bmi088_sample_t *out)
{
    const uint8_t *data = bmi088_rx + (active_sensor == BMI088_ACCEL ? 2 : 1);
    float scale = active_sensor == BMI088_ACCEL ? 6.0f * 9.80665f / 32768.0f :
                                                  1000.0f * .01745329252f / 32768.0f;
    *out = (bmi088_sample_t){ .cycles=active_edge.cycles, .ms=active_edge.ms,
                             .sequence=active_edge.seq, .sensor=active_sensor };
    for (unsigned i=0; i<3; ++i) {
        int32_t counts=signed16(data+2*i);
        out->value[i]=counts*scale;
        out->saturated |= counts<=-32767 || counts==32767;
    }
    if (active_sensor == BMI088_ACCEL) {
        int32_t raw = (int32_t)data[16]*8 + (data[17] >> 5);
        if (raw >= 1024) raw -= 2048;
        out->temperature = 23.0f + raw * .125f;
    }
}

bool bmi088_poll(bmi088_sample_t *out)
{
    if (stats.status != BMI088_RUNNING) return false;
    bool have_sample = false;
    if (state == TRANSFER) {
        uint32_t level = __get_PRIMASK();
        __disable_irq();
        uint8_t event = dma_event;
        uint32_t elapsed = (event == DMA_DONE ? completed : dwt_get_cycles()) - started;
        bool late = elapsed >= cycles_per_ms * 2U;
        bool abort = event == DMA_ERROR || (event == 0 && late);
        if (event == DMA_DONE) {
            state = IDLE;
        } else if (abort) {
            dma_event = 0;
            state = ABORTING;
            started = dwt_get_cycles();
        }
        __set_PRIMASK(level);

        if (event == DMA_DONE) {
            __DMB();
            if (late) {
                ++stats.timeouts;
                ++stats.lost[active_sensor];
            } else if (drdy[active_sensor].seq == active_edge.seq) {
                decode(out);
                have_sample = true;
            } else {
                ++stats.lost[active_sensor]; /* Burst may overlap a new sample. */
            }
        } else if (abort) {
            if (event == DMA_ERROR) ++stats.spi_error;
            else ++stats.timeouts;
            ++stats.lost[active_sensor];
            select(active_sensor, false);
            if (HAL_SPI_Abort_IT(&hspi2) != HAL_OK) stats.status = BMI088_DMA_LOCKED;
        }
    }
    if (state == ABORTING) {
        if (dma_event == DMA_ABORTED && HAL_SPI_GetState(&hspi2) == HAL_SPI_STATE_READY &&
            HAL_DMA_GetState(hspi2.hdmarx) == HAL_DMA_STATE_READY &&
            HAL_DMA_GetState(hspi2.hdmatx) == HAL_DMA_STATE_READY) {
            state = IDLE;
        } else if (dwt_elapsed_cycles(started) >= cycles_per_ms * 5U) {
            stats.status = BMI088_DMA_LOCKED;
        }
    }
    if (state != IDLE || stats.status != BMI088_RUNNING) return have_sample;

    uint32_t level = __get_PRIMASK();
    __disable_irq();
    drdy_t edge[2] = {drdy[0], drdy[1]};
    __set_PRIMASK(level);
    bool accel = edge[BMI088_ACCEL].seq != consumed[BMI088_ACCEL];
    bool gyro = edge[BMI088_GYRO].seq != consumed[BMI088_GYRO];
    if (accel || gyro) {
        bmi088_sensor_t s = gyro && (!accel ||
            (edge[BMI088_ACCEL].cycles - edge[BMI088_GYRO].cycles) < 0x80000000U) ? BMI088_GYRO : BMI088_ACCEL;
        stats.lost[s] += edge[s].seq - consumed[s] - 1U;
        consumed[s] = edge[s].seq;
        if (dwt_elapsed_cycles(edge[s].cycles) < cycles_per_ms) {
            start_dma(s, edge[s]);
        } else {
            ++stats.lost[s];
            notify_owner(); /* Pending sensor may have a more recent edge. */
        }
    }
    return have_sample;
}

bmi088_stats_t bmi088_stats(void)
{
    bmi088_stats_t result = stats;
    for (unsigned i=0; i<2; ++i) result.drdy[i] = drdy[i].seq;
    return result;
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (notify_owner == NULL) return;
    bmi088_sensor_t sensor;
    if (pin == BMI088_ACCEL__INTERRUPT_Pin) sensor = BMI088_ACCEL;
    else if (pin == BMI088_GYRO__INTERRUPT_Pin) sensor = BMI088_GYRO;
    else return;
    drdy[sensor].cycles = dwt_get_cycles();
    drdy[sensor].ms = HAL_GetTick();
    ++drdy[sensor].seq;
    notify_owner();
}

static void complete(SPI_HandleTypeDef *spi, uint8_t event)
{
    if (spi != &hspi2 || dma_event != 0U ||
        state != (event == DMA_ABORTED ? ABORTING : TRANSFER)) return;
    /* HAL 在 SPI EOT 的中断完成回调中确认整个 DMA 事务结束。 */
    if (event == DMA_DONE) completed = dwt_get_cycles();
    select(active_sensor, false);
    dma_event = event;
    notify_owner();
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spi) { complete(spi, DMA_DONE); }
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi) { complete(spi, DMA_ERROR); }
void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *spi) { complete(spi, DMA_ABORTED); }
