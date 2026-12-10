#ifndef BMI088_H
#define BMI088_H

#include "bmi088_sample.h"
#include "spi.h"

typedef struct {
    uint32_t cycles, ms, seq;
} bmi088_drdy_t;

typedef struct {
    SPI_HandleTypeDef *spi;
    uint16_t cs[BMI088_SENSOR_COUNT], interrupt[BMI088_SENSOR_COUNT];
    uint8_t *tx, *rx;
} bmi088_config_t;

typedef struct bmi088 bmi088_t;
typedef struct {
    bool (*start)(bmi088_t *self, void (*delay_ms)(uint32_t), void (*notify)(void));
    bool (*poll)(bmi088_t *self, bmi088_sample_t *out);
    bmi088_stats_t (*stats)(const bmi088_t *self);
} bmi088_ops_t;

struct bmi088 {
    const bmi088_ops_t *ops;
    const bmi088_config_t *config;
    volatile bmi088_drdy_t drdy[BMI088_SENSOR_COUNT];
    uint32_t consumed[BMI088_SENSOR_COUNT], started, cycles_per_ms;
    bmi088_drdy_t active_edge;
    bmi088_sensor_t active_sensor;
    bmi088_stats_t stats;
    volatile uint32_t completed;
    volatile uint8_t dma_event, state;
    void (*notify_owner)(void);
    void (*sleep_ms)(uint32_t);
};

/* 装配阶段注册。同一采集线程启动传感器、轮询样本并拥有 SPI2。 */
void bmi088_register(void);
bool bmi088_start(void (*delay_ms)(uint32_t), void (*notify)(void));
bool bmi088_poll(bmi088_sample_t *out);
bmi088_stats_t bmi088_stats(void);

#endif
