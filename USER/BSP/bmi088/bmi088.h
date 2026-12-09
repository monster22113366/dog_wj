#ifndef BMI088_H
#define BMI088_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { BMI088_ACCEL, BMI088_GYRO, BMI088_SENSOR_COUNT } bmi088_sensor_t;
typedef enum {
    BMI088_OFF, BMI088_IDENTIFICATION, BMI088_SELF_TEST, BMI088_CONFIGURATION,
    BMI088_RUNNING, BMI088_DMA_LOCKED
} bmi088_status_t;

typedef struct {
    float value[3], temperature;
    uint32_t cycles, ms, sequence;
    bmi088_sensor_t sensor;
    bool saturated;
} bmi088_sample_t;

typedef struct {
    uint32_t drdy[2], lost[2], spi_error, timeouts;
    bmi088_status_t status;
} bmi088_stats_t;

/* One thread initializes, consumes samples and owns SPI2. */
bool bmi088_start(void (*delay_ms)(uint32_t), void (*notify)(void));
bool bmi088_poll(bmi088_sample_t *out);
bmi088_stats_t bmi088_stats(void);
#endif
