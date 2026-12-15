#define main g3_main
#include "g3_attitude_app.c"
#undef main
static void send_sample(attitude_manager_t *m, int type, uint32_t us,
                        uint32_t seq) {
  bmi088_sample_t x = {
      .sensor = type, .cycles = us, .ms = us / 1000, .sequence = seq};
  if (type == BMI088_ACCEL)
    x.value[2] = ESKF_G;
  else
    x.value[2] = .4f;
  process(m, &x, 1000000);
}
int main(void) {
  attitude_manager_t m = {.config = &attitude_config};
  eskf_reset(&m.filter, eskf_default);
  assert(eskf_start(&m.filter, (float[]){0, 0, ESKF_G}, (float[3]){0}));
  m.gyro_cycles = 1000;
  send_sample(&m, BMI088_ACCEL, 1500, UINT32_MAX);
  send_sample(&m, BMI088_ACCEL, 1500, UINT32_MAX);
  assert(m.accel_pending && m.out.accel_samples == 1);
  send_sample(&m, BMI088_GYRO, 2000, 1);
  assert(m.out.updates == 1 && !m.accel_pending);
  eskf_t before = m.filter;
  send_sample(&m, BMI088_ACCEL, 1500, UINT32_MAX);
  assert(!memcmp(&before, &m.filter, sizeof before));
  send_sample(&m, BMI088_GYRO, 3000, 2);
  assert(m.filter.q[3] > before.q[3] && m.out.updates == 1);
  send_sample(&m, BMI088_ACCEL, 2500, 0);
  send_sample(&m, BMI088_ACCEL, 1500, UINT32_MAX);
  send_sample(&m, BMI088_ACCEL, 2500, 1);
  assert(m.out.updates == 2 && m.accel_discarded == 4);
  send_sample(&m, BMI088_GYRO, 9000, 8);
  send_sample(&m, BMI088_ACCEL, 4000, 3);
  send_sample(&m, BMI088_ACCEL, 4000, 3);
  assert(m.out.updates == 2 && m.out.accel_late == 1 && m.accel_discarded == 5);
  send_sample(&m, BMI088_ACCEL, 9000, 6);
  assert(m.out.updates == 3 && m.filter.valid);
  eskf_reset(&m.filter, eskf_default);
  send_sample(&m, BMI088_ACCEL, 9000, 6);
  assert(!m.n_accel && m.accel_discarded == 6);
  m = (attitude_manager_t){.config = &attitude_config};
  m.accel_cycles = UINT32_MAX - 900;
  m.out.accel_ms = UINT32_MAX;
  m.out.accel_samples = 1;
  send_sample(&m, BMI088_ACCEL, 100, 1);
  assert(m.out.accel_samples == 2);
  puts("PASS pending, consumed, gyro propagation, seq/DWT/ms wrap, dropped, "
       "late, reordered, reset");
}
