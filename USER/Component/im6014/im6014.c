#include "im6014.h"

#include <math.h>

#define TWO_PI 6.28318530717958647692
#define TORQUE_SCALE ((double)IM6014_TORQUE_COUNTS_PER_NM)
#define VELOCITY_SCALE (64.0 / TWO_PI)
#define POSITION_SCALE (32768.0 / TWO_PI)

static uint32_t read_le(const uint8_t *bytes, unsigned count)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < count; ++i) {
        value |= (uint32_t)bytes[i] << (8U * i);
    }
    return value;
}

static void write_le(uint8_t *bytes, unsigned count, uint32_t value)
{
    for (unsigned i = 0; i < count; ++i) {
        bytes[i] = (uint8_t)(value >> (8U * i));
    }
}

static int32_t read_signed(const uint8_t *bytes, unsigned count)
{
    uint32_t value = read_le(bytes, count);
    unsigned sign = count * 8U - 1U;
    return (int32_t)((int64_t)value - ((value >> sign) ? (INT64_C(2) << sign) : 0));
}

uint32_t im6014_crc32(const uint8_t *bytes, size_t words)
{
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < words; ++i) {
        crc ^= read_le(bytes + 4U * i, 4);
        for (unsigned bit = 0; bit < 32; ++bit) {
            crc = (crc << 1) ^ ((crc >> 31) ? UINT32_C(0x04c11db7) : 0U);
        }
    }
    return crc;
}

static int32_t quantize(float value, double scale, int32_t minimum, int32_t maximum)
{
    double scaled = value * scale;
    scaled += scaled < 0.0 ? -0.5 : 0.5;
    if (scaled < minimum) {
        return minimum;
    }
    if (scaled > maximum) {
        return maximum;
    }
    return (int32_t)scaled;
}

static bool encode(const im6014_command_t *command, uint8_t frame[IM6014_REQUEST_SIZE],
                   int32_t minimum_torque, int32_t maximum_torque)
{
    if (command->id > IM6014_MAX_ID || (command->mode != IM6014_STOP && command->mode != IM6014_FOC) ||
        !isfinite(command->torque) || !isfinite(command->velocity) || !isfinite(command->position) ||
        !isfinite(command->kp) || !isfinite(command->kd) || command->kp < 0.0f || command->kd < 0.0f) {
        return false;
    }

    frame[0] = 0xfe;
    frame[1] = 0xee;
    frame[2] = command->id | ((uint8_t)command->mode << 4) | (command->watchdog ? 0x80U : 0U);
    frame[3] = 0;
    write_le(frame + 4, 2, (uint32_t)quantize(command->torque, TORQUE_SCALE, minimum_torque, maximum_torque));
    write_le(frame + 6, 2, (uint32_t)quantize(command->velocity, VELOCITY_SCALE, INT16_MIN, INT16_MAX));
    write_le(frame + 8, 4, (uint32_t)quantize(command->position, POSITION_SCALE, INT32_MIN, INT32_MAX));
    write_le(frame + 12, 2, (uint32_t)quantize(command->kp, 12800.0, 0, INT16_MAX));
    write_le(frame + 14, 2, (uint32_t)quantize(command->kd, 51200.0, 0, INT16_MAX));
    write_le(frame + 16, 4, im6014_crc32(frame, 4));
    return true;
}

bool im6014_encode(const im6014_command_t *command, uint8_t frame[IM6014_REQUEST_SIZE])
{
    return encode(command, frame, INT16_MIN, INT16_MAX);
}

im6014_decode_t im6014_decode(const uint8_t *frame, size_t length, uint8_t id,
                             im6014_feedback_t *feedback)
{
    if (length != IM6014_RESPONSE_SIZE) {
        return IM6014_LENGTH;
    }
    if (frame[0] != 0xfc || frame[1] != 0xee) {
        return IM6014_HEADER;
    }
    if (im6014_crc32(frame + 2, 5) != read_le(frame + 22, 4)) {
        return IM6014_CRC;
    }
    if (id > IM6014_MAX_ID || (frame[2] & 0x0fU) != id) {
        return IM6014_ID;
    }
    uint8_t mode = (frame[2] >> 4) & 7U;
    if (mode > IM6014_FOC) {
        return IM6014_MODE;
    }
    *feedback = (im6014_feedback_t) {
        .mode = (im6014_mode_t)mode,
        .watchdog = (frame[2] & 0x80U) != 0U,
        .driver_c = (int16_t)read_signed(frame + 3, 1),
        .winding_c = frame[4],
        .voltage = frame[5] * 0.5f,
        .torque = (float)(read_signed(frame + 6, 2) / TORQUE_SCALE),
        .velocity = (float)(read_signed(frame + 8, 2) / VELOCITY_SCALE),
        .position = (float)(read_signed(frame + 10, 4) / POSITION_SCALE),
        .fault = read_le(frame + 14, 4),
        .warning = frame[19] >> 5,
    };
    return IM6014_OK;
}

bool im6014_encode_limited(const im6014_command_t *command, uint8_t frame[IM6014_REQUEST_SIZE],
                           uint16_t max_abs_counts)
{
    int32_t positive = max_abs_counts > INT16_MAX ? INT16_MAX : max_abs_counts;
    int32_t negative = max_abs_counts > 32768U ? INT16_MIN : -(int32_t)max_abs_counts;
    return encode(command, frame, negative, positive);
}

static im6014_wire_begin_fn lower_begin;
static im6014_wire_take_fn lower_take;
static im6014_wire_action_fn lower_cancel, lower_reject;
static im6014_wire_ready_fn lower_ready;
static im6014_wire_status_fn lower_status;
static im6014_wire_rx_ms_fn lower_rx_ms;

bool im6014_register(im6014_wire_begin_fn begin, im6014_wire_take_fn take,
                     im6014_wire_action_fn cancel, im6014_wire_action_fn reject,
                     im6014_wire_ready_fn ready, im6014_wire_status_fn status,
                     im6014_wire_rx_ms_fn rx_ms)
{
    if (!begin || !take || !cancel || !reject || !ready || !status || !rx_ms) return false;
    lower_begin = begin;
    lower_take = take;
    lower_cancel = cancel;
    lower_reject = reject;
    lower_ready = ready;
    lower_status = status;
    lower_rx_ms = rx_ms;
    return true;
}

bool im6014_begin(unsigned channel, const uint8_t frame[IM6014_REQUEST_SIZE])
{
    return lower_begin(channel, frame, IM6014_REQUEST_SIZE, IM6014_RESPONSE_SIZE);
}

wire_result_t im6014_take(unsigned channel, uint8_t id, im6014_feedback_t *feedback,
                          im6014_decode_t *decode, bool *tx_complete, uint32_t *rx_ms)
{
    uint8_t frame[IM6014_RESPONSE_SIZE];
    wire_result_t result = lower_take(channel, frame, sizeof(frame), tx_complete);
    if (result == WIRE_RECEIVED) {
        *decode = im6014_decode(frame, sizeof(frame), id, feedback);
        if (*decode == IM6014_OK) *rx_ms = lower_rx_ms(channel);
        else lower_reject(channel);
    }
    return result;
}

void im6014_cancel(unsigned channel)
{
    lower_cancel(channel);
}

wire_status_t im6014_status(unsigned channel, bool *ready)
{
    *ready = lower_ready(channel);
    return lower_status(channel);
}
