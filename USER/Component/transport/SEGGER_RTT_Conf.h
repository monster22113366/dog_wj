#ifndef SEGGER_RTT_CONF_H
#define SEGGER_RTT_CONF_H

/* 通道 0 沿用 dog_test V1 遥测流。 */
#define SEGGER_RTT_MAX_NUM_UP_BUFFERS   1
#define SEGGER_RTT_MAX_NUM_DOWN_BUFFERS 1
#define BUFFER_SIZE_UP                 8192
#define BUFFER_SIZE_DOWN               16
#define SEGGER_RTT_MODE_DEFAULT        SEGGER_RTT_MODE_NO_BLOCK_SKIP

/* MPU 将本段映射为普通非缓存内存。 */
#define SEGGER_RTT_SECTION             ".rtt_buffer.control"
#define SEGGER_RTT_BUFFER_SECTION      ".rtt_buffer.data"
#define SEGGER_RTT_ALIGNMENT           32
#define SEGGER_RTT_BUFFER_ALIGNMENT    32

#endif
