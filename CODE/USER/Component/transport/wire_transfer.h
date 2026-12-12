#ifndef WIRE_TRANSFER_H
#define WIRE_TRANSFER_H

/* 跨层共享的字节事务结果。通道使用板内逻辑编号。 */
typedef enum {
    WIRE_PENDING, WIRE_RECEIVED, WIRE_TIMEOUT, WIRE_IO, WIRE_CANCELLED
} wire_result_t;

typedef enum {
    WIRE_IDLE, WIRE_ACTIVE, WIRE_ABORTING, WIRE_WAIT_TC, WIRE_QUIET, WIRE_LOCKED
} wire_status_t;

#endif
