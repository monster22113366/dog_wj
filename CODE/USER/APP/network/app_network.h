#ifndef APP_NETWORK_H
#define APP_NETWORK_H

#include "mcu_udp.h"
#include "usb_link.h"

enum { NETWORK_STATE_HISTORY = 16, NETWORK_SESSIONS_PER_BOOT = 128 };
enum { NETWORK_STOP_LINK = 1, NETWORK_STOP_TIMEOUT, NETWORK_STOP_RELEASE, NETWORK_STOP_SAFETY };
enum { NETWORK_REJECT_FORMAT = 1, NETWORK_REJECT_BOOT, NETWORK_REJECT_SESSION, NETWORK_REJECT_SEQUENCE,
       NETWORK_REJECT_REFERENCE, NETWORK_REJECT_MOTOR };

#include "network_snapshot.h"

typedef struct {
    uint32_t seq, stamp_ms, joint_age_ms, policy_age_ms;
} network_reference_t;

typedef struct {
    uint32_t state_period_ms, reference_limit_ms, command_limit_ms;
} network_config_t;

typedef struct {
    const network_config_t *config;
    app_network_snapshot_t stats, published;
    network_reference_t references[NETWORK_STATE_HISTORY];
    uint32_t used_sessions[NETWORK_SESSIONS_PER_BOOT];
    uint32_t boot_id, tx_seq, generation, last_target_ms;
    unsigned reference_cursor, session_count;
    bool closing;
} network_manager_t;

typedef struct {
    uint32_t deadline, last_tick;
    uint64_t time_ms;
} network_runtime_t;

typedef struct network network_t;
typedef struct {
    int (*read)(network_t *self, void *buf, size_t size);
} network_ops_t;

struct network {
    const network_ops_t *ops;
    network_manager_t manager;
    network_runtime_t runtime;
};

typedef int (*network_read_fn)(void *, size_t);
typedef int (*network_write_fn)(const void *, size_t);

bool app_network_register(network_read_fn motor, network_read_fn attitude, network_read_fn remote,
                          network_write_fn target, void (*revoke)(bool),
                          bool (*start)(void), void (*usb_poll)(void), usb_ecm_status_t (*usb_status)(void),
                          uint32_t (*boot_nonce)(void), void (*ip_poll)(uint32_t),
                          bool (*send)(const uint8_t *));
/* Network 线程独占接收和状态机推进。 */
void app_network_receive(const uint8_t *data, uint16_t size);
void app_network_thread(void *argument);
/* buf 必须对齐且指向完整 app_network_snapshot_t，size 为该类型的 sizeof。 */
int app_network_read(void *buf, size_t size);

#endif
