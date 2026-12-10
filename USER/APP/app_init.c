#include "app_init.h"

#include "app_motor.h"
#include "app_attitude.h"
#include "app_remote.h"
#include "app_observer.h"
#include "app_thread.h"
#include "bsp_rtos.h"
#include "bmi088.h"
#include "dwt.h"
#include "sbus_uart.h"
#include "main.h"
#include "rtt_transport.h"
#include "rs485.h"
#include "telemetry.h"
#ifdef G4_NETWORK
#include "app_network.h"
#include "network_transport.h"
#include "usb_ecm.h"
#endif
#ifdef G3_SELF_TEST
#include "g3_test.h"
#endif

_Static_assert((unsigned)MOTOR_BUSES == (unsigned)RS485_BUS_COUNT, "MC02 double bus");

static uint32_t motor_clock_ms(void) { return rt_tick_get(); }

#ifdef G4_NETWORK
static bool start_network(void)
{
    uint8_t mac[6];
    usb_ecm_device_mac(mac);
    return network_transport_start(mac) && usb_ecm_start();
}
#endif

_Noreturn void app_init_start(void)
{
    rtt_transport_register();
    if (!telemetry_register(rtt_transport_write, NULL, dwt_get_cycles, SystemCoreClock)) {
        Error_Handler();
    }

    rt_system_timer_init();
    rt_system_scheduler_init();
#ifdef G3_SELF_TEST
    if (!g3_self_test()) {
        Error_Handler();
    }
#endif
    bmi088_register();
    if (!im6014_register(rs485_begin, rs485_take, rs485_cancel, rs485_reject_response,
                          rs485_ready, rs485_status, rs485_rx_ms) ||
        !app_motor_register(im6014_begin, im6014_take, im6014_cancel, im6014_status,
                            HAL_GetTick, dwt_get_cycles, dwt_cycles_to_us) ||
        !app_attitude_register(bmi088_start, bmi088_poll, bmi088_stats, app_motor_attitude,
                               HAL_GetTick, dwt_get_cycles, SystemCoreClock) ||
        !app_remote_register(sbus_uart_read, sbus_uart_stats, app_motor_remote, HAL_GetTick) ||
        !app_observer_register(app_motor_read, app_attitude_read, app_remote_read, rtt_transport_stats,
                               telemetry_poll,
#ifdef G4_NETWORK
                               app_network_read,
#endif
#ifdef G1_SELF_TEST
                               rtt_transport_read,
#endif
                               HAL_GetTick, dwt_get_cycles, SystemCoreClock) ||
        !rs485_register(app_motor_bus_notify, motor_clock_ms) ||
        !sbus_uart_register(app_remote_notify)) {
        Error_Handler();
    }
#ifdef G4_NETWORK
    if (!usb_ecm_register(network_transport_receive, app_motor_network_link) ||
        !network_transport_register(usb_ecm_send, app_network_receive, motor_clock_ms) ||
        !app_network_register(app_motor_read, app_attitude_read, app_remote_read, app_motor_write,
                              app_motor_network_revoke, start_network, usb_ecm_poll, usb_ecm_status,
                              usb_ecm_nonce, network_transport_poll, network_transport_send)) {
        Error_Handler();
    }
#endif
    if (app_threads_register() != RT_EOK || app_threads_start() != RT_EOK) {
        Error_Handler();
    }
    rt_thread_idle_init();
    bsp_rtos_start();
}
