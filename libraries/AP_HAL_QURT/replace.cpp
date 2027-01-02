#include <stdio.h>
#include <stdint.h>
#include <stdarg.h>
#include <pthread.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <dirent.h>
#include <string.h>
#include "replace.h"
#include "interface.h"
#include "ap_host/src/protocol.h"

extern "C" {

    // this is not declared in qurt headers
    void HAP_debug(const char *msg, int level, const char *filename, int line);

    void HAP_printf(const char *file, int line, const char *format, ...)
    {
        va_list ap;
        char buf[300];

        va_start(ap, format);
        vsnprintf(buf, sizeof(buf), format, ap);
        va_end(ap);
        HAP_debug(buf, 0, file, line);
        //usleep(20000);
    }

    int pthread_cond_init(pthread_cond_t *cond, const pthread_condattr_t *attr)
    {
        return 0;
    }

    // INVESTIGATE: What is this needed on QURT?
    int apfs_rename(const char *oldpath, const char *newpath)
    {
        return 0;
    }

    // INVESTIGATE: Seems important :-)
    int ArduPilot_main(int argc, const char *argv[])
    {
        return 0;
    }
}

extern "C" int qurt_ardupilot_main(int argc, char* const argv[]);

typedef void (*remote_uart_data_callback_t)(const struct qurt_rpc_msg *msg, void* p);

static remote_uart_data_callback_t remote_uart_cb[MAX_REMOTE_UART_INSTANCES];
static void *remote_uart_cb_ptr[MAX_REMOTE_UART_INSTANCES];

void register_remote_uart_data_callback(uint8_t port_id,
                                        remote_uart_data_callback_t func,
                                        void *p)
{
    if (port_id >= MAX_REMOTE_UART_INSTANCES) {
        HAP_PRINTF("Error: Invalid remote uart port_id %u", port_id);
        return;
    }
    remote_uart_cb[port_id] = func;
    remote_uart_cb_ptr[port_id] = p;
}

int slpi_link_client_init(void)
{
    HAP_PRINTF("About to call qurt_ardupilot_main %p", &qurt_ardupilot_main);

    qurt_ardupilot_main(0, NULL);

    return 0;
}

typedef void (*mavlink_data_callback_t)(const struct qurt_rpc_msg *msg, void* p);

static mavlink_data_callback_t mav_cb[MAX_MAVLINK_INSTANCES];
static void *mav_cb_ptr[MAX_MAVLINK_INSTANCES];

void register_mavlink_data_callback(uint8_t instance, mavlink_data_callback_t func, void *p)
{
	if (instance < MAX_MAVLINK_INSTANCES) {
	    mav_cb[instance] = func;
	    mav_cb_ptr[instance] = p;
	} else {
        HAP_PRINTF("Error: Invalid mavlink instance %u", instance);
	}
}

int slpi_link_client_receive(const uint8_t *data, int data_len_in_bytes)
{
    if (data_len_in_bytes < QURT_RPC_MSG_HEADER_LEN) {
        return 0;
    }
    const auto *msg = (struct qurt_rpc_msg *)data;
    if (msg->data_length + QURT_RPC_MSG_HEADER_LEN != data_len_in_bytes) {
        return 0;
    }

    switch (msg->msg_id) {
    case QURT_MSG_ID_MAVLINK_MSG: {
        if ((msg->inst < MAX_MAVLINK_INSTANCES) && (mav_cb[msg->inst])) {
            mav_cb[msg->inst](msg, mav_cb_ptr[msg->inst]);
        }
        break;
    }
    case QURT_MSG_ID_UART_DATA: {
        // msg->inst carries the tunneled port_id
        if (msg->inst < MAX_REMOTE_UART_INSTANCES && remote_uart_cb[msg->inst]) {
            remote_uart_cb[msg->inst](msg, remote_uart_cb_ptr[msg->inst]);
        }
        break;
    }

    default:
        HAP_PRINTF("Got unknown message id %d", msg->msg_id);
        break;
    }

    return 0;
}

/*
  forward a pre-formatted string to the apps proc console over RPC
 */
void qurt_printf_to_host(const char *buf)
{
    struct qurt_rpc_msg msg;
    const auto len = strnlen(buf, sizeof(msg.data));
    if (len > sizeof(msg.data)) {
        return;
    }
    msg.msg_id = QURT_MSG_ID_PRINTF;
    msg.inst = 0;
    msg.seq = 0;
    msg.data_length = len;
    memcpy(msg.data, buf, len);
    qurt_rpc_send(msg);
}

int __wrap_printf(const char *fmt, ...)
{
    va_list ap;

    char buf[300];
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    HAP_PRINTF(buf);
    qurt_printf_to_host(buf);

    return 0;
}

/*
  send a RPC message to the host
 */
bool qurt_rpc_send(struct qurt_rpc_msg &msg)
{
    if (msg.data_length > sizeof(msg.data)) {
        return false;
    }
    return sl_client_send_data((const uint8_t*)&msg, msg.data_length + QURT_RPC_MSG_HEADER_LEN) >= 0;
}
