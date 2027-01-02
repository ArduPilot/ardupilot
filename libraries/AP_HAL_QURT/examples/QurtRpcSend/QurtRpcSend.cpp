/*
  Check whether two QuRT threads can enter sl_client_send_data() at once.
  See README.md for VOXL2 bench instructions.
 */
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_QURT/replace.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <atomic>
#include <pthread.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();
// The QuRT HAL registers remote UARTs before setup().
static AP_SerialManager serial_manager;

static constexpr uint32_t hold_ms = 100;
static constexpr uint32_t min_wait_us = hold_ms * 1000U * 9 / 10;
static qurt_rpc_msg first_msg{};
static qurt_rpc_msg second_msg{};
static std::atomic<bool> first_active{false};
static std::atomic<bool> second_attempting{false};
static std::atomic<bool> second_done{false};

// The worker publishes these results by setting second_done.
static bool second_entered;
static bool overlap;
static bool second_ok;
static uint32_t second_us;

static bool wait_for(const std::atomic<bool> &flag)
{
    const uint32_t start = AP_HAL::millis();
    while (!flag.load()) {
        if (AP_HAL::millis() - start >= 1000U) {
            return false;
        }
        hal.scheduler->delay_microseconds(1000);
    }
    return true;
}

// Do not print here. The console also uses qurt_rpc_send().
static int hold_first_send()
{
    first_active.store(true);
    const bool ready = wait_for(second_attempting);
    if (ready) {
        hal.scheduler->delay(hold_ms);
    }
    first_active.store(false);
    return ready ? 0 : -1;
}

extern "C" {
    int __real_sl_client_send_data(const uint8_t *data, int len);

    int __wrap_sl_client_send_data(const uint8_t *data, int len)
    {
        // Intercept only our two buffers. Keep normal host traffic working.
        if (data == reinterpret_cast<const uint8_t *>(&first_msg)) {
            return hold_first_send();
        }
        if (data == reinterpret_cast<const uint8_t *>(&second_msg)) {
            overlap = first_active.load();
            second_entered = true;
            return 0;
        }
        return __real_sl_client_send_data(data, len);
    }
}

static void *second_sender(void *)
{
    if (wait_for(first_active)) {
        second_attempting.store(true);
        const uint32_t start = AP_HAL::micros();
        second_ok = qurt_rpc_send(second_msg);
        second_us = AP_HAL::micros() - start;
    }
    second_done.store(true);
    return nullptr;
}

static bool run_pair(bool control)
{
    second_attempting.store(false);
    second_done.store(false);
    second_entered = false;
    overlap = false;
    second_ok = false;
    second_us = 0;

    pthread_t thread;
    const int rc = pthread_create(&thread, nullptr, second_sender, nullptr);
    if (rc != 0) {
        hal.console->printf("QurtRpcSend pthread_create rc=%d\n", rc);
        return false;
    }
    pthread_detach(thread);

    // In the control, bypass any HAL lock for the first send only. The
    // worker must be able to enter the wrapper while the first send is held.
    const bool first_ok = control ? hold_first_send() == 0 : qurt_rpc_send(first_msg);
    if (!wait_for(second_done)) {
        hal.console->printf("QurtRpcSend worker timed out\n");
        return false;
    }
    hal.console->printf("QurtRpcSend %s first_ok=%u second_ok=%u entered=%u overlap=%u second_us=%u\n",
                        control ? "control" : "HAL", unsigned(first_ok), unsigned(second_ok),
                        unsigned(second_entered), unsigned(overlap), unsigned(second_us));
    // A worker that missed the hold window cannot demonstrate serialization.
    return first_ok && second_ok && second_entered && (overlap || second_us >= min_wait_us);
}

void setup()
{
    first_msg.msg_id = QURT_MSG_ID_PRINTF;
    first_msg.data_length = 1;
    first_msg.data[0] = 'A';
    second_msg.msg_id = QURT_MSG_ID_PRINTF;
    second_msg.data_length = 1;
    second_msg.data[0] = 'B';

    hal.console->printf("QurtRpcSend hold_ms=%u\n", unsigned(hold_ms));
    if (!run_pair(true) || !overlap) {
        hal.console->printf("QurtRpcSend ERROR control=0\n");
        return;
    }
    if (!run_pair(false)) {
        hal.console->printf("QurtRpcSend ERROR control=1 HAL test inconclusive\n");
        return;
    }
    hal.console->printf("QurtRpcSend %s control=1 serialized=%u\n", overlap ? "FAIL" : "PASS", unsigned(!overlap));
}

void loop()
{
    hal.scheduler->delay(1000);
}

AP_HAL_MAIN();
