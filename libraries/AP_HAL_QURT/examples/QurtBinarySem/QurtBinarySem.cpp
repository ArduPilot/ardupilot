/*
  One-shot QuRT binary semaphore test. See README.md for bench instructions.
  Capture the pthread return codes that the HAL converts to bool or discards.
 */
#include <AP_HAL/AP_HAL.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <atomic>
#include <errno.h>
#include <pthread.h>
#include <time.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();
// The QuRT HAL registers remote UARTs before setup().
static AP_SerialManager serial_manager;

class TestSemaphore : public HAL_BinarySemaphore {
public:
    pthread_cond_t *condition() { return &cond; }
};

// Static storage makes the initial contents deterministic even with the no-op
// pthread_cond_init() in replace.cpp. Invoke the real HAL constructor.
static TestSemaphore sem;
static constexpr uint32_t timeout_us = 100000;
static constexpr uint32_t min_timeout_us = timeout_us * 9 / 10;
static constexpr uint32_t signal_delay_ms = 50;
static constexpr int not_called = -2;
static int mutex_type = not_called;
static int timed_rc = not_called;
static int wait_rc = not_called;
static int signal_rc = not_called;

enum class Phase : uint32_t { STARTING, WAITING, RETURNED };
static std::atomic<Phase> phase{Phase::STARTING};
static bool wait_result;
static uint32_t wait_us;

extern "C" {
    int __real_pthread_mutex_init(pthread_mutex_t *, pthread_mutexattr_t *);
    int __real_pthread_cond_timedwait(pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
    int __real_pthread_cond_wait(pthread_cond_t *, pthread_mutex_t *);
    int __real_pthread_cond_signal(pthread_cond_t *);

    int __wrap_pthread_mutex_init(pthread_mutex_t *mutex, pthread_mutexattr_t *attr)
    {
        // Only record the mutex constructed inside our test semaphore.
        if (uintptr_t(mutex) - uintptr_t(&sem) < sizeof(sem) && attr != nullptr) {
            mutex_type = attr->type;
        }
        return __real_pthread_mutex_init(mutex, attr);
    }

    int __wrap_pthread_cond_timedwait(pthread_cond_t *cond, pthread_mutex_t *mutex, const struct timespec *deadline)
    {
        const int rc = __real_pthread_cond_timedwait(cond, mutex, deadline);
        if (cond == sem.condition()) {
            timed_rc = rc;
        }
        return rc;
    }

    int __wrap_pthread_cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex)
    {
        if (cond != sem.condition()) {
            return __real_pthread_cond_wait(cond, mutex);
        }
        phase.store(Phase::WAITING);
        wait_rc = __real_pthread_cond_wait(cond, mutex);
        return wait_rc;
    }

    int __wrap_pthread_cond_signal(pthread_cond_t *cond)
    {
        const int rc = __real_pthread_cond_signal(cond);
        if (cond == sem.condition()) {
            signal_rc = rc;
        }
        return rc;
    }
}

// Check the clock and the native timeout path independently of the HAL.
static bool check_control()
{
    pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
    pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
    struct timespec deadline;
    const int lock_rc = pthread_mutex_lock(&mutex);
    if (lock_rc != 0) {
        hal.console->printf("QurtBinarySem control mutex lock rc=%d\n", lock_rc);
        return false;
    }
    if (clock_gettime(CLOCK_REALTIME, &deadline) != 0) {
        hal.console->printf("QurtBinarySem control clock_gettime failed\n");
        pthread_mutex_unlock(&mutex);
        pthread_mutex_destroy(&mutex);
        return false;
    }
    deadline.tv_nsec += timeout_us * 1000U;
    if (deadline.tv_nsec >= 1000000000L) {
        deadline.tv_nsec -= 1000000000L;
        deadline.tv_sec++;
    }
    const uint32_t start = AP_HAL::micros();
    const int rc = pthread_cond_timedwait(&cond, &mutex, &deadline);
    const uint32_t elapsed = AP_HAL::micros() - start;
    pthread_mutex_unlock(&mutex);
    pthread_cond_destroy(&cond);
    pthread_mutex_destroy(&mutex);
    hal.console->printf("QurtBinarySem control timedwait rc=%d elapsed_us=%u\n", rc, unsigned(elapsed));
    return rc == ETIMEDOUT && elapsed >= min_timeout_us;
}

static void *waiter(void *)
{
    const uint32_t start = AP_HAL::micros();
    wait_result = sem.wait_blocking();
    wait_us = AP_HAL::micros() - start;
    phase.store(Phase::RETURNED);
    return nullptr;
}

// Bound the observer's wait even if the worker never wakes up.
static bool wait_for_change(Phase from)
{
    const uint32_t start = AP_HAL::millis();
    while (phase.load() == from) {
        if (AP_HAL::millis() - start >= 1000U) {
            return false;
        }
        hal.scheduler->delay(1);
    }
    return true;
}

static bool check_wakeup()
{
    pthread_t thread;
    const int rc = pthread_create(&thread, nullptr, waiter, nullptr);
    if (rc != 0) {
        hal.console->printf("QurtBinarySem pthread_create rc=%d\n", rc);
        return false;
    }
    pthread_detach(thread);
    if (!wait_for_change(Phase::STARTING)) {
        hal.console->printf("QurtBinarySem waiter did not start\n");
        return false;
    }

    // Start the delay only once the worker has reached pthread_cond_wait().
    hal.scheduler->delay(signal_delay_ms);
    const bool early = phase.load() == Phase::RETURNED;
    sem.signal();
    hal.console->printf("QurtBinarySem signal rc=%d returned_before_signal=%u\n", signal_rc, unsigned(early));
    if (!wait_for_change(Phase::WAITING)) {
        hal.console->printf("QurtBinarySem waiter still blocked after signal\n");
        return false;
    }
    hal.console->printf("QurtBinarySem wait_blocking result=%u rc=%d elapsed_us=%u\n",
                        unsigned(wait_result), wait_rc, unsigned(wait_us));
    return !early && wait_result && wait_rc == 0 && signal_rc == 0 && wait_us >= signal_delay_ms * 1000U;
}

void setup()
{
    hal.console->printf("QurtBinarySem timeout_us=%u signal_delay_ms=%u EINVAL=%d ETIMEDOUT=%d\n",
                        unsigned(timeout_us), unsigned(signal_delay_ms), EINVAL, ETIMEDOUT);
    const bool control_ok = check_control();

    const pthread_cond_t initial_cond = *sem.condition();
    hal.console->printf("QurtBinarySem cond=0x%08x mutex_type=%d RECURSIVE=%d\n",
                        unsigned(initial_cond), mutex_type, PTHREAD_MUTEX_RECURSIVE);
    // With only the initializer changed, QuRT can assert on the mutex type
    // instead of returning EINVAL for a zero condition handle.
    if (initial_cond != 0 && mutex_type == PTHREAD_MUTEX_RECURSIVE) {
        hal.console->printf("QurtBinarySem FAIL skipped waits with initialized condition and recursive mutex\n");
        return;
    }

    const uint32_t start = AP_HAL::micros();
    const bool result = sem.wait(timeout_us);
    const uint32_t elapsed = AP_HAL::micros() - start;
    if (timed_rc == not_called) {
        hal.console->printf("QurtBinarySem FAIL timed wait did not reach pthreads\n");
        return;
    }
    const bool timeout_ok = !result && timed_rc == ETIMEDOUT && elapsed >= min_timeout_us;
    hal.console->printf("QurtBinarySem wait result=%u rc=%d elapsed_us=%u\n",
                        unsigned(result), timed_rc, unsigned(elapsed));

    const bool wakeup_ok = check_wakeup();
    hal.console->printf("QurtBinarySem %s control=%u timeout=%u wakeup=%u\n",
                        control_ok && timeout_ok && wakeup_ok ? "PASS" : "FAIL",
                        unsigned(control_ok), unsigned(timeout_ok), unsigned(wakeup_ok));
}

void loop()
{
    hal.scheduler->delay(1000);
}

AP_HAL_MAIN();
