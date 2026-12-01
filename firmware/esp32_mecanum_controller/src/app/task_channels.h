#pragma once

#ifdef ARDUINO

#include <freertos/FreeRTOS.h>

#include "telemetry/telemetry_mailbox.h"
#include "teleop/remote_mailbox.h"

// Platform adapter; it neither reads sensors nor writes motors.
class TaskCriticalSection {
public:
    void lock() { portENTER_CRITICAL(&mutex_); }
    void unlock() { portEXIT_CRITICAL(&mutex_); }

private:
    portMUX_TYPE mutex_ = portMUX_INITIALIZER_UNLOCKED;
};

using RemoteChannel = RemoteMailbox<TaskCriticalSection>;

#endif  // ARDUINO
