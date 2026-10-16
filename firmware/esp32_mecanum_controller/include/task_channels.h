#pragma once

#ifdef ARDUINO

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "telemetry/telemetry_mailbox.h"
#include "teleop/gesture_command_queue.h"

// Platform adapters; main supplies the statically allocated queue before
// creating tasks. Neither adapter reads sensors or writes motors.
class FreeRtosGestureQueue {
public:
    void configure(QueueHandle_t queue) { queue_ = queue; }
    bool ready() const { return queue_ != nullptr; }
    bool send(const GestureEvent& event) {
        return ready() && xQueueSend(queue_, &event, 0) == pdTRUE;
    }
    bool receive(GestureEvent& event) {
        return ready() && xQueueReceive(queue_, &event, 0) == pdTRUE;
    }

private:
    QueueHandle_t queue_ = nullptr;
};

class TaskCriticalSection {
public:
    void lock() { portENTER_CRITICAL(&mutex_); }
    void unlock() { portEXIT_CRITICAL(&mutex_); }

private:
    portMUX_TYPE mutex_ = portMUX_INITIALIZER_UNLOCKED;
};

#endif  // ARDUINO
