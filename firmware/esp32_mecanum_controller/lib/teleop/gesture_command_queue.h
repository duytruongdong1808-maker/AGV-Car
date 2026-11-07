#pragma once

#include <atomic>

#include "teleop/gesture_events.h"

// Queue owns transport and stop priority; HTTP only sees the sink interface,
// and the control task only sees the event source. Backend sends never wait.
template <typename Backend>
class GestureCommandQueue final : public IGestureCommandSink,
                                  public IGestureEventSource {
public:
    explicit GestureCommandQueue(Backend& backend) : backend_(backend) {}

    bool ready() const override { return backend_.ready(); }

    bool enqueue(const GestureEvent& event) override {
        if (event.kind == GestureEvent::kStop || event.kind == GestureEvent::kPs4Mode) {
            const uint32_t request = event.kind == GestureEvent::kStop
                ? kStopRequested : kPs4Requested;
            stop_requests_.fetch_or(request, std::memory_order_release);
            return true;
        }
        if (backend_.send(event)) return true;
        stop_requests_.fetch_or(kStopRequested | kPs4Requested,
                                std::memory_order_release);
        return false;
    }

    bool receive(GestureEvent& event) override { return backend_.receive(event); }

    uint32_t take_stop_requests() override {
        return stop_requests_.exchange(0, std::memory_order_acq_rel);
    }

private:
    Backend& backend_;
    std::atomic<uint32_t> stop_requests_{0};
};
