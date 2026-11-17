#pragma once

#include "drivers/interfaces.h"
#include "teleop/ps4_mapper.h"

struct ConveyorInterlocks {
    bool ps4_live = false;
    bool motor_driver_ready = false;
    bool motor_driver_io_ok = false;
    bool motor_io_faulted = false;
    bool heartbeat_alive = false;
    bool control_watchdog_ready = false;
    bool diagnostic_mode = false;

    bool clear() const {
        return ps4_live && motor_driver_ready && motor_driver_io_ok &&
               !motor_io_faulted && heartbeat_alive && control_watchdog_ready &&
               !diagnostic_mode;
    }
};

// The drivetrain calibration gate is intentionally absent from this control
// path: the conveyor is an independent M3 actuator.
class ConveyorControl {
public:
    ConveyorControl(IConveyor& conveyor, const Ps4Mapper& mapper)
        : conveyor_(conveyor), mapper_(mapper) {}

    bool update(int left_trigger, int right_trigger,
                const ConveyorInterlocks& interlocks) {
        stop_attempted_ = false;
        if (!interlocks.clear()) return stop();
        const int percent = mapper_.map_conveyor_percent(left_trigger, right_trigger);
        return percent == 0 ? stop()
                            : conveyor_.set_percent(percent);
    }
    bool stop_attempted() const { return stop_attempted_; }

private:
    bool stop() {
        stop_attempted_ = true;
        return conveyor_.stop();
    }
    IConveyor& conveyor_;
    const Ps4Mapper& mapper_;
    bool stop_attempted_ = false;
};
