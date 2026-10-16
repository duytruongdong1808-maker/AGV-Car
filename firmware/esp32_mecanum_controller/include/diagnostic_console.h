#pragma once

#ifdef ARDUINO

#include <Arduino.h>

#include "diagnostic/diagnostic_parser.h"

class IDiagnosticActions {
public:
    virtual ~IDiagnosticActions() = default;
    virtual void diagnostic_help(Print& out) = 0;
    virtual void diagnostic_status(Print& out) = 0;
    virtual void diagnostic_reset_encoders(Print& out) = 0;
    virtual void diagnostic_accept_baseline(Print& out) = 0;
    virtual void diagnostic_sample_gyro_bias(Print& out) = 0;
    virtual void diagnostic_save_calibration(Print& out) = 0;
    virtual void diagnostic_stall_control_for_watchdog(Print& out) = 0;
};

class DiagnosticConsole {
public:
    DiagnosticConsole(Stream& stream, IDiagnosticActions& actions)
        : stream_(stream), actions_(actions) {}

    void print_help() { actions_.diagnostic_help(stream_); }

    // Poll a bounded amount of input without blocking the normal control loop.
    void poll();

private:
    void dispatch(DiagnosticCommand command);

    Stream& stream_;
    IDiagnosticActions& actions_;
    DiagnosticCommandParser parser_;
};

#endif  // ARDUINO
