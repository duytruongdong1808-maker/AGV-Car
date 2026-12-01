#ifdef ARDUINO

#include "console/diagnostic_console.h"

void DiagnosticConsole::poll() {
    constexpr int kMaxBytesPerPoll = 32;
    int processed = 0;
    while (stream_.available() && processed < kMaxBytesPerPoll) {
        DiagnosticCommandEvent event;
        const char character = static_cast<char>(stream_.read());
        if (parser_.feed(character, event)) {
            dispatch(event.command);
        }
        ++processed;
    }
}

void DiagnosticConsole::dispatch(DiagnosticCommand command) {
    switch (command) {
        case DiagnosticCommand::kHelp:
            actions_.diagnostic_help(stream_);
            break;
        case DiagnosticCommand::kStatus:
            actions_.diagnostic_status(stream_);
            break;
        case DiagnosticCommand::kResetEncoders:
            actions_.diagnostic_reset_encoders(stream_);
            break;
        case DiagnosticCommand::kBaseline:
            actions_.diagnostic_accept_baseline(stream_);
            break;
        case DiagnosticCommand::kGyroBias:
            actions_.diagnostic_sample_gyro_bias(stream_);
            break;
        case DiagnosticCommand::kSaveCalibration:
            actions_.diagnostic_save_calibration(stream_);
            break;
        case DiagnosticCommand::kWatchdogStall:
            actions_.diagnostic_stall_control_for_watchdog(stream_);
            break;
        case DiagnosticCommand::kInvalid:
            stream_.println("Unknown or incomplete command; type HELP.");
            break;
        case DiagnosticCommand::kNone:
            break;
    }
}

#endif  // ARDUINO
