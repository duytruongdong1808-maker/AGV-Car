#pragma once

#include <cstddef>
#include <cstdint>

enum class DiagnosticCommand : uint8_t {
    kNone = 0,
    kHelp,
    kStatus,
    kResetEncoders,
    kBaseline,
    kGyroBias,
    kSaveCalibration,
    kWatchdogStall,
    kInvalid,
};
struct DiagnosticCommandEvent {
    DiagnosticCommand command = DiagnosticCommand::kNone;
};

// Fixed-buffer, non-blocking line parser.  It is intentionally independent of
// Arduino Stream so command grammar can be tested on the host.
class DiagnosticCommandParser {
public:
    static constexpr size_t kMaxLineLength = 63;

    bool feed(char character, DiagnosticCommandEvent& event) {
        event = {};
        if (character == '\r') return false;
        if (character != '\n') {
            if (length_ >= kMaxLineLength) {
                overflowed_ = true;
            } else {
                line_[length_++] = uppercase(character);
            }
            return false;
        }

        line_[length_] = '\0';
        event.command = classify();
        length_ = 0;
        const bool had_event = event.command != DiagnosticCommand::kNone;
        overflowed_ = false;
        return had_event;
    }

    void reset() {
        length_ = 0;
        overflowed_ = false;
    }

private:
    static char uppercase(char character) {
        return character >= 'a' && character <= 'z'
                   ? static_cast<char>(character - ('a' - 'A'))
                   : character;
    }

    DiagnosticCommand classify() const {
        if (overflowed_) return DiagnosticCommand::kInvalid;
        if (equals("HELP")) return DiagnosticCommand::kHelp;
        if (equals("STATUS")) return DiagnosticCommand::kStatus;
        if (equals("RESET") || equals("RESET_ENCODERS")) {
            return DiagnosticCommand::kResetEncoders;
        }
        if (equals("BASELINE")) return DiagnosticCommand::kBaseline;
        if (equals("GYRO_BIAS") || equals("CAL_GYRO")) {
            return DiagnosticCommand::kGyroBias;
        }
        if (equals("SAVE_CALIBRATION CONFIRM")) {
            return DiagnosticCommand::kSaveCalibration;
        }
        if (equals("WDT_STALL")) return DiagnosticCommand::kWatchdogStall;
        if (length_ == 0) return DiagnosticCommand::kNone;
        return DiagnosticCommand::kInvalid;
    }

    bool equals(const char* expected) const {
        size_t index = 0;
        while (expected[index] != '\0') {
            if (index >= length_ || line_[index] != expected[index]) return false;
            ++index;
        }
        return index == length_;
    }

    char line_[kMaxLineLength + 1] = {};
    size_t length_ = 0;
    bool overflowed_ = false;
};
