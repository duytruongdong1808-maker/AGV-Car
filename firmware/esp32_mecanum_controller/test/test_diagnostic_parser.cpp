#include <gtest/gtest.h>

#include <string>

#include "diagnostic/diagnostic_parser.h"

namespace {

DiagnosticCommand parse(const std::string& line) {
    DiagnosticCommandParser parser;
    DiagnosticCommandEvent event;
    DiagnosticCommand result = DiagnosticCommand::kNone;
    for (const char character : line) {
        if (parser.feed(character, event)) result = event.command;
    }
    parser.feed('\n', event);
    if (event.command != DiagnosticCommand::kNone) result = event.command;
    return result;
}
}  // namespace

TEST(DiagnosticParserTest, ParsesCommandsCaseInsensitively) {
    EXPECT_EQ(parse("help\n"), DiagnosticCommand::kHelp);
    EXPECT_EQ(parse("STATUS\n"), DiagnosticCommand::kStatus);
    EXPECT_EQ(parse("reset_encoders\n"), DiagnosticCommand::kResetEncoders);
    EXPECT_EQ(parse("gyro_bias\n"), DiagnosticCommand::kGyroBias);
    EXPECT_EQ(parse("wdt_stall\n"), DiagnosticCommand::kWatchdogStall);
}

TEST(DiagnosticParserTest, SaveRequiresExplicitConfirmationToken) {
    EXPECT_EQ(parse("SAVE_CALIBRATION\n"), DiagnosticCommand::kInvalid);
    EXPECT_EQ(parse("SAVE_CALIBRATION CONFIRM\n"),
              DiagnosticCommand::kSaveCalibration);
}

TEST(DiagnosticParserTest, OverflowAndUnknownLinesAreRejected) {
    EXPECT_EQ(parse("not-a-command\n"), DiagnosticCommand::kInvalid);
    EXPECT_EQ(parse(std::string(100, 'A') + "\n"), DiagnosticCommand::kInvalid);
}
