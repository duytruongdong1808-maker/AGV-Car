#include <gtest/gtest.h>

#include <string>

#include "openbot_protocol.h"

namespace {

openbot_protocol::Command parse_line(const std::string& line) {
    openbot_protocol::Parser parser;
    openbot_protocol::Command command;
    bool complete = false;
    for (const char value : line) complete = parser.feed(value, command);
    EXPECT_TRUE(complete);
    return command;
}

TEST(OpenBotProtocol, ParsesControlCommand) {
    const auto command = parse_line("c-192,128\n");
    EXPECT_EQ(command.type, openbot_protocol::CommandType::kControl);
    EXPECT_EQ(command.first, -192);
    EXPECT_EQ(command.second, 128);
}

TEST(OpenBotProtocol, ParsesFeatureAndRates) {
    EXPECT_EQ(parse_line("f\n").type,
              openbot_protocol::CommandType::kFeatures);

    const auto heartbeat = parse_line("h750\r\n");
    EXPECT_EQ(heartbeat.type, openbot_protocol::CommandType::kHeartbeat);
    EXPECT_EQ(heartbeat.first, 750);

    const auto wheel = parse_line("w500\n");
    EXPECT_EQ(wheel.type, openbot_protocol::CommandType::kWheelRate);
    EXPECT_EQ(wheel.first, 500);

    EXPECT_EQ(parse_line("?\n").type,
              openbot_protocol::CommandType::kDiagnostics);
    EXPECT_EQ(parse_line("?extra\n").type,
              openbot_protocol::CommandType::kInvalid);
}

TEST(OpenBotProtocol, RejectsMalformedOrOverflowingCommands) {
    EXPECT_EQ(parse_line("c12\n").type,
              openbot_protocol::CommandType::kInvalid);
    EXPECT_EQ(parse_line("c12,34,56\n").type,
              openbot_protocol::CommandType::kInvalid);
    EXPECT_EQ(parse_line("h7x0\n").type,
              openbot_protocol::CommandType::kInvalid);
    EXPECT_EQ(parse_line("c" + std::string(61, '1') + "\n").type,
              openbot_protocol::CommandType::kInvalid);
}

TEST(OpenBotProtocol, ResynchronizesAfterInvalidMessage) {
    openbot_protocol::Parser parser;
    openbot_protocol::Command command;
    for (const char value : std::string("xgarbage\n")) {
        parser.feed(value, command);
    }
    EXPECT_EQ(command.type, openbot_protocol::CommandType::kInvalid);

    for (const char value : std::string("c1,2\n")) {
        parser.feed(value, command);
    }
    EXPECT_EQ(command.type, openbot_protocol::CommandType::kControl);
    EXPECT_EQ(command.first, 1);
    EXPECT_EQ(command.second, 2);
}

}  // namespace
