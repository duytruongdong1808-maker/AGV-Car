#include <gtest/gtest.h>

#include "openbot_drive.h"

namespace {

TEST(OpenBotDrive, ReceiverMatchesCurrentStraightAndSpinConvention) {
    const auto forward = openbot_drive::from_receiver(0, 100);
    EXPECT_EQ(forward.front_left, 100);
    EXPECT_EQ(forward.front_right, 100);
    EXPECT_EQ(forward.rear_left, 100);
    EXPECT_EQ(forward.rear_right, 100);

    const auto left = openbot_drive::from_receiver(-100, 100);
    EXPECT_EQ(left.front_left, -100);
    EXPECT_EQ(left.front_right, 100);
    EXPECT_EQ(left.rear_left, -100);
    EXPECT_EQ(left.rear_right, 100);

    const auto right = openbot_drive::from_receiver(100, -100);
    EXPECT_EQ(right.front_left, 100);
    EXPECT_EQ(right.front_right, -100);
    EXPECT_EQ(right.rear_left, 100);
    EXPECT_EQ(right.rear_right, -100);
}

TEST(OpenBotDrive, PhoneModelUsesInPlaceTurnInsteadOfArc) {
    const auto left = openbot_drive::from_openbot(-192, 192);
    EXPECT_LT(left.front_left, 0);
    EXPECT_GT(left.front_right, 0);
    EXPECT_EQ(left.front_left, left.rear_left);
    EXPECT_EQ(left.front_right, left.rear_right);

    const auto forward = openbot_drive::from_openbot(192, 192);
    EXPECT_GT(forward.front_left, 0);
    EXPECT_EQ(forward.front_left, forward.front_right);
    EXPECT_EQ(forward.front_left, forward.rear_left);
    EXPECT_EQ(forward.front_left, forward.rear_right);

    const auto slight_left = openbot_drive::from_openbot(160, 192);
    EXPECT_LT(slight_left.front_left, 0);
    EXPECT_GT(slight_left.front_right, 0);
}

TEST(OpenBotDrive, ReceiverDeadzoneStopsDrivetrain) {
    const auto stopped = openbot_drive::from_receiver(10, 10);
    EXPECT_EQ(stopped.front_left, 0);
    EXPECT_EQ(stopped.front_right, 0);
    EXPECT_EQ(stopped.rear_left, 0);
    EXPECT_EQ(stopped.rear_right, 0);
}

}  // namespace
