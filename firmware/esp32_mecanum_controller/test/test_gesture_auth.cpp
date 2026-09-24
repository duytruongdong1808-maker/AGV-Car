#include <gtest/gtest.h>

#include <string>

#include "teleop/gesture_auth.h"

namespace {

constexpr char kToken[] =
    "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

TEST(GestureAuthTest, RequiresConfiguredHexToken) {
    EXPECT_TRUE(gesture_auth::token_is_configured(kToken));
    EXPECT_FALSE(gesture_auth::token_is_configured(""));
    EXPECT_FALSE(gesture_auth::token_is_configured("0123456789abcdef"));
    EXPECT_FALSE(gesture_auth::token_is_configured(std::string(64, 'g').c_str()));
}

TEST(GestureAuthTest, AcceptsOnlyExactBearerToken) {
    const std::string valid = std::string("Bearer ") + kToken;
    EXPECT_TRUE(gesture_auth::accepts_bearer(kToken, valid.c_str(), valid.size()));

    std::string wrong = valid;
    wrong.back() = '0';
    EXPECT_FALSE(gesture_auth::accepts_bearer(kToken, wrong.c_str(), wrong.size()));
    EXPECT_FALSE(gesture_auth::accepts_bearer(kToken, "", 0));
    EXPECT_FALSE(gesture_auth::accepts_bearer(kToken, nullptr, 0));
    EXPECT_FALSE(gesture_auth::accepts_bearer("", valid.c_str(), valid.size()));
    EXPECT_FALSE(gesture_auth::accepts_bearer(
        kToken, (std::string("Basic ") + kToken).c_str(), valid.size() - 1));
    EXPECT_FALSE(gesture_auth::accepts_bearer(
        kToken, (valid + " ").c_str(), valid.size() + 1));
}

}  // namespace
