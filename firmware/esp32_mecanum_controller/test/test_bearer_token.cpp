#include <gtest/gtest.h>

#include "security/bearer_token.h"

namespace {

constexpr char kToken[] = "0123456789abcdef0123456789abcdef";

}  // namespace

TEST(BearerToken, RequiresAConfiguredStrongToken) {
    EXPECT_FALSE(bearer_token::configured(nullptr));
    EXPECT_FALSE(bearer_token::configured(""));
    EXPECT_FALSE(bearer_token::configured("short"));
    EXPECT_TRUE(bearer_token::configured(kToken));
}

TEST(BearerToken, AcceptsOnlyTheExactBearerHeader) {
    EXPECT_TRUE(bearer_token::matches(
        "Bearer 0123456789abcdef0123456789abcdef", kToken));
    EXPECT_FALSE(bearer_token::matches(nullptr, kToken));
    EXPECT_FALSE(bearer_token::matches("", kToken));
    EXPECT_FALSE(bearer_token::matches(
        "Bearer 0123456789abcdef0123456789abcdeF", kToken));
    EXPECT_FALSE(bearer_token::matches(
        "bearer 0123456789abcdef0123456789abcdef", kToken));
    EXPECT_FALSE(bearer_token::matches(
        "Bearer 0123456789abcdef0123456789abcdef ", kToken));
    EXPECT_FALSE(bearer_token::matches("Bearer short", "short"));
}
