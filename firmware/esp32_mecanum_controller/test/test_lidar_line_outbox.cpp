#include <gtest/gtest.h>

#include <string>

#include "lidar/line_outbox.h"

namespace {
struct Sink {
    std::string wire;
    size_t budget = 0;
    size_t operator()(const char* data, size_t length) {
        const size_t n = length < budget ? length : budget;
        wire.append(data, n);
        budget -= n;
        return n;
    }
};
}  // namespace

TEST(LidarLineOutbox, SendsAWholeLineWhenTheSocketTakesIt) {
    lidar::LineOutbox<64> outbox;
    Sink sink{"", 100};
    ASSERT_TRUE(outbox.load("abc\n", 4));
    outbox.flush(sink);
    EXPECT_EQ(sink.wire, "abc\n");
    EXPECT_FALSE(outbox.busy());
}

TEST(LidarLineOutbox, FinishesAPartialLineAcrossFlushesBeforeTheNext) {
    lidar::LineOutbox<64> outbox;
    Sink sink{"", 2};
    ASSERT_TRUE(outbox.load("abcdef\n", 7));
    outbox.flush(sink);
    EXPECT_TRUE(outbox.busy());
    // A newer frame is refused while the previous line is still in flight,
    // so the wire never interleaves two lines.
    EXPECT_FALSE(outbox.load("zz\n", 3));
    sink.budget = 100;
    outbox.flush(sink);
    EXPECT_EQ(sink.wire, "abcdef\n");
    EXPECT_FALSE(outbox.busy());
    EXPECT_TRUE(outbox.load("zz\n", 3));
}

TEST(LidarLineOutbox, RefusesEmptyAndOversizedLinesAndClearDropsTheRemainder) {
    lidar::LineOutbox<8> outbox;
    EXPECT_FALSE(outbox.load("", 0));
    EXPECT_FALSE(outbox.load("123456789", 9));
    Sink sink{"", 1};
    ASSERT_TRUE(outbox.load("1234\n", 5));
    outbox.flush(sink);
    outbox.clear();
    EXPECT_FALSE(outbox.busy());
    EXPECT_TRUE(outbox.load("ok\n", 3));
}
