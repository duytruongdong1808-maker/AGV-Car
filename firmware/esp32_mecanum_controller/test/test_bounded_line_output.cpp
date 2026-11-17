#include <algorithm>
#include <array>
#include <string>

#include <gtest/gtest.h>

#include "console/bounded_line_output.h"

namespace {

class FixedLineQueue final : public queued_output::ILineQueue {
public:
    explicit FixedLineQueue(size_t capacity) : capacity_(capacity) {}

    bool try_push(const queued_output::CompleteLine& line) override {
        if (size_ == capacity_) return false;
        lines_[(head_ + size_) % lines_.size()] = line;
        ++size_;
        return true;
    }

    bool peek(queued_output::CompleteLine& line) override {
        if (size_ == 0) return false;
        line = lines_[head_];
        return true;
    }

    bool pop() override {
        if (size_ == 0) return false;
        head_ = (head_ + 1) % lines_.size();
        --size_;
        return true;
    }

    size_t size() const { return size_; }

private:
    std::array<queued_output::CompleteLine, 4> lines_{};
    size_t capacity_;
    size_t head_ = 0;
    size_t size_ = 0;
};

class FakeByteWriter final : public queued_output::IByteWriter {
public:
    size_t available_for_write() const override { return available_; }

    size_t write(const uint8_t* bytes, size_t length) override {
        const size_t count = std::min({length, available_, max_per_call_});
        output_.append(reinterpret_cast<const char*>(bytes), count);
        available_ -= count;
        return count;
    }

    void set_available(size_t value) { available_ = value; }
    void set_max_per_call(size_t value) { max_per_call_ = value; }
    bool write_atomic(const std::string& bytes) {
        if (bytes.size() > available_) return false;
        output_ += bytes;
        available_ -= bytes.size();
        return true;
    }
    const std::string& output() const { return output_; }

private:
    size_t available_ = 0;
    size_t max_per_call_ = static_cast<size_t>(-1);
    std::string output_;
};

void publish(queued_output::LinePublisher& publisher, const std::string& text) {
    publisher.write(reinterpret_cast<const uint8_t*>(text.data()), text.size());
}

std::string line_text(const queued_output::CompleteLine& line) {
    return std::string(line.bytes, line.length);
}

TEST(BoundedLineOutput, AssemblesFragmentedPrintCallsIntoCompleteJsonLines) {
    FixedLineQueue queue(4);
    queued_output::LinePublisher publisher(queue);
    publish(publisher, "{\"type\":");
    publish(publisher, "\"status\",\"ok\":");
    EXPECT_EQ(queue.size(), 0u);
    publish(publisher, "true}\r\n{\"type\":\"scan\"}\n");

    FakeByteWriter output;
    output.set_available(128);
    queued_output::BoundedLineDrainer drainer;
    EXPECT_EQ(drainer.drain(queue, output, 4), 2u);
    EXPECT_EQ(output.output(),
              "{\"type\":\"status\",\"ok\":true}\n{\"type\":\"scan\"}\n");
    EXPECT_EQ(queue.size(), 0u);
}

TEST(BoundedLineOutput, DropsWholeOversizedAndQueueFullLinesAndCountsBoth) {
    FixedLineQueue queue(1);
    queued_output::LinePublisher publisher(queue);
    publish(publisher, "first\n");
    publish(publisher, "second\n");
    EXPECT_EQ(publisher.queue_full_drops(), 1u);

    std::string oversized(queued_output::kMaxLineBytes + 1, 'x');
    oversized.push_back('\n');
    publish(publisher, oversized);
    EXPECT_EQ(publisher.oversized_line_drops(), 1u);
    EXPECT_EQ(queue.size(), 1u);

    queued_output::CompleteLine retained{};
    ASSERT_TRUE(queue.peek(retained));
    EXPECT_EQ(line_text(retained), "first\n");
    ASSERT_TRUE(queue.pop());
    publish(publisher, "recovered\n");
    ASSERT_TRUE(queue.peek(retained));
    EXPECT_EQ(line_text(retained), "recovered\n");
}

TEST(BoundedLineOutput, DrainRespectsCapacityAndPerPassLineBudget) {
    FixedLineQueue queue(4);
    queued_output::LinePublisher publisher(queue);
    publish(publisher, "one\n");
    publish(publisher, "two\n");
    publish(publisher, "three\n");
    publish(publisher, "four\n");

    queued_output::BoundedLineDrainer drainer;
    FakeByteWriter output;
    output.set_available(3);
    EXPECT_EQ(drainer.drain(queue, output, 4), 0u);
    EXPECT_TRUE(output.output().empty());
    EXPECT_EQ(queue.size(), 4u);

    output.set_available(64);
    EXPECT_EQ(drainer.drain(queue, output, 2), 2u);
    EXPECT_EQ(output.output(), "one\ntwo\n");
    EXPECT_EQ(queue.size(), 2u);
}

TEST(BoundedLineOutput, ServicesRxAndDefersJsonUntilPartialHumanLineCompletes) {
    FixedLineQueue queue(2);
    queued_output::LinePublisher publisher(queue);
    publish(publisher, "human status\n");

    queued_output::BoundedLineDrainer drainer;
    FakeByteWriter output;
    output.set_available(64);
    output.set_max_per_call(2);
    ASSERT_TRUE(output.write_atomic("{\"type\":\"metadata\"}\n"));
    EXPECT_EQ(drainer.drain(queue, output, 1), 0u);
    ASSERT_TRUE(drainer.has_pending_line());

    unsigned rx_polls = 0;
    unsigned deferred_json_attempts = 0;
    bool scan_emitted = false;
    const auto try_emit_scan = [&] {
        if (drainer.has_pending_line()) {
            ++deferred_json_attempts;
            return false;
        }
        output.set_max_per_call(64);
        return output.write_atomic("{\"type\":\"scan\"}\n");
    };
    scan_emitted = try_emit_scan();
    EXPECT_FALSE(scan_emitted);
    while (drainer.has_pending_line()) {
        ++rx_polls;  // RX remains serviced while a queued line is resumed.
        drainer.drain(queue, output, 1);
        scan_emitted = try_emit_scan();
    }

    EXPECT_GE(rx_polls, 2u);
    EXPECT_GT(deferred_json_attempts, 0u);
    EXPECT_TRUE(scan_emitted);
    EXPECT_EQ(output.output(),
              "{\"type\":\"metadata\"}\nhuman status\n{\"type\":\"scan\"}\n");
    EXPECT_EQ(queue.size(), 0u);
}

}  // namespace
