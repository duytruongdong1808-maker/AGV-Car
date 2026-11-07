#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>

// Fixed-capacity, complete-line output for producers that must not write USB
// directly. Each producer owns one LinePublisher; only the USB task drains
// the shared queue.
namespace queued_output {

constexpr size_t kMaxLineBytes = 256;

struct CompleteLine {
    uint16_t length = 0;  // Includes the terminating '\n'.
    char bytes[kMaxLineBytes + 1]{};
};

class ILineQueue {
public:
    virtual ~ILineQueue() = default;
    virtual bool try_push(const CompleteLine& line) = 0;
    virtual bool peek(CompleteLine& line) = 0;
    virtual bool pop() = 0;
};

class LinePublisher {
public:
    explicit LinePublisher(ILineQueue& queue) : queue_(queue) {}

    // Bytes are accepted even when a line must be dropped so Print callers
    // can finish their formatting operation. Drops are counted per producer.
    size_t write(uint8_t byte) {
        if (byte == '\r') return 1;
        if (byte == '\n') {
            publish_line();
            return 1;
        }
        if (discarding_oversized_line_) return 1;
        if (used_ == kMaxLineBytes) {
            used_ = 0;
            discarding_oversized_line_ = true;
            return 1;
        }
        pending_[used_++] = static_cast<char>(byte);
        return 1;
    }

    size_t write(const uint8_t* bytes, size_t length) {
        if (bytes == nullptr && length != 0) return 0;
        for (size_t i = 0; i < length; ++i) write(bytes[i]);
        return length;
    }

    uint32_t queue_full_drops() const {
        return queue_full_drops_.load(std::memory_order_relaxed);
    }
    uint32_t oversized_line_drops() const {
        return oversized_line_drops_.load(std::memory_order_relaxed);
    }

private:
    // Each builder has one producer; atomic publication permits telemetry
    // reads from the USB task without sharing the producer's mutable buffer.
    static void record_drop(std::atomic<uint32_t>& counter) {
        const uint32_t value = counter.load(std::memory_order_relaxed);
        if (value != UINT32_MAX) counter.store(value + 1, std::memory_order_relaxed);
    }

    void publish_line() {
        if (discarding_oversized_line_) {
            record_drop(oversized_line_drops_);
        } else {
            CompleteLine line{};
            line.length = static_cast<uint16_t>(used_ + 1);
            for (size_t i = 0; i < used_; ++i) line.bytes[i] = pending_[i];
            line.bytes[used_] = '\n';
            if (!queue_.try_push(line)) record_drop(queue_full_drops_);
        }
        used_ = 0;
        discarding_oversized_line_ = false;
    }

    ILineQueue& queue_;
    char pending_[kMaxLineBytes]{};
    size_t used_ = 0;
    bool discarding_oversized_line_ = false;
    std::atomic<uint32_t> queue_full_drops_{0};
    std::atomic<uint32_t> oversized_line_drops_{0};
};

class IByteWriter {
public:
    virtual ~IByteWriter() = default;
    virtual size_t available_for_write() const = 0;
    virtual size_t write(const uint8_t* bytes, size_t length) = 0;
};

// Retains a partially accepted line at the queue head. The caller supplies
// its per-pass line budget; backpressure never causes a blocking write here.
class BoundedLineDrainer {
public:
    bool has_pending_line() const { return active_; }

    size_t drain(ILineQueue& queue, IByteWriter& output, size_t max_lines) {
        size_t completed = 0;
        while (completed < max_lines) {
            if (!active_) {
                if (!queue.peek(active_line_)) break;
                active_ = true;
                offset_ = 0;
                if (active_line_.length == 0 ||
                    active_line_.length > sizeof(active_line_.bytes)) {
                    if (!queue.pop()) break;
                    active_ = false;
                    continue;
                }
            }

            const size_t remaining = active_line_.length - offset_;
            if (output.available_for_write() < remaining) break;
            const size_t written = output.write(
                reinterpret_cast<const uint8_t*>(active_line_.bytes + offset_), remaining);
            if (written > remaining) break;
            offset_ += written;
            if (offset_ != active_line_.length) break;
            if (!queue.pop()) break;
            active_ = false;
            offset_ = 0;
            ++completed;
        }
        return completed;
    }

private:
    CompleteLine active_line_{};
    size_t offset_ = 0;
    bool active_ = false;
};

}  // namespace queued_output

#ifdef ARDUINO

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

namespace queued_output {

class FreeRtosLineQueue final : public ILineQueue {
public:
    void configure(QueueHandle_t queue) { queue_ = queue; }
    bool ready() const { return queue_ != nullptr; }

    bool try_push(const CompleteLine& line) override {
        return ready() && xQueueSend(queue_, &line, 0) == pdTRUE;
    }
    bool peek(CompleteLine& line) override {
        return ready() && xQueuePeek(queue_, &line, 0) == pdTRUE;
    }
    bool pop() override {
        CompleteLine ignored{};
        return ready() && xQueueReceive(queue_, &ignored, 0) == pdTRUE;
    }

private:
    QueueHandle_t queue_ = nullptr;
};

class QueuePrint final : public Print {
public:
    explicit QueuePrint(ILineQueue& queue) : publisher_(queue) {}

    size_t write(uint8_t byte) override { return publisher_.write(byte); }
    size_t write(const uint8_t* bytes, size_t length) override {
        return publisher_.write(bytes, length);
    }
    uint32_t queue_full_drops() const { return publisher_.queue_full_drops(); }
    uint32_t oversized_line_drops() const {
        return publisher_.oversized_line_drops();
    }

private:
    LinePublisher publisher_;
};

// The control task keeps Serial RX semantics while all writes become queued
// complete lines for the core-0 USB owner. flush() is intentionally a no-op:
// enqueuing a newline commits a line, and cross-core USB flushes are forbidden.
class QueuedSerialStream final : public Stream {
public:
    QueuedSerialStream(Stream& input, QueuePrint& output)
        : input_(input), output_(output) {}

    int available() override { return input_.available(); }
    int read() override { return input_.read(); }
    int peek() override { return input_.peek(); }
    void flush() override {}
    size_t write(uint8_t byte) override { return output_.write(byte); }
    size_t write(const uint8_t* bytes, size_t length) override {
        return output_.write(bytes, length);
    }

private:
    Stream& input_;
    QueuePrint& output_;
};

class PrintByteWriter final : public IByteWriter {
public:
    explicit PrintByteWriter(Print& output) : output_(output) {}

    size_t available_for_write() const override {
        const int available = output_.availableForWrite();
        // HWCDC accepts the first chunk only when its ring has strictly more
        // space than the requested write size; keep one byte of margin.
        return available > 1 ? static_cast<size_t>(available - 1) : 0;
    }
    size_t write(const uint8_t* bytes, size_t length) override {
        return output_.write(bytes, length);
    }

private:
    Print& output_;
};

}  // namespace queued_output

#endif  // ARDUINO
