#pragma once

#include <cstddef>
#include <cstring>

namespace lidar {

// Holds at most one protocol line for a non-blocking socket. A line that the
// socket only partly accepted is finished before another is loaded, so the
// wire never carries a torn line; callers drop newer frames while busy()
// instead of queueing them.
template <size_t Capacity>
class LineOutbox {
public:
    bool load(const char* data, size_t length) {
        if (busy() || length == 0 || length > Capacity) return false;
        std::memcpy(buffer_, data, length);
        length_ = length;
        sent_ = 0;
        return true;
    }
    bool busy() const { return sent_ < length_; }
    // sink(const char*, size_t) returns how many bytes the socket took now.
    template <class Sink>
    void flush(Sink&& sink) {
        while (busy()) {
            const size_t taken = sink(buffer_ + sent_, length_ - sent_);
            if (taken == 0) return;
            sent_ += taken;
        }
    }
    void clear() { length_ = sent_ = 0; }

private:
    char buffer_[Capacity]{};
    size_t length_ = 0, sent_ = 0;
};

}  // namespace lidar
