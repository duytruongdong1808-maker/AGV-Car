#pragma once

#include <cstdarg>
#include <cstddef>
#include <cstdio>

namespace diagnostic {

// Serial records are discarded as a whole on overflow; no heap allocation or
// truncated JSON is permitted. Also used for the bounded HTTP resource object.
class BoundedJsonWriter {
public:
    BoundedJsonWriter(char* data, size_t capacity)
        : data_(data), capacity_(capacity), ok_(data != nullptr && capacity != 0) {}

    void append(const char* format, ...) {
        if (!ok_) return;
        va_list args;
        va_start(args, format);
        const int count = vsnprintf(data_ + size_, capacity_ - size_, format, args);
        va_end(args);
        if (count < 0 || static_cast<size_t>(count) >= capacity_ - size_) ok_ = false;
        else size_ += static_cast<size_t>(count);
    }

    size_t size() const { return ok_ ? size_ : 0; }

private:
    char* data_;
    size_t capacity_, size_ = 0;
    bool ok_;
};

}  // namespace diagnostic
