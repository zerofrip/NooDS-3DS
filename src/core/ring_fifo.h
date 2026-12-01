// Ring buffer with the part of std::deque's interface the geometry FIFO uses (push_back, pop_front, front, [], size, empty, clear).
// The storage is a power of two and only grows (doubling) when full, so the steady state allocates nothing.
#pragma once

#include <cstdint>
#include <cstring>
#include <vector>

template <typename T> class RingFifo {
public:
    typedef T value_type;

    RingFifo(): buf(512) {}

    uint32_t size() const { return count; }
    bool empty() const { return count == 0; }
    T &front() { return buf[head]; }
    T &operator[](uint32_t i) { return buf[(head + i) & (buf.size() - 1)]; }
    void clear() { head = count = 0; }

    void push_back(const T &value) {
        if (count == buf.size()) grow();
        buf[(head + count) & (buf.size() - 1)] = value;
        count++;
    }

    void pop_front() {
        head = (head + 1) & (buf.size() - 1);
        count--;
    }

private:
    std::vector<T> buf;
    uint32_t head = 0, count = 0;

    void grow() {
        std::vector<T> next(buf.size() * 2);
        for (uint32_t i = 0; i < count; i++) next[i] = (*this)[i];
        buf.swap(next);
        head = 0;
    }
};
