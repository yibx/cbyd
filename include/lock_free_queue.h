#ifndef LOCK_FREE_QUEUE_H
#define LOCK_FREE_QUEUE_H

#include <mutex>
#include <utility>
#include <vector>
#include <stdexcept>

// Thread-safe bounded ring buffer. The mutex also protects producer-side drop-oldest use.
template <typename T>
class LockFreeRingQueue {
public:
    explicit LockFreeRingQueue(size_t capacity)
        : capacity_(capacity), buffer_(capacity), head_(0), tail_(0), size_(0) {
        if (capacity == 0) throw std::invalid_argument("Queue capacity must be greater than 0");
    }

    bool enqueue(const T& data) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (size_ >= capacity_ - 1) {
            return false;
        }
        buffer_[tail_] = data;
        tail_ = (tail_ + 1) % capacity_;
        ++size_;
        return true;
    }

    bool dequeue(T& data) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (size_ == 0) {
            return false;
        }
        data = std::move(buffer_[head_]);
        buffer_[head_] = T{};
        head_ = (head_ + 1) % capacity_;
        --size_;
        return true;
    }

    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return size_;
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return size_ == 0;
    }

    bool full() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return size_ >= capacity_ - 1;
    }

private:
    const size_t capacity_;
    std::vector<T> buffer_;
    mutable std::mutex mutex_;
    size_t head_;
    size_t tail_;
    size_t size_;
};

#endif