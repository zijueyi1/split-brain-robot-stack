#pragma once

#include <atomic>
#include <cstddef>
#include <linux/can.h>

namespace robot_can_gateway
{

struct StampedCanFrame {
	struct can_frame frame;
	int64_t stamp_ns;
};

// SPSC (Single Producer Single Consumer) lock-free ring buffer.
// Thread 1 (CAN reader) calls push(). Thread 2 (executor) calls pop_all().
// 256 entries = ~6KB, enough for ~300ms of burst at 770fps.
class CanFrameRing
{
public:
	static constexpr size_t CAPACITY = 256;
	static_assert((CAPACITY & (CAPACITY - 1)) == 0,
		"CAPACITY must be power of 2 for fast modulo");

	CanFrameRing()
		: head_(0)
		, tail_(0)
	{
	}

	// Push one frame with optional steady-clock receive timestamp. Called from CAN read thread only.
	// Returns false if full (frame dropped).
	bool push(const struct can_frame &frame, int64_t stamp_ns = 0)
	{
		size_t h = head_.load(std::memory_order_relaxed);
		size_t next = (h + 1) & (CAPACITY - 1);
		if (next == tail_.load(std::memory_order_acquire))
			return false;	// full
		buf_[h].frame = frame;
		buf_[h].stamp_ns = stamp_ns;
		head_.store(next, std::memory_order_release);
		return true;
	}

	// Pop up to `max` stamped frames into `out`. Returns number of frames popped.
	// Called from executor thread only.
	size_t pop_all(StampedCanFrame *out, size_t max)
	{
		size_t t = tail_.load(std::memory_order_relaxed);
		size_t h = head_.load(std::memory_order_acquire);
		size_t count = 0;

		while (t != h && count < max) {
			out[count++] = buf_[t];
			t = (t + 1) & (CAPACITY - 1);
		}

		if (count > 0)
			tail_.store(t, std::memory_order_release);

		return count;
	}

	// Pop up to `max` frames into `out`. Returns number of frames popped.
	// Called from executor thread only.
	size_t pop_all(struct can_frame *out, size_t max)
	{
		size_t t = tail_.load(std::memory_order_relaxed);
		size_t h = head_.load(std::memory_order_acquire);
		size_t count = 0;

		while (t != h && count < max) {
			out[count++] = buf_[t].frame;
			t = (t + 1) & (CAPACITY - 1);
		}

		if (count > 0)
			tail_.store(t, std::memory_order_release);

		return count;
	}

	// Number of frames currently in the buffer.
	size_t size() const
	{
		size_t h = head_.load(std::memory_order_acquire);
		size_t t = tail_.load(std::memory_order_acquire);
		return (h >= t) ? (h - t) : (CAPACITY - t + h);
	}

private:
	StampedCanFrame buf_[CAPACITY];
	std::atomic<size_t> head_;	// Thread1 writes
	std::atomic<size_t> tail_;	// Thread2 writes
};

} // namespace robot_can_gateway
