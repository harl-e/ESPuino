#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

struct GaplessMarker {
	size_t index = 0;
	uint32_t cookie = 0;
	size_t skipBefore = 0;
};

inline size_t gaplessMarkerDistance(size_t readIndex, size_t markerIndex, size_t capacity) {
	if (readIndex == markerIndex) {
		return 0;
	}
	if (markerIndex > readIndex) {
		return markerIndex - readIndex;
	}
	return capacity - readIndex + markerIndex;
}

inline size_t gaplessMarkerBoundaryIndex(const GaplessMarker &marker, size_t capacity) {
	const size_t skip = marker.skipBefore % capacity;
	return (marker.index + capacity - skip) % capacity;
}

inline bool gaplessMarkerCanConsume(const GaplessMarker &marker, size_t filled, bool allowEmpty) {
	if (filled < marker.skipBefore) {
		return false;
	}
	return marker.cookie == UINT32_MAX || allowEmpty || filled > marker.skipBefore;
}

template <size_t Capacity = 16>
class GaplessMarkerQueue {
	static_assert(Capacity > 0, "Capacity must be greater than zero");

public:
	bool push(size_t index, uint32_t cookie, size_t skipBefore = 0) {
		const size_t tail = m_tail.load(std::memory_order_relaxed);
		const size_t head = m_head.load(std::memory_order_acquire);
		if (tail - head >= Capacity) {
			return false;
		}
		m_markers[tail % Capacity] = {index, cookie, skipBefore};
		m_tail.store(tail + 1, std::memory_order_release);
		return true;
	}

	bool empty() const {
		return m_head.load(std::memory_order_acquire) == m_tail.load(std::memory_order_acquire);
	}

	size_t size() const {
		return m_tail.load(std::memory_order_acquire) - m_head.load(std::memory_order_acquire);
	}

	GaplessMarker front() const {
		const size_t head = m_head.load(std::memory_order_acquire);
		return m_markers[head % Capacity];
	}

	bool popIf(size_t index, uint32_t &cookie) {
		const size_t head = m_head.load(std::memory_order_relaxed);
		const size_t tail = m_tail.load(std::memory_order_acquire);
		if (head == tail || m_markers[head % Capacity].index != index) {
			return false;
		}
		cookie = m_markers[head % Capacity].cookie;
		m_head.store(head + 1, std::memory_order_release);
		return true;
	}

	void reset() {
		m_head.store(0, std::memory_order_release);
		m_tail.store(0, std::memory_order_release);
	}

private:
	std::array<GaplessMarker, Capacity> m_markers {};
	std::atomic<size_t> m_head {0};
	std::atomic<size_t> m_tail {0};
};
