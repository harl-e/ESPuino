#include "../../lib/ESP32-audioI2S/src/gapless_marker_queue.h"

#include "../../lib/ESP32-audioI2S/src/gapless_metadata.h"

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

void expect(bool condition, const char *message) {
	if (!condition) {
		std::cerr << message << '\n';
		std::exit(1);
	}
}

void testDistances() {
	expect(gaplessMarkerDistance(10, 10, 64) == 0, "empty distance");
	expect(gaplessMarkerDistance(10, 20, 64) == 10, "linear distance");
	expect(gaplessMarkerDistance(60, 5, 64) == 9, "wrapped distance");
}

void testFifoWrapFullAndCookies() {
	GaplessMarkerQueue<4> queue;
	expect(queue.empty(), "new queue must be empty");
	expect(queue.push(100, 1), "first push");
	expect(queue.push(200, 2), "second push");

	uint32_t cookie = 0;
	expect(!queue.popIf(201, cookie), "wrong index must not pop");
	expect(queue.popIf(100, cookie) && cookie == 1, "first cookie");
	expect(queue.push(300, 3), "third push");
	expect(queue.push(400, 4), "fourth push");
	expect(queue.push(500, 5), "wrapped push");
	expect(!queue.push(600, 6), "full queue must reject push");
	expect(queue.size() == 4, "full queue size");

	expect(queue.popIf(200, cookie) && cookie == 2, "second cookie");
	expect(queue.popIf(300, cookie) && cookie == 3, "third cookie");
	expect(queue.popIf(400, cookie) && cookie == 4, "fourth cookie");
	expect(queue.popIf(500, cookie) && cookie == 5, "fifth cookie");
	expect(queue.empty(), "drained queue");
}

void testMultipleMarkersAtSameIndex() {
	GaplessMarkerQueue<4> queue;
	expect(queue.push(42, 10), "first zero-length marker");
	expect(queue.push(42, 11), "second zero-length marker");
	uint32_t cookie = 0;
	expect(queue.popIf(42, cookie) && cookie == 10, "first zero-length cookie");
	expect(queue.popIf(42, cookie) && cookie == 11, "second zero-length cookie");
	expect(queue.empty(), "zero-length markers drained");
}

void testReset() {
	GaplessMarkerQueue<4> queue;
	queue.push(1, 7);
	queue.push(2, 8);
	queue.reset();
	expect(queue.empty() && queue.size() == 0, "reset queue");
	expect(queue.push(3, 9), "push after reset");
	uint32_t cookie = 0;
	expect(queue.popIf(3, cookie) && cookie == 9, "cookie after reset");
}

void writeBE32(std::vector<uint8_t> &data, size_t pos, uint32_t value) {
	data[pos] = value >> 24;
	data[pos + 1] = value >> 16;
	data[pos + 2] = value >> 8;
	data[pos + 3] = value;
}

void writeBE64(std::vector<uint8_t> &data, size_t pos, uint64_t value) {
	for (size_t i = 0; i < 8; ++i) {
		data[pos + i] = value >> ((7 - i) * 8);
	}
}

void testTrimMarkerBoundaries() {
	const GaplessMarker linear {5, 7, 3};
	const GaplessMarker wrapped {1, 8, 3};
	expect(gaplessMarkerBoundaryIndex(linear, 16) == 2, "linear trim boundary");
	expect(gaplessMarkerBoundaryIndex(wrapped, 16) == 14, "wrapped trim boundary");
	const GaplessMarker real {100, 1, 20};
	const GaplessMarker finalMarker {100, UINT32_MAX, 20};
	expect(!gaplessMarkerCanConsume(real, 20, false), "real marker consumed without next PCM");
	expect(gaplessMarkerCanConsume(real, 20, true), "empty final title blocked");
	expect(gaplessMarkerCanConsume(real, 22, false), "real marker with next PCM blocked");
	expect(gaplessMarkerCanConsume(finalMarker, 20, false), "final sentinel requires next PCM");
	expect(!gaplessMarkerCanConsume(real, 18, true), "marker consumed beyond available PCM");
	GaplessMarkerQueue<4> queue;
	expect(queue.push(100, 42, 20), "push trim marker");
	expect(queue.front().skipBefore == 20, "stored trim length");
	uint32_t cookie = 0;
	expect(queue.popIf(100, cookie) && cookie == 42, "trim marker cookie");
}

void testLameMetadata() {
	std::vector<uint8_t> data(256, 0);
	constexpr size_t xing = 40;
	constexpr size_t lame = xing + 120;
	std::memcpy(data.data() + lame, "LAME3.100", 9);
	constexpr uint32_t delay = 0x123;
	constexpr uint32_t padding = 0xABC;
	data[lame + 21] = delay >> 4;
	data[lame + 22] = ((delay & 0x0F) << 4) | (padding >> 8);
	data[lame + 23] = static_cast<uint8_t>(padding);
	GaplessTrimMetadata trim;
	expect(gaplessParseLameTag(data.data(), data.size(), xing, trim), "LAME tag not parsed");
	expect(trim.delayValid && trim.paddingValid && trim.delaySamples == delay && trim.paddingSamples == padding, "LAME trim values");
	expect(!gaplessParseLameTag(data.data(), 32, xing, trim), "truncated LAME tag accepted");
}

void testITunSMPBMetadata() {
	const std::string values = "00000000 00000840 000001C0 00000000002F8A00";
	std::vector<uint8_t> data(24 + values.size(), 0);
	std::memcpy(data.data(), "iTunSMPB", 8);
	std::memcpy(data.data() + 24, values.data(), values.size());
	GaplessTrimMetadata trim;
	expect(gaplessParseITunSMPB(data.data(), data.size(), trim), "iTunSMPB not parsed");
	expect(trim.delaySamples == 0x840 && trim.paddingSamples == 0x1C0, "iTunSMPB trim values");
	expect(!gaplessParseITunSMPB(data.data(), 12, trim), "truncated iTunSMPB accepted");
}

void testElstMetadata() {
	std::vector<uint8_t> v0(28, 0);
	writeBE32(v0, 0, v0.size());
	std::memcpy(v0.data() + 4, "elst", 4);
	writeBE32(v0, 12, 1);
	writeBE32(v0, 20, 1105);
	int64_t mediaTime = 0;
	expect(gaplessParseElst(v0.data(), v0.size(), mediaTime) && mediaTime == 1105, "elst v0 media time");

	std::vector<uint8_t> v1(36, 0);
	writeBE32(v1, 0, v1.size());
	std::memcpy(v1.data() + 4, "elst", 4);
	v1[8] = 1;
	writeBE32(v1, 12, 1);
	writeBE64(v1, 24, 0x123456789ULL);
	expect(gaplessParseElst(v1.data(), v1.size(), mediaTime) && mediaTime == 0x123456789LL, "elst v1 media time");
	expect(!gaplessParseElst(v1.data(), 20, mediaTime), "truncated elst accepted");
}

void testSampleScaling() {
	expect(gaplessScaleSamples(1105, 44100, 48000) == 1203, "sample rate conversion");
	expect(gaplessScaleSamples(1105, 48000, 48000) == 1105, "identity sample rate conversion");
	expect(gaplessScaleSamples(100, 0, 48000) == 100, "zero source rate guard");
}

void testSingleProducerSingleConsumer() {
	constexpr size_t count = 20000;
	GaplessMarkerQueue<16> queue;
	std::atomic<bool> done {false};
	std::atomic<bool> failed {false};

	std::thread producer([&]() {
		for (size_t i = 0; i < count; ++i) {
			while (!queue.push(i, static_cast<uint32_t>(i + 1))) {
				std::this_thread::yield();
			}
		}
		done.store(true, std::memory_order_release);
	});

	std::thread consumer([&]() {
		size_t expected = 0;
		uint32_t cookie = 0;
		while (expected < count) {
			if (queue.empty()) {
				if (done.load(std::memory_order_acquire)) {
					failed.store(true, std::memory_order_release);
					break;
				}
				std::this_thread::yield();
				continue;
			}
			if (queue.front().index != expected || !queue.popIf(expected, cookie) || cookie != expected + 1) {
				failed.store(true, std::memory_order_release);
				break;
			}
			++expected;
		}
	});

	producer.join();
	consumer.join();
	expect(!failed.load(std::memory_order_acquire), "concurrent FIFO mismatch");
	expect(queue.empty(), "concurrent queue must be drained");
}

}

int main() {
	testDistances();
	testFifoWrapFullAndCookies();
	testMultipleMarkersAtSameIndex();
	testReset();
	testTrimMarkerBoundaries();
	testLameMetadata();
	testITunSMPBMetadata();
	testElstMetadata();
	testSampleScaling();
	testSingleProducerSingleConsumer();
	std::cout << "gapless_marker_queue_test: all tests passed\n";
	return 0;
}
