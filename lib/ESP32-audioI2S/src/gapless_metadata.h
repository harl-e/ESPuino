#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

struct GaplessTrimMetadata {
	uint32_t delaySamples = 0;
	uint32_t paddingSamples = 0;
	bool delayValid = false;
	bool paddingValid = false;
};

inline uint32_t gaplessScaleSamples(uint64_t samples, uint32_t sourceRate, uint32_t outputRate) {
	if (sourceRate == 0 || outputRate == 0 || sourceRate == outputRate) {
		return static_cast<uint32_t>(samples);
	}
	return static_cast<uint32_t>((samples * outputRate + sourceRate / 2) / sourceRate);
}

inline uint32_t gaplessReadBE32(const uint8_t *data) {
	return (static_cast<uint32_t>(data[0]) << 24) | (static_cast<uint32_t>(data[1]) << 16) | (static_cast<uint32_t>(data[2]) << 8) | data[3];
}

inline uint64_t gaplessReadBE64(const uint8_t *data) {
	uint64_t value = 0;
	for (size_t i = 0; i < 8; ++i) {
		value = (value << 8) | data[i];
	}
	return value;
}

inline bool gaplessParseLameTag(const uint8_t *data, size_t len, size_t xingPos, GaplessTrimMetadata &trim) {
	if (!data || xingPos > len || len - xingPos < 144) {
		return false;
	}
	const size_t lame = xingPos + 120;
	if (std::memcmp(data + lame, "LAME", 4) != 0 && std::memcmp(data + lame, "Lavc", 4) != 0 && std::memcmp(data + lame, "Lavf", 4) != 0) {
		return false;
	}
	const uint8_t *packed = data + lame + 21;
	trim.delaySamples = (static_cast<uint32_t>(packed[0]) << 4) | (packed[1] >> 4);
	trim.paddingSamples = (static_cast<uint32_t>(packed[1] & 0x0F) << 8) | packed[2];
	trim.delayValid = true;
	trim.paddingValid = true;
	return true;
}

inline int gaplessHexDigit(uint8_t value) {
	if (value >= '0' && value <= '9') {
		return value - '0';
	}
	if (value >= 'a' && value <= 'f') {
		return value - 'a' + 10;
	}
	if (value >= 'A' && value <= 'F') {
		return value - 'A' + 10;
	}
	return -1;
}

inline bool gaplessParseHex8(const uint8_t *data, uint32_t &value) {
	value = 0;
	for (size_t i = 0; i < 8; ++i) {
		const int digit = gaplessHexDigit(data[i]);
		if (digit < 0) {
			return false;
		}
		value = (value << 4) | static_cast<uint32_t>(digit);
	}
	return true;
}

inline bool gaplessParseITunSMPB(const uint8_t *data, size_t len, GaplessTrimMetadata &trim) {
	if (!data) {
		return false;
	}
	for (size_t i = 0; i + 8 <= len; ++i) {
		if (std::memcmp(data + i, "iTunSMPB", 8) != 0) {
			continue;
		}
		for (size_t j = i + 8; j + 26 <= len; ++j) {
			uint32_t first = 0;
			uint32_t delay = 0;
			uint32_t padding = 0;
			if (!gaplessParseHex8(data + j, first) || data[j + 8] != ' ' || !gaplessParseHex8(data + j + 9, delay) || data[j + 17] != ' ' || !gaplessParseHex8(data + j + 18, padding)) {
				continue;
			}
			(void) first;
			trim.delaySamples = delay;
			trim.paddingSamples = padding;
			trim.delayValid = true;
			trim.paddingValid = true;
			return true;
		}
	}
	return false;
}

inline bool gaplessParseElst(const uint8_t *data, size_t len, int64_t &mediaTime) {
	if (!data) {
		return false;
	}
	for (size_t i = 4; i + 24 <= len; ++i) {
		if (std::memcmp(data + i, "elst", 4) != 0) {
			continue;
		}
		const size_t atom = i - 4;
		const uint32_t atomSize = gaplessReadBE32(data + atom);
		if (atomSize < 28 || atomSize > len - atom) {
			continue;
		}
		const uint8_t version = data[i + 4];
		if (gaplessReadBE32(data + i + 8) == 0) {
			continue;
		}
		if (version == 0) {
			mediaTime = static_cast<int32_t>(gaplessReadBE32(data + i + 16));
			return true;
		}
		if (version == 1 && i + 32 <= len && atomSize >= 36) {
			mediaTime = static_cast<int64_t>(gaplessReadBE64(data + i + 20));
			return true;
		}
	}
	return false;
}
