# Gapless local SD playback

## Scope

This branch implements gapless transitions for local SD playlists in `AUDIOBOOK` and `AUDIOBOOK_RECURSIVE` mode with more than one title. It is intended for the ESP32-D0WD-V3 with 16 MB flash and 8 MB physical PSRAM.

The following paths keep the existing playback implementation:

- MediaHub and other network sources
- Bluetooth source/sink operation and A2DP
- `AUDIOBOOK_LOOP`, music modes, web streams, and single-title playlists
- Playlists using repeat, sleep, play-until, or time-release modifiers
- Files whose current end requires ID3v1 post-processing

Manual navigation, announcements, speech output, seeks, and modifier changes cancel or bypass pending gapless work. These paths can produce a normal transition gap; they must not allow a prefetched title to play under the wrong playlist cookie.

MediaHub fast start is separate work and is not included here.

## Architecture

The implementation uses one active decoder and one shared PCM ring, not two complete `Audio` instances.

1. The firmware supplies the next local path and its playlist cookie before the current compressed stream ends.
2. At compressed EOF, all remaining decoder output is written to the PCM ring.
3. A marker containing the next cookie and any trailing trim length is appended at the current write index.
4. The old file and decoder are closed while the PCM ring, I2S configuration, volume, and EQ history remain alive.
5. The next file is opened and decoded into the same ring while earlier PCM drains.
6. The output side caps reads at each marker. A boundary callback is emitted only when PCM for the following title exists, so an empty queue does not cause an early playlist advance.
7. The marker FIFO holds 16 boundaries, allowing several short titles to be present in the PCM pre-roll. At final EOF, titles whose complete output was removed by trimming can be consumed without waiting for nonexistent following PCM.

Gapless playback uses a common 48 kHz, stereo, 16-bit I2S format. Source sample rates are converted before entering the ring. Decoder-driven I2S reconfiguration is suppressed while gapless mode is active. `audio_process_raw_samples()` still runs before EQ/volume and `audio_process_i2s()` afterwards; trim discard happens before those taps.

Pause freezes decoding and PCM output without clearing the pre-roll. Automatic handoff keeps `m_f_running` set so it does not resemble a user pause. Manual stop clears the queue and all markers.

The firmware receives prefetch and boundary events through a FreeRTOS queue. Boundary cookies update the playlist index, title, cover, LED, and deferred NVS state. Position reporting subtracts PCM that has been decoded but not yet played. Periodic checkpoints are suppressed while boundaries are pending.

## Codec trimming

Continuous PCM handoff and sample-accurate codec trimming are separate properties. No encoder delay is guessed when metadata is absent.

| Format | Implemented metadata handling |
| --- | --- |
| MP3 | Xing/Info LAME, Lavc, or Lavf tag: initial delay and trailing padding |
| M4A/AAC in MP4 | iTunSMPB delay/padding; `elst` media time for initial delay |
| Raw AAC/ADTS | No trim metadata available; no delay is inferred |
| Opus | `OpusHead` pre-skip and final granule position for end trim |
| WAV/FLAC | No additional encoder-delay trim |
| Vorbis | Continuous handoff, but no sample-accurate trim implementation yet |

Initial delay is discarded after conversion to the common output rate and only when playback starts at the real file beginning. Resume seeks do not discard the initial delay. Trailing padding is stored in the marker and discarded by the PCM consumer at the boundary. The final title uses an internal sentinel marker, which trims padding without emitting a playlist-transition event.

For M4A, `elst` supplies initial delay only; trailing padding requires iTunSMPB. Metadata that spans unavailable header chunks is treated as unavailable. Embedded title/cover events from a decoded-ahead title are not applied to the previous playlist entry; the playlist title is authoritative during gapless playback.

Sample-exact output still depends on decoder behavior and must be verified per codec. In particular, resampler state, MP3 decoder delay, AAC priming, and Opus end-trim semantics require PCM comparisons against a reference decoder.

## Memory budget for the selected hardware

The ESP32 maps up to 4 MB of external PSRAM into the data address space. The upper 4 MB of an 8 MB PSRAM requires the special Himem mechanism and is not used for these real-time buffers.

| Buffer | Previous | Gapless configuration |
| --- | ---: | ---: |
| Compressed input, main + reserve | 704.0 KiB | 256 KiB + 64 KiB = 320 KiB |
| Shared PCM ring | 128 KiB | 750 KiB at 48 kHz, two seconds, stereo int32 |
| Total for these two buffers | 832.0 KiB | 1070 KiB |

The net increase is approximately 238 KiB while gapless mode is active. The existing 36 KiB output buffer, 288 KiB resampling buffer, decoder state, firmware, WiFi, and Bluetooth allocations are additional. The current 80 MHz/HSPI PSRAM configuration and the 16 MB partition layout remain unchanged.

Buffers are reallocated only when switching between normal and gapless playback. Normal sources restore the original 704 KiB input and 128 KiB PCM sizes, so web streams, Bluetooth, music modes, and pause behavior do not inherit the gapless pre-roll. Automatic title handoffs perform no buffer allocation.

The actual free PSRAM and internal-RAM high-water marks must be measured after WiFi/BT initialization and after both buffer-mode switches. A build-time memory estimate is not a runtime measurement.

## Flash and NVS risks

No NVS write is performed in the audio callback. Gapless boundary position writes are deferred by five seconds and periodic checkpoints are skipped while markers are pending. This reduces, but does not eliminate, the underlying risk: when flash cache is disabled, external PSRAM is inaccessible. Core affinity alone does not solve that constraint. Flash-critical sections and NVS writes still require auditing and testing on hardware, especially during transitions and with PSRAM-resident decoder state.

`i2s_chan_config_t.auto_clear` remains enabled. The library counts logical PCM starvation periods at markers and the firmware logs them. This counter does not prove the absence of DMA underruns or inserted zero frames.

## Verification

Host tests cover marker wrap/full behavior, multiple markers, cookies, producer/consumer operation, trim boundaries, LAME, iTunSMPB, `elst` v0/v1, sample-rate conversion, and truncated metadata:

```bash
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -pthread \
  test/host/gapless_marker_queue_test.cpp \
  -o /tmp/gapless_marker_queue_test
/tmp/gapless_marker_queue_test
```

The same test is also run with `-fsanitize=address,undefined -fno-omit-frame-pointer`.

Firmware build:

```bash
pio run -e lolin_d32_pro_sdmmc_pe
```

The final build completed successfully in 807.65 seconds. Link-time usage was 55,384 of 327,680 bytes internal RAM (16.9%) and 3,570,099 of 6,553,600 bytes flash (54.5%). These values do not measure dynamic PSRAM allocation or runtime high-water marks.

A successful firmware build is not evidence of gapless playback. Hardware validation must include:

- Sample-exact PCM comparison against a reference decoder for every supported codec and sample rate
- Continuous BCLK/LRC/DOUT inspection with a logic analyzer
- Zero DMA underruns and zero inserted zero frames at every transition
- Very short titles, multiple pending markers, and a full marker FIFO
- MP3 with and without LAME tags, M4A with iTunSMPB/elst, raw AAC, Opus, WAV, and FLAC
- Resume, pause, next/previous, stop, repeat/sleep modifiers, announcements, and RFID changes
- NVS writes during transitions and flash-cache-disabled windows
- Free PSRAM/internal RAM and task high-water marks after WiFi/BT initialization
- Unchanged Bluetooth tap order and A2DP fallback behavior

## Mainline and cherry-pick guidance

`harle/dev` remains the leading base. The vendored library baseline is Joe91/ESP32-audioI2S commit `61a6f634e1e45efe1b6799bed25feb9f614b7300`; local changes are listed in `lib/ESP32-audioI2S/VENDORED.md`.

Upstream fixes can be cherry-picked individually. Conflicts in `Audio.cpp` or `Audio.h` must be resolved without reverting the marker, trim, pause, or common-output invariants. Pure helper files and host tests are isolated to make those reviews smaller. No upstream rebase or merge is required by this design.
