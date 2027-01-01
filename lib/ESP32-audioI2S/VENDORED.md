# Vendored ESP32-audioI2S

## Upstream base

- Repository: https://github.com/Joe91/ESP32-audioI2S
- Commit: `61a6f634e1e45efe1b6799bed25feb9f614b7300`
- License: GPL-3.0, see `LICENSE`

The files in `src/`, `CMakeLists.txt`, `library.json`, `library.properties`, `README.md`, and `LICENSE` were copied unchanged from this commit. Examples and `additional_info/` were not copied.

This directory replaces the former `lib_deps` reference in `platformio.ini`, so the firmware and the audio library can be developed and reviewed together on `harle/dev`-based branches.

## Local changes

The gapless implementation on this branch changes `src/Audio.cpp` and `src/Audio.h` and adds:

- `src/gapless_marker_queue.h`: PCM boundary markers, cookies, and trailing-trim positions
- `src/gapless_metadata.h`: LAME, iTunSMPB, `elst`, and sample-rate conversion helpers
- `test/host/gapless_marker_queue_test.cpp` in the firmware repository: host-side tests for those helpers

The firmware integration is in `src/AudioPlayer.cpp`. Architecture, scope, memory budget, risks, and validation requirements are documented in `docs/gapless-local-playback.md`.

The initial vendor commit `29e0071` contained no local source changes. Subsequent gapless commits must be reviewed separately from that unchanged baseline.
