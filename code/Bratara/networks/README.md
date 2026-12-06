# networks/ (trained networks, exactly as exported by the notebooks)

Do not edit these files. Re-export from the notebook and replace the folder.
Both networks are built into the bracelet firmware, each through a fixed-point port
(`src/model/fall_net_q.cpp`, `src/model/scream_net_q.cpp` + `src/audio/scream_front.cpp`). The `.ino` sketches are the
notebooks' standalone demos, kept for reference only.

## Cost on the ESP32-C3 (single core, 160 MHz, no FPU)

Measured with `tools/c3_bench` in Espressif's QEMU (ESP32-C3 machine) with
instruction counting. Real time is at least instructions / 160 MHz; flash-cache
misses make it slower.

| network | instructions / window | real time (≥) | must run every | fits? |
|---|---|---|---|---|
| fall, notebook float code | 162.7 M | 1.02 s | 0.2 s (`FALL_STEP` 5) | no |
| fall, **firmware fixed-point port** | **6.2 M** | **39 ms** | 0.2 s | **yes**, ~20–30 % CPU |
| scream, notebook float code | 448 M | 2.8 s | 0.5 s (`SCREAM_STEP`) | no |
| scream, **firmware** (streaming spectrogram + fixed-point network) | **15.0 M per s of audio + 24.5 M per window** | **≥ 94 ms/s + ≥ 153 ms** | 0.5 s | **yes**: ~10 % CPU always, ~30 % more while it is loud |

All three gave the notebook's results on the emulated chip (8/8 fall windows,
4/4 scream windows, fall recording alarm on sample 129).

## Fall network: what the firmware does

`bratara/src/model/fall_net_q.cpp` runs the same network with integer
convolutions (12-bit weights and activations, int32 sums). It rebuilds the
integer weights from `fall_model.h` at boot, so a re-export needs no other change.
Against the float code on the notebook's data it differs by at most 0.0023
in probability and alarms on the same sample. `bratara_equiv` re-checks all of
this on the board and also runs the notebook's float code as the reference.

Contract taken from `fall_model.h` (and static_asserted in the firmware):
25 Hz, 80-sample window (3.2 s), step 5, threshold 0.91, 2 windows in a row,
±16 g / ±2000 dps, **left wrist**, any orientation (no mirroring).

## Scream network: how it fits (and why it did not before)

The firmware builds the log-mel spectrogram while the audio arrives (integer FFT every
20 ms, mel energies in a 64-frame ring) and runs the convolutions in integers with
per-channel scales. It gives the notebook's results: 4/4 test windows within 0.0003,
the test recording alarms on sample 23999 like the notebook (`make -C tools/host_tests scream`).
The microphone is a KY-038 on GPIO1, read by DMA together with the pulse sensor.

What follows is the original analysis of the float code.

1. **No microphone** on the bracelet (the brief's pin table has none; the sketch
   wants an INMP441 on I2S).
2. **Too slow for this chip**: ≥ 2.8 s per 1 s window, but a window is due every
   0.5 s. `ScreamDetector::process()` resets its consecutive-window counter
   whenever it falls behind, so on a C3 it could never raise an alarm.
   The sketch itself says it needs a two-core board.

Ways forward (needs a decision from the team):
- run it on an ESP32-S3 (two cores, FPU), for example an ESP32-S3 SuperMini
  as the bracelet, or a separate audio node;
- or have the notebook export a smaller / int8 version and re-measure with
  `tools/c3_bench`;
- in both cases, choose I2S pins. On the C3 only GPIO1, GPIO5 and GPIO21 are left free,
  and GPIO21 carries the boot log.
