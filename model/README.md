# Face detection + tracking for the STM32F765 (Haar cascade, no ML runtime)

Everything lives in `model/`; `firmware/` is untouched. Downloads, venv, builds and generated
headers are git-ignored (`model/.gitignore`).

## Status (2026-12-09): ready for first flash

| Milestone | State |
|---|---|
| 1. Converter + Python fixed-point reference | done, matches OpenCV float on the eval set |
| 2. Host C++ detector, bit-exact with the reference | done, all three cascades, full and sliced passes (ctest) |
| 3. Tracker + scheduler on host video | done, synthetic sequence tracked 103/103 frames, 0 ID switches (ctest) |
| 4. Target port | code + firmware patch done; checked against the real HAL headers with a 32-bit host compiler (ctest `target_syntax`); **not yet built with arm-none-eabi-gcc or run** |
| 5. Optimise from DWT measurements | not started, needs numbers from the board |

## Layout

```
tools/cascade_convert.py  XML (Haar old/new, LBP) -> face_cascade.h (Q-formats in its docstring)
tools/ref_detector.py     golden fixed-point detector (bit-exact contract for src/vision)
tools/fetch_eval.py       cascades + 50-image WIDER val subset (HTTP range reads) + synthetic video
tools/eval.py             recall/precision (ref / OpenCV / host) and tracking metrics
tools/fd_monitor.py       PC side: decodes the board's CDC stream, checks fps / frame time targets
src/fd_config.h           compile-time knobs (base size, buffer caps, budget)
src/platform.h            DTCM section, __USADA8 shim, DWT cycle counter
src/vision/               gray, resize, integral, detect (resumable, ROI), group
src/track/                Kalman, SAD template search, track management
src/app/app.*             scheduler, output packets, timing stats
src/app/camera_stm32.cpp  DCMI triple buffering, cache invalidate, USB CDC, main loop (target only)
host/                     runner (detect/track), unit tests, bit-exact + target syntax scripts
firmware/                 ov7670_camera.patch (integration), arm-gcc.cmake (standalone lib build)
```

## Host build and test

```sh
cd model
python3 -m venv .venv && .venv/bin/pip install numpy "opencv-python-headless<5"
.venv/bin/python tools/fetch_eval.py                    # data/cascades, data/eval, data/video
cmake -S . -B build && cmake --build build -j && (cd build && ctest)
.venv/bin/python tools/eval.py data/cascades/haarcascade_frontalface_default.xml
./build/fd_host_default track data/video out > tracks.txt && python3 tools/eval.py --track data/video/truth.txt tracks.txt
```

Results on the eval set (160x120, scale 1.25, minNeighbors 3, IoU 0.4, 63 faces):
- default: ref 0.524 recall / 1.0 precision, the same as OpenCV
- alt2: ref 0.508, OpenCV 0.476
- LBP: 0.111 (its 45 px window is too big at 160x120)

## Fixed-point contract

- Node thresholds are int32 Q24. A node goes left iff `F<<24 < thr*nf` (int64), where F is an exact integer rect sum and `nf = isqrt(A*sqsum - sum^2)`.
- Leaf values and stage thresholds are Q16.
- The integrals are uint32 with wrap-around, which is exact for window differences.
- Rect corners are flash offsets for a fixed stride of `FD_BASE_W+1`, shared by every pyramid level and ROI.

## Memory plan (default cascade, 160x120 base)

| Buffer | Size | Section | Lifetime |
|---|---|---|---|
| sum integral `g_ii` | 77.9 KB | DTCM | per pyramid level |
| hot cascade stages (9 of 25) | 14.3 KB | DTCM | static, filled at init |
| squared integral `g_sq` | 77.9 KB | SRAM | per level |
| level / work / snapshot images | 3 x 19.2 KB | SRAM | level / frame / full pass |
| grouping scratch + faces | 16.4 KB | SRAM | per pass |
| App (hits, tracks, stats), thumbnail, USB tx | ~12 KB | SRAM | static |
| camera: Y mode 3 x 19.2 KB (RGB565 mode 153.6 KB) | 57.6 KB | SRAM (caller's `frame_buffer`) | DMA |
| cascade tables | 104 KB | flash | static |

Total RAM is ~312 KB of 512 in Y mode, which is 39% headroom. RGB565 mode needs ~408 KB, just under 20% headroom.
These figures come from `nm` on the host objects. Re-check them against the linker's `--print-memory-usage` output.

## Deploying (on the machine with the board)

Needs arm-none-eabi-gcc (STM32CubeIDE/CubeCLT), CMake, Ninja, Python 3 (stdlib only for the build).
The cascade XML is downloaded at configure time if `model/data/` is empty.

```sh
git checkout face-detection
git apply model/firmware/ov7670_camera.patch      # touches firmware/ov7670_camera only
cd firmware/ov7670_camera
cmake --preset Release && cmake --build build/Release   # or Debug; fd_main is always built -O2
# check the size printout: DTCM ~93 KB, RAM (SRAM) ~240 KB, FLASH ~150 KB
# flash build/Release/ov7670_camera.elf (CubeProgrammer / st-flash / IDE), then on the PC:
pip install pyserial
python3 model/tools/fd_monitor.py --port /dev/ttyACM0 --seconds 60 --log run.bin
```

The patch makes these changes:
- **`main.c`**
  - `FD_ENABLE` hook after the PID check: `fd_ov7670_yuv_qvga()` then `fd_run()`, which never returns.
  - DCMI callback forwarding.
  - `frame_buffer` reduced to 3x160x120 and 32-byte aligned.
  - Clock: 216 MHz (HSE 16 MHz, VCO 432, P /2), voltage scale 1 with over-drive, 7 flash wait states. USB stays at 48 MHz.
  - MCO1 / XCLK = PLL/5 = 43.2 MHz.
- **`stm32f7xx_hal_msp.c`**: I2C2 clocked from HSI, so SCCB timing doesn't change with SYSCLK.
- **Linker script**
  - DTCM region and a `.dtcm_bss` section.
  - Stack 0x400 -> 0x2000. The measured worst path is about 3.5 KB.
  - `.sram` moved before the heap/stack check. Previously the check ignored the camera buffer, which is a latent overlap bug.
- **`CMakeLists.txt`**: `option(FD_FACE_DETECT ON)` adds `model/` and links `fd_main`. Set it OFF to get the original camera test firmware.

If CubeMX regenerates the project, it overwrites the clock and I2C changes outside the USER CODE blocks. Make the same changes in the `.ioc`:
- SYSCLK 216 MHz
- over-drive on
- MCO1 PLLCLK /5
- I2C2 clock = HSI

### Bring-up checklist

1. **Boots, USB enumerates.** You should see the "Starting face detection" text, followed by binary packets (`fd_monitor.py` prints frames).
2. **Frame rate.** The first `T` report comes after 500 frames, about 20 s. Its `fps=` field must be ≥ 24.
   - If it's below 24, the sensor is the limit, so check the capture `avg`. Adjust CLKRC (0x11) and DBLV (0x6B) in `fd_ov7670_yuv_qvga`.
3. **Image sanity.** If nothing is ever detected, the DCMI may be latching chroma instead of luma. Rebuild with `-DFD_CAM_Y_BYTE=DCMI_OEBS_EVEN`.
   - A frame dump mode is not implemented. If needed, temporarily send `g_buf[idx]` (19,200 B) over CDC.
4. **Timing.** `total max` must be ≤ 41666 µs and `over_budget` 0. `fd_monitor.py` exits 0 only if every report passes.
5. **Face acquisition.** Walk into view at 0.5–2 m and watch the time until a track ID appears. The target is ≤ 250 ms, about 6 frames at 24 fps.
6. **Send back for tuning:** `run.bin` and the `T` reports.

Fallback: if the YUV setup fails, build with `-DFD_CAM_YUV_DECIM=0`. This uses RGB565 QVGA with CPU conversion and needs the full 153.6 KB `frame_buffer`. In that mode, change the `#ifdef FD_ENABLE` buffer size in `main.c`.

### What was verified here, and what wasn't

- Verified:
  - Every target source parses against the CubeMX HAL/CMSIS headers in 32-bit mode with `-Wall -Wextra -Werror`.
  - The patched `main.c` and `msp.c` parse with `FD_ENABLE`.
  - The patch applies with `git apply --check`, and CRLF line endings are preserved.
  - The packet format round-trips through `fd_monitor.py`.
- Not verified:
  - ARM code generation and linking.
  - Real cycle counts.
  - OV7670 register behaviour (the values come from the Linux driver's QVGA/YUV tables).
  - Actual SRAM/DTCM placement.

## Next steps (after the first board run)

1. Optimise from the DWT numbers only, reporting cycles before and after each change. Candidates:
   - stump fast path with a 32-bit compare instead of int64
   - packing hot nodes AoS
   - `FD_HOT_BYTES`
   - `FD_STAGES` truncation
   - step sizes
2. Tune using real video of 1–3 faces at 0.5–2 m:
   - `detect_every`, `motion_thr` and `minNeighbors`
   - At 160x120 the minimum face is 24 px (48 px in QVGA). With a ~25° lens that is ≈2 m; wider lenses need a 320x240 base, which needs band integrals.
3. Known gap: under very tight budgets (host `--budget-us 150`) acquisition is slow. Sliced passes are motion-compensated (`mark_snapshot`), but tentative tracks spawned from stale detections should be checked with a template match before confirming.

## Tuning knobs

- **Runtime:** `DetectParams` (scale_q16, step_small/big, min/max_size, min_neighbors, max_stages), `TrackParams` (confirm_hits, max_misses, iou_pct, max_sad, Kalman noise), `SchedParams` (detect_every, motion_thr, force_every, roi, budget/reserve).
- **Build:** CMake `FD_CASCADE`, `FD_STAGES`, `FD_BASE_W/H`, `FD_HOT_BYTES`.
