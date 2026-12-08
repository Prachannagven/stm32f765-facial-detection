# Face detection + tracking for the STM32F765 (Haar cascade, no ML runtime)

Everything lives in `model/`; `firmware/` is untouched. Downloads, venv, builds and generated
headers are git-ignored (`model/.gitignore`).

## Status (paused 2026-12-08)

| Milestone | State |
|---|---|
| 1. Converter + Python fixed-point reference | done, matches OpenCV float on the eval set |
| 2. Host C++ detector, bit-exact with the reference | done, all three cascades, full and sliced passes (ctest) |
| 3. Tracker + scheduler on host video | done, synthetic sequence tracked 103/103 frames, 0 ID switches |
| 4. Target port | glue written (`src/app/camera_stm32.cpp`), **never compiled or run** (no arm-none-eabi-gcc on this machine) |
| 5. Optimise from DWT measurements | not started |

## Layout

```
tools/cascade_convert.py  XML (Haar old/new, LBP) -> face_cascade.h (Q-formats in its docstring)
tools/ref_detector.py     golden fixed-point detector (bit-exact contract for src/vision)
tools/fetch_eval.py       cascades + 50-image WIDER val subset (HTTP range reads) + synthetic video
tools/eval.py             recall/precision (ref / OpenCV / host) and tracking metrics
src/fd_config.h           compile-time knobs (base size, buffer caps, budget)
src/platform.h            DTCM section, __USADA8 shim, DWT cycle counter
src/vision/               gray, resize, integral, detect (resumable, ROI), group
src/track/                Kalman, SAD template search, track management
src/app/app.*             scheduler, output packets, timing stats
src/app/camera_stm32.cpp  DCMI triple buffering, cache invalidate, USB CDC, main loop (target only)
host/                     runner (detect/track), unit tests, bit-exact script
firmware/                 arm-gcc toolchain file, linker snippet for .dtcm_bss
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
These figures come from `nm` on the host objects; re-check with `arm-none-eabi-size` once the target builds.

## Target integration (to do, untested)

1. Linker: add a DTCM region and `firmware/fd_sections.ld`. Otherwise define `FD_NO_DTCM`.
2. Raise `_Min_Stack_Size` from 0x400 to at least 0x2000.
3. CMake: `add_subdirectory(../../model model)` then link `fd_main`. The CubeMX toolchain applies.
   - Standalone build: `cmake -S model -B build-arm -DCMAKE_TOOLCHAIN_FILE=model/firmware/arm-gcc.cmake`.
4. Forward `HAL_DCMI_FrameEventCallback` to `fd_dcmi_frame_event(hdcmi)`, then call `fd_run(&hdcmi, frame_buffer, sizeof frame_buffer)`.
   - `frame_buffer` must be 32-byte aligned.
   - `fd_run` enables the I/D caches and invalidates the D-cache over each DMA buffer before reading it.
5. Clock: the current `SystemClock_Config` is not 216 MHz. It uses PLLP /6, voltage scale 3 and 2 flash wait states, so SYSCLK = HSE x 4.5. Change it to scale 1 with over-drive, P = /2 and 7 wait states. Set `FD_CPU_HZ` to match.
6. Sensor: `FD_CAM_YUV_DECIM=1` (recommended) needs the OV7670 in YUV422 QVGA. DCMI keeps 1 byte in 4 and every other line, so DMA writes 160x120 luma.
   - If the image looks flat, flip `FD_CAM_Y_BYTE`.
   - The sensor must deliver at least 24 fps.
7. Output goes over USB CDC.
   - Binary packet: `FA CE frame:u16 n:u8 {id x y w h:u16, hits:u8}*n crc8(poly 0x07)`, in QVGA pixels.
   - Timing report: `T ...` text lines every 500 frames (capture, downscale, integral, detect, track, output, total in µs).

## Next steps

1. Get the target build compiling. Fix any HAL/CMSIS include or `DCMI_BSM_*` naming issues.
2. Flash the board and read 500-frame min/avg/max timing over CDC. Check that `over_budget` is 0.
3. Optimise from those numbers only, reporting cycles before and after each change. Candidates:
   - stump fast path with a 32-bit compare instead of int64
   - packing hot nodes AoS
   - `FD_HOT_BYTES`
   - `FD_STAGES` truncation
   - step sizes
4. Tune using real video of 1–3 faces at 0.5–2 m:
   - `detect_every`, `motion_thr` and `minNeighbors`
   - acquisition latency must be ≤ 250 ms
   - At 160x120 the minimum face is 24 px (48 px in QVGA). With a ~25° lens that is ≈2 m; wider lenses need a 320x240 base, which needs band integrals.
5. Known gap: under very tight budgets (`--budget-us 150` on host) acquisition is slow and false track-frames appear. Sliced passes are now motion-compensated (`mark_snapshot`), but tentative tracks spawned from stale detections should be checked with a template match before confirming.

## Tuning knobs

- **Runtime:** `DetectParams` (scale_q16, step_small/big, min/max_size, min_neighbors, max_stages), `TrackParams` (confirm_hits, max_misses, iou_pct, max_sad, Kalman noise), `SchedParams` (detect_every, motion_thr, force_every, roi, budget/reserve).
- **Build:** CMake `FD_CASCADE`, `FD_STAGES`, `FD_BASE_W/H`, `FD_HOT_BYTES`.
