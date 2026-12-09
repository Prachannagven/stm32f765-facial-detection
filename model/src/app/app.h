// Per-frame scheduler: tracking every frame, full detection every Nth frame (resumable across
// frames), ROI detection around tracks otherwise; output packets + per-stage timing stats.
#pragma once
#include <stdint.h>
#include "tracker.h"
#include "vision.h"

namespace fd {

enum Stage { ST_CAPTURE, ST_DOWNSCALE, ST_INTEGRAL, ST_DETECT, ST_TRACK, ST_OUTPUT, ST_TOTAL, ST_N };

struct SchedParams {
    uint8_t detect_every = 4;     // start a full-frame pass every N frames...
    uint8_t motion_thr = 2;       // ...if mean |frame diff| (0..255) >= this
    uint16_t force_every = 48;    // ...or at least this often (frames), also while static
    bool roi = true;              // ROI detection around tracks on frames without a full pass
    uint8_t roi_min_neighbors = 1;
    bool equalize = false;
    uint32_t budget_cyc = (uint32_t)((uint64_t)FD_FRAME_BUDGET_US * FD_CPU_HZ / 1000000u);
    uint32_t reserve_cyc = FD_CPU_HZ / 1000 * 3;   // kept back for tracking + output
    uint8_t out_scale = 2;        // output coordinates = base px * out_scale (QVGA camera px)
    bool text = false;            // text lines instead of binary packets
    uint16_t stats_every = 500;   // timing report period (frames), 0 = off
};

struct Stats {
    uint32_t mn[ST_N], mx[ST_N], n, over_budget;
    uint64_t sum[ST_N];
    void reset();
    void add(const uint32_t* c);
};

class App {
public:
    DetectParams dp;
    SchedParams sp;
    Tracker trk;

    void init();
    // gray: FD_BASE_W x FD_BASE_H, stride FD_BASE_W; must stay valid for the call only.
    // capture_cyc / downscale_cyc: time spent before the call (waiting for / converting the frame).
    int process_gray(const uint8_t* gray, uint32_t capture_cyc, uint32_t downscale_cyc = 0);
    int tracks(TrackOut* out, int max) const { return trk.outputs(out, max); }
    void draw(uint8_t* img, int w, int h, int scale) const;
    const Stats& stats() const { return st_; }
    uint32_t frame() const { return frame_; }
    uint32_t full_passes = 0, roi_passes = 0, motion_skips = 0, last_cyc[ST_N] = {0};

private:
    uint8_t motion(const uint8_t* g);
    void emit(uint32_t* cyc);
    void report();
    Detector det_;
    Stats st_;
    uint32_t frame_ = 0, last_full_ = 0;
    uint32_t t_prev_ = 0, n_iv_ = 0;   // frame-start timestamps -> measured fps
    uint64_t span_ = 0;
    bool full_active_ = false, first_ = true;
};

// Byte sink for packets and logs; provided by the platform glue (USB CDC on target, stdout on host).
void fd_write(const void* data, uint32_t len);

}  // namespace fd
