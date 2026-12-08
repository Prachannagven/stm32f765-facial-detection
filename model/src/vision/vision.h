// Grayscale conversion, pyramid resize, integral images, cascade detector, rect grouping.
// Integer math is bit-exact with tools/ref_detector.py.
#pragma once
#include <stdint.h>
#include "fd_config.h"

namespace fd {

struct Gray { const uint8_t* px; int w, h, stride; };
struct Rect { int16_t x, y, w, h; };
struct Face { int16_t x, y, w, h; uint16_t n; };   // n = neighbours (score)
struct Hit  { Rect r; int16_t lx, ly; uint8_t lvl; };

// ---- image.cpp
// RGB565 (sw x sh) -> gray (dw x dh) by integer box average; sw/dw and sh/dh must be integers.
// swap: bytes arrive big-endian from DCMI (OV7670 sends high byte first).
void gray_from_rgb565(const uint16_t* src, int sw, int sh, bool swap, uint8_t* dst, int dw, int dh);
void equalize(uint8_t* img, int w, int h);
// Bilinear: dst(x,y) = src at (rx,ry) + ((x+.5)*s - .5); s = Q16 source px per dest px.
void resize_q(const Gray& src, int rx, int ry, uint32_t s_q16, uint8_t* dst, int dw, int dh);
// Sum and squared-sum integrals of img (row stride `stride`) in one pass; output row stride FD_STRIDE, (h+1) rows, row/col 0 = 0.
// uint32 wrap-around is intended: window differences are exact (window sqsum < 2^32).
void integral(const uint8_t* img, int w, int h, int stride, uint32_t* ii, uint32_t* sq);
uint32_t isqrt64(uint64_t v);

// ---- group.cpp  (OpenCV groupRectangles, integer)
int group_rects(const Rect* r, int n, Face* out, int max_out, int min_neighbors, int eps_pct);

// ---- detect.cpp
struct DetectParams {
    uint32_t scale_q16 = 81920;            // pyramid factor (1.25)
    uint8_t step_small = 2, step_big = 1;  // window step (level px) for level scale < 2 / >= 2
    uint16_t min_size = 0, max_size = 0;   // face size limits in base px, 0 = none
    uint8_t min_neighbors = 3, eps_pct = 20;
    uint8_t max_stages = 0;                // run-time cascade truncation, 0 = all
};

int cascade_win_w();
int cascade_win_h();
void cascade_init();   // copies the hot stages into DTCM; call once

// Resumable sliding-window pass over an image pyramid (full frame or ROI).
class Detector {
public:
    // img must stay unchanged until done(). roi in img px; scales from s_min (Q16) up to s_max (0 = no cap).
    void begin(const Gray& img, const DetectParams& p, Rect roi, uint32_t s_min_q16 = 65536, uint32_t s_max_q16 = 0);
    void begin_full(const Gray& img, const DetectParams& p) { begin(img, p, Rect{0, 0, (int16_t)img.w, (int16_t)img.h}); }
    // Work until finished, `budget` cycles elapsed or `max_rows` window rows scanned. True when finished.
    bool step(uint32_t budget_cycles, uint32_t max_rows = 0xFFFFFFFFu);
    bool done() const { return done_; }
    int num_hits() const { return nhits_; }
    const Hit* hits() const { return hits_; }
    int faces(Face* out, int max_out) const;
    uint32_t windows() const { return nwin_; }
    uint32_t prep_cycles = 0;   // accumulated resize+integral cycles (caller resets)

private:
    bool next_level();
    void prepare_level();
    Gray img_;
    DetectParams p_;
    Rect roi_;
    uint32_t s_, s_max_;
    int lw_, lh_, y_, step_, lvl_;
    bool prepared_, done_;
    int nhits_;
    uint32_t nwin_;
    Hit hits_[FD_MAX_HITS];
};

}  // namespace fd
