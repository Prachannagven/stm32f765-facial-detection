#include "app.h"
#include <stdio.h>
#include <string.h>
#include <initializer_list>
#include "platform.h"

namespace fd {
namespace {

uint8_t g_work[FD_BASE_W * FD_BASE_H];   // equalized / converted frame
uint8_t g_snap[FD_BASE_W * FD_BASE_H];   // frozen input of the in-flight full detection pass
constexpr int TW = FD_BASE_W / 4, TH = FD_BASE_H / 4;
uint8_t g_thumb[TW * TH];                // previous frame, 4x subsampled, for motion

uint8_t crc8(const uint8_t* d, int n) {
    uint8_t c = 0;
    while (n--) {
        c ^= *d++;
        for (int i = 0; i < 8; i++) c = (uint8_t)(c & 0x80 ? (c << 1) ^ 0x07 : c << 1);
    }
    return c;
}

}  // namespace

void Stats::reset() {
    for (int i = 0; i < ST_N; i++) { mn[i] = 0xFFFFFFFFu; mx[i] = 0; sum[i] = 0; }
    n = over_budget = 0;
}

void Stats::add(const uint32_t* c) {
    for (int i = 0; i < ST_N; i++) {
        if (c[i] < mn[i]) mn[i] = c[i];
        if (c[i] > mx[i]) mx[i] = c[i];
        sum[i] += c[i];
    }
    n++;
}

void App::init() {
    cascade_init();
    trk.reset();
    st_.reset();
    fd_cycles_init();
    frame_ = last_full_ = 0;
    span_ = 0;
    n_iv_ = 0;
    full_active_ = false;
    first_ = true;
}

uint8_t App::motion(const uint8_t* g) {
    uint32_t sad = 0;
    for (int y = 0; y < TH; y++)
        for (int x = 0; x < TW; x++) {
            const uint8_t v = g[(4 * y + 2) * FD_BASE_W + 4 * x + 2];
            uint8_t& t = g_thumb[y * TW + x];
            sad += v > t ? v - t : t - v;
            t = v;
        }
    return (uint8_t)(sad / (TW * TH));
}

int App::process_gray(const uint8_t* gray, uint32_t cap, uint32_t down) {
    const uint32_t t0 = fd_cycles();
    if (frame_) { span_ += t0 - t_prev_; n_iv_++; }   // per-interval: CYCCNT wraps every ~20 s
    t_prev_ = t0;
    uint32_t cyc[ST_N] = {0};
    cyc[ST_CAPTURE] = cap;
    cyc[ST_DOWNSCALE] = down;
    if (sp.equalize) {
        const uint32_t te = fd_cycles();
        memcpy(g_work, gray, sizeof(g_work));
        equalize(g_work, FD_BASE_W, FD_BASE_H);
        gray = g_work;
        cyc[ST_DOWNSCALE] += fd_cycles() - te;
    }
    const Gray img{gray, FD_BASE_W, FD_BASE_H, FD_BASE_W};

    // --- tracking (every frame)
    uint32_t t = fd_cycles();
    const uint8_t mot = motion(gray);
    trk.predict();
    trk.refine(img);
    cyc[ST_TRACK] = fd_cycles() - t;

    // --- detection within what is left of the frame budget
    t = fd_cycles();
    det_.prep_cycles = 0;
    uint32_t upd = 0;   // tracker update time spent inside the detect block
    const uint32_t used = t - t0 + down;
    const uint32_t avail = used + sp.reserve_cyc < sp.budget_cyc ? sp.budget_cyc - used - sp.reserve_cyc : 0;
    if (!full_active_ && (first_ || frame_ - last_full_ >= sp.detect_every)) {
        if (first_ || mot >= sp.motion_thr || frame_ - last_full_ >= sp.force_every || trk.count() == 0) {
            memcpy(g_snap, gray, sizeof(g_snap));
            det_.begin_full(Gray{g_snap, FD_BASE_W, FD_BASE_H, FD_BASE_W}, dp);
            trk.mark_snapshot();
            full_active_ = true;
            first_ = false;
            last_full_ = frame_;
            full_passes++;
        } else {
            motion_skips++;
            last_full_ = frame_;   // re-check after another N frames
        }
    }
    if (full_active_) {
        if (det_.step(avail)) {
            Face f[FD_MAX_FACES];
            const int n = det_.faces(f, FD_MAX_FACES);
            const uint32_t tt = fd_cycles();
            trk.update(f, n, Gray{g_snap, FD_BASE_W, FD_BASE_H, FD_BASE_W}, true, last_full_ != frame_);
            upd = fd_cycles() - tt;
            full_active_ = false;
        }
    } else if (sp.roi && trk.count() > 0) {
        Rect roi[FD_MAX_TRACKS];
        Face all[FD_MAX_FACES];
        int nall = 0;
        bool complete = true;
        const int nr = trk.rois(roi, FD_MAX_TRACKS, FD_BASE_W, FD_BASE_H);
        DetectParams rp = dp;
        rp.step_small = rp.step_big = 1;
        rp.min_neighbors = sp.roi_min_neighbors;
        for (int i = 0; i < nr && complete; i++) {
            // scales around the tracked size: face ~ roi/2, scan 0.8x .. 1.25x of it
            const uint32_t s = (uint32_t)(roi[i].w / 2) * 65536u / (uint32_t)cascade_win_w();
            const uint32_t spent = fd_cycles() - t;
            det_.begin(img, rp, roi[i], s * 4 / 5 > 32768 ? s * 4 / 5 : 32768, s * 5 / 4);
            complete = spent < avail && det_.step(avail - spent);
            nall += det_.faces(all + nall, FD_MAX_FACES - nall);
        }
        if (complete && nr) {
            const uint32_t tt = fd_cycles();
            trk.update(all, nall, img, false);
            upd = fd_cycles() - tt;
            roi_passes++;
        }
    }
    cyc[ST_INTEGRAL] = det_.prep_cycles;
    cyc[ST_DETECT] = fd_cycles() - t - det_.prep_cycles - upd;
    cyc[ST_TRACK] += upd;

    // --- output
    t = fd_cycles();
    emit(cyc);
    cyc[ST_OUTPUT] = fd_cycles() - t;
    cyc[ST_TOTAL] = fd_cycles() - t0 + down;
    if (cyc[ST_TOTAL] > sp.budget_cyc) st_.over_budget++;
    memcpy(last_cyc, cyc, sizeof(cyc));
    st_.add(cyc);
    frame_++;
    if (sp.stats_every && st_.n >= sp.stats_every) report();
    TrackOut o[FD_MAX_TRACKS];
    return trk.outputs(o, FD_MAX_TRACKS);
}

// Binary packet (little endian):
//   0xFA 0xCE, frame u16, n u8, n x {id u16, x u16, y u16, w u16, h u16, hits u8}, crc8 (over all previous bytes)
// Text: "F <frame> <n>[ <id>:<x>,<y>,<w>,<h>]...\r\n"
void App::emit(uint32_t*) {
    TrackOut o[FD_MAX_TRACKS];
    const int n = trk.outputs(o, FD_MAX_TRACKS);
    const int k = sp.out_scale;
    if (sp.text) {
        char buf[32 + FD_MAX_TRACKS * 32];
        int len = snprintf(buf, sizeof(buf), "F %lu %d", (unsigned long)frame_, n);
        for (int i = 0; i < n; i++)
            len += snprintf(buf + len, sizeof(buf) - len, " %u:%d,%d,%d,%d", o[i].id, o[i].r.x * k, o[i].r.y * k, o[i].r.w * k,
                            o[i].r.h * k);
        len += snprintf(buf + len, sizeof(buf) - len, "\r\n");
        fd_write(buf, (uint32_t)len);
        return;
    }
    uint8_t p[6 + FD_MAX_TRACKS * 11];
    int len = 0;
    auto u16 = [&](int v) { p[len++] = (uint8_t)v; p[len++] = (uint8_t)(v >> 8); };
    p[len++] = 0xFA; p[len++] = 0xCE;
    u16((int)frame_);
    p[len++] = (uint8_t)n;
    for (int i = 0; i < n; i++) {
        u16(o[i].id); u16(o[i].r.x * k); u16(o[i].r.y * k); u16(o[i].r.w * k); u16(o[i].r.h * k);
        p[len++] = (uint8_t)(o[i].hits > 255 ? 255 : o[i].hits);
    }
    p[len] = crc8(p, len);
    fd_write(p, (uint32_t)len + 1);
}

// Text report: one line per stage, microseconds. Binary consumers resync on 0xFA 0xCE.
void App::report() {
    static const char* names[ST_N] = {"capture", "downscale", "integral", "detect", "track", "output", "total"};
    char buf[96];
    const uint32_t mhz = FD_CPU_HZ / 1000000u;
    const uint32_t fps100 = span_ ? (uint32_t)((uint64_t)n_iv_ * FD_CPU_HZ * 100u / span_) : 0;
    int len = snprintf(buf, sizeof(buf), "T frames=%lu fps=%lu.%02lu over_budget=%lu full=%lu roi=%lu\r\n",
                       (unsigned long)st_.n, (unsigned long)(fps100 / 100), (unsigned long)(fps100 % 100),
                       (unsigned long)st_.over_budget, (unsigned long)full_passes, (unsigned long)roi_passes);
    fd_write(buf, (uint32_t)len);
    span_ = 0;
    n_iv_ = 0;
    for (int i = 0; i < ST_N; i++) {
        len = snprintf(buf, sizeof(buf), "T %-9s min %6lu avg %6lu max %6lu us\r\n", names[i], (unsigned long)(st_.mn[i] / mhz),
                       (unsigned long)(st_.sum[i] / st_.n / mhz), (unsigned long)(st_.mx[i] / mhz));
        fd_write(buf, (uint32_t)len);
    }
    st_.reset();
}

void App::draw(uint8_t* img, int w, int h, int scale) const {
    TrackOut o[FD_MAX_TRACKS];
    const int n = trk.outputs(o, FD_MAX_TRACKS);
    for (int i = 0; i < n; i++) {
        const int x0 = o[i].r.x * scale, y0 = o[i].r.y * scale, x1 = x0 + o[i].r.w * scale - 1, y1 = y0 + o[i].r.h * scale - 1;
        for (int x = x0; x <= x1; x++)
            for (int y : {y0, y1})
                if (x >= 0 && x < w && y >= 0 && y < h) img[y * w + x] = 255;
        for (int y = y0; y <= y1; y++)
            for (int x : {x0, x1})
                if (x >= 0 && x < w && y >= 0 && y < h) img[y * w + x] = 255;
    }
}

}  // namespace fd
