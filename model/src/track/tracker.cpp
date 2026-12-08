#include "tracker.h"
#include <string.h>
#include "platform.h"

namespace fd {

// ---------------- Kalman
void Kalman::init(float cx, float cy, float w, float h, float pos_var, float vel_var) {
    x[0] = cx; x[1] = cy; x[2] = w; x[3] = h; x[4] = x[5] = 0;
    for (auto& a : pp) { a[0] = pos_var; a[1] = 0; a[2] = vel_var; }
    ps[0] = ps[1] = pos_var;
}

void Kalman::predict(float q_pos, float q_vel, float q_size) {
    for (int a = 0; a < 2; a++) {   // F = [1 1; 0 1]
        x[a] += x[4 + a];
        float* P = pp[a];
        const float p00 = P[0] + 2 * P[1] + P[2] + q_pos, p01 = P[1] + P[2];
        P[0] = p00; P[1] = p01; P[2] += q_vel;
    }
    ps[0] += q_size; ps[1] += q_size;
}

void Kalman::update_pos(float zx, float zy, float r) {
    const float z[2] = {zx, zy};
    for (int a = 0; a < 2; a++) {   // H = [1 0]
        float* P = pp[a];
        const float s = P[0] + r, k0 = P[0] / s, k1 = P[1] / s, y = z[a] - x[a];
        x[a] += k0 * y;
        x[4 + a] += k1 * y;
        const float p00 = (1 - k0) * P[0], p01 = (1 - k0) * P[1], p11 = P[2] - k1 * P[1];
        P[0] = p00; P[1] = p01; P[2] = p11;
    }
}

void Kalman::update_size(float zw, float zh, float r) {
    const float z[2] = {zw, zh};
    for (int a = 0; a < 2; a++) {
        const float k = ps[a] / (ps[a] + r);
        x[2 + a] += k * (z[a] - x[2 + a]);
        ps[a] *= 1 - k;
    }
}

// ---------------- helpers
static inline int imax(int a, int b) { return a > b ? a : b; }
static inline int imin(int a, int b) { return a < b ? a : b; }

int iou_pct(const Rect& a, const Rect& b) {
    const int ix = imax(0, imin(a.x + a.w, b.x + b.w) - imax(a.x, b.x));
    const int iy = imax(0, imin(a.y + a.h, b.y + b.h) - imax(a.y, b.y));
    const int i = ix * iy, u = a.w * a.h + b.w * b.h - i;
    return u > 0 ? 100 * i / u : 0;
}

static Rect kf_rect(const Kalman& k) {
    return Rect{(int16_t)(k.x[0] - k.x[2] / 2 + 0.5f), (int16_t)(k.x[1] - k.x[3] / 2 + 0.5f), (int16_t)(k.x[2] + 0.5f),
                (int16_t)(k.x[3] + 0.5f)};
}

uint32_t sad_search(const uint8_t* win, const uint8_t* tmpl, int T, int R, int& bdx, int& bdy) {
    const int W = T + 2 * R;
    uint32_t best = 0xFFFFFFFFu;
    bdx = bdy = 0;
    for (int dy = 0; dy <= 2 * R; dy++)
        for (int dx = 0; dx <= 2 * R; dx++) {
            uint32_t sad = 0;
            for (int y = 0; y < T && sad <= best; y++) {   // early exit once strictly worse
                const uint8_t* a = win + (dy + y) * W + dx;
                const uint8_t* b = tmpl + y * T;
                int x = 0;
                for (; x + 4 <= T; x += 4) sad = fd_usada8(fd_load32(a + x), fd_load32(b + x), sad);
                for (; x < T; x++) sad += (uint32_t)(a[x] > b[x] ? a[x] - b[x] : b[x] - a[x]);
            }
            // prefer the centre on ties (stable when the scene is flat)
            const int d = (dx - R) * (dx - R) + (dy - R) * (dy - R), bd = bdx * bdx + bdy * bdy;
            if (sad < best || (sad == best && d < bd)) { best = sad; bdx = dx - R; bdy = dy - R; }
        }
    return best;
}

// Resample a (T+2m) square around (cx, cy) at scale w/T into dst. Returns Q16 scale.
static uint32_t sample(const Gray& img, float cx, float cy, float w, int T, int m, uint8_t* dst) {
    const float s = w / T;
    const uint32_t sq = (uint32_t)(s * 65536 + 0.5f);
    const int n = T + 2 * m;
    // resize_q maps dst x to src rx + (x+.5)s - .5; choose rx so the patch is centred on cx
    const int rx = (int)(cx - n * s / 2 + 0.5f), ry = (int)(cy - n * s / 2 + 0.5f);
    resize_q(img, rx, ry, sq, dst, n, n);   // out-of-image samples replicate the border
    return sq;
}

// ---------------- Tracker
void Tracker::reset() {
    memset(t_, 0, sizeof(t_));
    next_id_ = 1;
}

int Tracker::count() const {
    int n = 0;
    for (const auto& t : t_) n += t.state != 0;
    return n;
}

void Tracker::grab_template(Track& t, const Gray& img, const Face& f) {
    sample(img, f.x + f.w * 0.5f, f.y + f.h * 0.5f, f.w, FD_TMPL, 0, t.tmpl);
    t.has_tmpl = true;
}

void Tracker::mark_snapshot() {
    for (auto& t : t_) {
        t.has_snap = t.state != 0;
        t.snap[0] = t.kf.x[0];
        t.snap[1] = t.kf.x[1];
    }
}

void Tracker::predict() {
    for (auto& t : t_)
        if (t.state) t.kf.predict(p.q_pos, p.q_vel, p.q_size);
}

void Tracker::refine(const Gray& img) {
    constexpr int N = FD_TMPL + 2 * FD_SEARCH;
    uint8_t win[N * N];
    for (auto& t : t_) {
        if (!t.state || !t.has_tmpl) continue;
        const float cx = t.kf.x[0], cy = t.kf.x[1], w = t.kf.x[2];
        if (cx < 0 || cy < 0 || cx >= img.w || cy >= img.h) continue;
        sample(img, cx, cy, w, FD_TMPL, FD_SEARCH, win);
        int dx, dy;
        const uint32_t sad = sad_search(win, t.tmpl, FD_TMPL, FD_SEARCH, dx, dy);
        if (sad > (uint32_t)p.max_sad * FD_TMPL * FD_TMPL) continue;   // occluded / lost: coast on Kalman
        const float s = w / FD_TMPL;
        t.kf.update_pos(cx + dx * s, cy + dy * s, p.r_tmpl);
    }
}

void Tracker::update(const Face* f, int n, const Gray& img, bool spawn, bool stale) {
    bool det_used[FD_MAX_FACES] = {false}, trk_used[FD_MAX_TRACKS] = {false};
    float ox[FD_MAX_TRACKS] = {0}, oy[FD_MAX_TRACKS] = {0};   // track motion since the snapshot
    if (n > FD_MAX_FACES) n = FD_MAX_FACES;
    for (int i = 0; i < FD_MAX_TRACKS && stale; i++)
        if (t_[i].state && t_[i].has_snap) { ox[i] = t_[i].kf.x[0] - t_[i].snap[0]; oy[i] = t_[i].kf.x[1] - t_[i].snap[1]; }
    // greedy: repeatedly take the best remaining (track, detection) pair
    for (;;) {
        int bi = -1, bj = -1, best = p.iou_pct - 1;
        for (int i = 0; i < FD_MAX_TRACKS; i++) {
            if (!t_[i].state || trk_used[i]) continue;
            Rect tr = kf_rect(t_[i].kf);
            tr.x = (int16_t)(tr.x - ox[i]);
            tr.y = (int16_t)(tr.y - oy[i]);
            for (int j = 0; j < n; j++) {
                if (det_used[j]) continue;
                const int v = iou_pct(tr, Rect{f[j].x, f[j].y, f[j].w, f[j].h});
                if (v > best) { best = v; bi = i; bj = j; }
            }
        }
        if (bi < 0) break;
        trk_used[bi] = det_used[bj] = true;
        Track& t = t_[bi];
        t.kf.update_pos(f[bj].x + f[bj].w * 0.5f + ox[bi], f[bj].y + f[bj].h * 0.5f + oy[bi], p.r_det);
        t.kf.update_size(f[bj].w, f[bj].h, p.r_size);
        t.misses = 0;
        if (++t.hits >= p.confirm_hits) t.state = 2;
        grab_template(t, img, f[bj]);
    }
    for (int i = 0; i < FD_MAX_TRACKS; i++) {
        Track& t = t_[i];
        if (!t.state || trk_used[i]) continue;
        if (++t.misses > (t.state == 1 ? 0 : p.max_misses)) t.state = 0;
    }
    if (!spawn) return;
    for (int j = 0; j < n; j++) {
        if (det_used[j]) continue;
        for (auto& t : t_) {
            if (t.state) continue;
            t.state = 1;
            t.id = next_id_++;
            if (!next_id_) next_id_ = 1;
            t.hits = 1;
            t.misses = 0;
            t.kf.init(f[j].x + f[j].w * 0.5f, f[j].y + f[j].h * 0.5f, f[j].w, f[j].h, 4.0f, 4.0f);
            t.has_snap = false;
            if (p.confirm_hits <= 1) t.state = 2;
            grab_template(t, img, f[j]);
            break;
        }
    }
}

int Tracker::outputs(TrackOut* out, int max) const {
    int k = 0;
    for (const auto& t : t_)
        if (t.state == 2 && k < max) out[k++] = TrackOut{t.id, kf_rect(t.kf), 1, t.misses, t.hits};
    return k;
}

int Tracker::rois(Rect* out, int max, int iw, int ih) const {
    int k = 0;
    for (const auto& t : t_) {
        if (!t.state || k >= max) continue;
        const int w = (int)(t.kf.x[2] * 2.0f), h = (int)(t.kf.x[3] * 2.0f);   // 2x the face box
        int x = (int)t.kf.x[0] - w / 2, y = (int)t.kf.x[1] - h / 2;
        x = imax(0, x); y = imax(0, y);
        const int rw = imin(w, iw - x), rh = imin(h, ih - y);
        if (rw >= cascade_win_w() && rh >= cascade_win_h()) out[k++] = Rect{(int16_t)x, (int16_t)y, (int16_t)rw, (int16_t)rh};
    }
    return k;
}

}  // namespace fd
