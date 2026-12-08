// Cascade evaluation over an image pyramid. Fixed-point contract: tools/cascade_convert.py.
#include "vision.h"
#include "platform.h"
#include "face_cascade.h"

static_assert(FC_STRIDE == FD_STRIDE, "regenerate face_cascade.h with --stride FD_BASE_W+1");

namespace fd {
namespace {

// Pyramid level buffers, reused by every level and ROI. Sum integral is hit ~10x per window
// per stage, so it goes to DTCM; the squared integral is read 4x per window only.
FD_DTCM uint32_t g_ii[FD_STRIDE * (FD_BASE_H + 1)];
uint32_t g_sq[FD_STRIDE * (FD_BASE_H + 1)];
uint8_t g_level[FD_BASE_W * FD_BASE_H];

#define HOT(n) ((n) > 0 ? (n) : 1)
FD_DTCM int32_t h_leaf[HOT(FC_HOT_LEAVES)];
FD_DTCM uint16_t h_feat[HOT(FC_HOT_NODES)];
#if FC_LBP
FD_DTCM int32_t h_subset[HOT(FC_HOT_NODES) * 8];
FD_DTCM uint16_t h_fofs[HOT(FC_HOT_FEATURES) * 16];
#else
FD_DTCM int32_t h_thr[HOT(FC_HOT_NODES)];
FD_DTCM uint16_t h_rbeg[HOT(FC_HOT_FEATURES) + 1];
FD_DTCM uint16_t h_rofs[HOT(FC_HOT_RECTS) * 4];
FD_DTCM int8_t h_rwt[HOT(FC_HOT_RECTS)];
#endif

// One table set for the DTCM copy (stages < FC_HOT_STAGES), one for flash. Both are indexed
// globally because the hot copy is a prefix of the flash arrays.
struct Tables {
    const int32_t* leaf;
    const uint16_t* feat;
#if FC_LBP
    const int32_t* subset;
    const uint16_t* fofs;
#else
    const int32_t* thr;
    const uint16_t* rbeg;
    const uint16_t* rofs;
    const int8_t* rwt;
#endif
};
#if FC_LBP
const Tables kFlash = {fc_leaf, fc_node_feat, fc_node_subset, fc_feat_ofs};
const Tables kHot = {h_leaf, h_feat, h_subset, h_fofs};
#else
const Tables kFlash = {fc_leaf, fc_node_feat, fc_node_thr, fc_feat_rect_begin, fc_rect_ofs, fc_rect_wt};
const Tables kHot = {h_leaf, h_feat, h_thr, h_rbeg, h_rofs, h_rwt};
#endif

inline int32_t rsum(const uint32_t* I, const uint16_t* o) {
    return (int32_t)(I[o[0]] - I[o[1]] - I[o[2]] + I[o[3]]);
}

// true -> left child
inline bool node_test(const Tables& T, int node, const uint32_t* I, uint32_t nf) {
    const int f = T.feat[node];
#if FC_LBP
    const uint16_t* o = T.fofs + f * 16;
    uint32_t c[16];
    for (int k = 0; k < 16; k++) c[k] = I[o[k]];
#define BLK(i, j) (int32_t)(c[(j) * 4 + (i)] - c[(j) * 4 + (i) + 1] - c[((j) + 1) * 4 + (i)] + c[((j) + 1) * 4 + (i) + 1])
    const int32_t m = BLK(1, 1);
    const int code = (BLK(0, 0) >= m) << 7 | (BLK(1, 0) >= m) << 6 | (BLK(2, 0) >= m) << 5 | (BLK(2, 1) >= m) << 4 |
                     (BLK(2, 2) >= m) << 3 | (BLK(1, 2) >= m) << 2 | (BLK(0, 2) >= m) << 1 | (BLK(0, 1) >= m);
#undef BLK
    (void)nf;
    return ((uint32_t)T.subset[node * 8 + (code >> 5)] >> (code & 31)) & 1;
#else
    int32_t F = 0;
    for (int r = T.rbeg[f], e = T.rbeg[f + 1]; r < e; r++) F += T.rwt[r] * rsum(I, T.rofs + 4 * r);
    return ((int64_t)F << FC_Q_THR) < (int64_t)T.thr[node] * nf;
#endif
}

inline int32_t stage_sum(const Tables& T, int s, const uint32_t* I, uint32_t nf) {
    int32_t acc = 0;
    for (int w = fc_stage_weak_begin[s], we = fc_stage_weak_begin[s + 1]; w < we; w++) {
#if FC_STUMPS
        acc += T.leaf[2 * w + !node_test(T, w, I, nf)];
#else
        const int nb = fc_weak_node_begin[w];
        int idx = 0, nxt;
        for (;;) {
            const int node = nb + idx;
            nxt = node_test(T, node, I, nf) ? fc_node_left[node] : fc_node_right[node];
            if (nxt <= 0) break;
            idx = nxt;
        }
        acc += T.leaf[nb + w - nxt];
#endif
    }
    return acc;
}

bool eval_window(int p, int nstages) {
    const uint32_t* I = g_ii + p;
    uint32_t nf = 1;
#if !FC_LBP
    constexpr int n0 = FD_STRIDE + 1, n1 = n0 + FC_WIN_W - 2, n2 = n0 + (FC_WIN_H - 2) * FD_STRIDE, n3 = n2 + FC_WIN_W - 2;
    constexpr int64_t A = (FC_WIN_W - 2) * (FC_WIN_H - 2);
    const uint32_t* Q = g_sq + p;
    const uint32_t s = I[n0] - I[n1] - I[n2] + I[n3];
    const uint32_t q = Q[n0] - Q[n1] - Q[n2] + Q[n3];
    const int64_t var = A * (int64_t)q - (int64_t)s * s;
    if (var > 0) nf = isqrt64((uint64_t)var);
#endif
    for (int st = 0; st < nstages; st++) {
        const Tables& T = st < FC_HOT_STAGES ? kHot : kFlash;
        if (stage_sum(T, st, I, nf) < fc_stage_thr[st]) return false;
    }
    return true;
}

}  // namespace

int cascade_win_w() { return FC_WIN_W; }
int cascade_win_h() { return FC_WIN_H; }

void cascade_init() {
    memcpy(h_leaf, fc_leaf, sizeof(int32_t) * FC_HOT_LEAVES);
    memcpy(h_feat, fc_node_feat, sizeof(uint16_t) * FC_HOT_NODES);
#if FC_LBP
    memcpy(h_subset, fc_node_subset, sizeof(int32_t) * 8 * FC_HOT_NODES);
    memcpy(h_fofs, fc_feat_ofs, sizeof(uint16_t) * 16 * FC_HOT_FEATURES);
#else
    memcpy(h_thr, fc_node_thr, sizeof(int32_t) * FC_HOT_NODES);
    memcpy(h_rbeg, fc_feat_rect_begin, sizeof(uint16_t) * (FC_HOT_FEATURES + 1));
    memcpy(h_rofs, fc_rect_ofs, sizeof(uint16_t) * 4 * FC_HOT_RECTS);
    memcpy(h_rwt, fc_rect_wt, FC_HOT_RECTS);
#endif
}

void Detector::begin(const Gray& img, const DetectParams& p, Rect roi, uint32_t s_min, uint32_t s_max) {
    img_ = img;
    p_ = p;
    roi_ = roi;
    s_ = s_min;
    s_max_ = s_max;
    lvl_ = -1;
    nhits_ = 0;
    nwin_ = 0;
    done_ = false;
    prepared_ = false;
    if (roi.w < FC_WIN_W || roi.h < FC_WIN_H) { done_ = true; return; }
    // advance to the first level that passes the size filters
    for (;;) {
        if (!next_level()) { done_ = true; return; }
        const int win = (FC_WIN_W * s_ + 32768) >> 16;
        if (win >= p_.min_size) break;
        s_ = (uint32_t)(((uint64_t)s_ * p_.scale_q16 + 32768) >> 16);
    }
    lvl_ = 0;   // level ids count only scanned levels (matches ref_detector)
}

// Computes level size for s_; false when the pyramid is exhausted.
bool Detector::next_level() {
    lw_ = (int)((((uint32_t)roi_.w << 16) + s_ / 2) / s_);
    lh_ = (int)((((uint32_t)roi_.h << 16) + s_ / 2) / s_);
    if (lw_ > FD_BASE_W) lw_ = FD_BASE_W;   // ROI upsampling is capped to the buffers
    if (lh_ > FD_BASE_H) lh_ = FD_BASE_H;
    const int win = (FC_WIN_W * s_ + 32768) >> 16;
    if (lw_ < FC_WIN_W || lh_ < FC_WIN_H || (p_.max_size && win > p_.max_size) || (s_max_ && s_ > s_max_)) return false;
    lvl_++;
    y_ = 0;
    step_ = s_ >= (2u << 16) ? p_.step_big : p_.step_small;
    prepared_ = false;
    return true;
}

void Detector::prepare_level() {
    const uint32_t t0 = fd_cycles();
    const uint8_t* src;
    int sstride;
    if (s_ == 65536 && roi_.x == 0 && roi_.y == 0) {   // identity resample: integrate the source directly
        src = img_.px;
        sstride = img_.stride;
    } else {
        resize_q(img_, roi_.x, roi_.y, s_, g_level, lw_, lh_);
        src = g_level;
        sstride = lw_;
    }
    integral(src, lw_, lh_, sstride, g_ii, g_sq);
    prepared_ = true;
    prep_cycles += fd_cycles() - t0;
}

bool Detector::step(uint32_t budget, uint32_t max_rows) {
    const uint32_t t0 = fd_cycles();
    const int nst = p_.max_stages && p_.max_stages < FC_NUM_STAGES ? p_.max_stages : FC_NUM_STAGES;
    uint32_t rows = 0;
    while (!done_) {
        if (!prepared_) {
            if (fd_cycles() - t0 >= budget) return false;   // a level prepare is ~1 ms at 160x120
            prepare_level();
        }
        const int ww = (FC_WIN_W * s_ + 32768) >> 16, wh = (FC_WIN_H * s_ + 32768) >> 16;
        for (; y_ <= lh_ - FC_WIN_H; y_ += step_) {
            if (rows >= max_rows || fd_cycles() - t0 >= budget) return false;
            rows++;
            for (int x = 0; x <= lw_ - FC_WIN_W; x += step_) {
                nwin_++;
                if (!eval_window(y_ * FD_STRIDE + x, nst) || nhits_ >= FD_MAX_HITS) continue;
                Hit& h = hits_[nhits_++];
                h.r = Rect{(int16_t)(roi_.x + ((x * s_ + 32768) >> 16)), (int16_t)(roi_.y + ((y_ * s_ + 32768) >> 16)),
                           (int16_t)ww, (int16_t)wh};
                h.lx = (int16_t)x;
                h.ly = (int16_t)y_;
                h.lvl = (uint8_t)lvl_;
            }
        }
        s_ = (uint32_t)(((uint64_t)s_ * p_.scale_q16 + 32768) >> 16);
        if (!next_level()) done_ = true;
    }
    return true;
}

int Detector::faces(Face* out, int max_out) const {
    static Rect r[FD_MAX_HITS];   // static: keeps 4 KB off the (small) main stack
    for (int i = 0; i < nhits_; i++) r[i] = hits_[i].r;
    return group_rects(r, nhits_, out, max_out, p_.min_neighbors, p_.eps_pct);
}

}  // namespace fd
