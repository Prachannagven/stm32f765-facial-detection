// Unit tests (host). Exit code = number of failures.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <initializer_list>
#include "face_cascade.h"
#include "vision.h"

using namespace fd;
static int g_fail = 0;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); g_fail++; } \
    } while (0)

static uint32_t rng = 12345;
static uint32_t rnd() { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

static uint8_t img[FD_BASE_W * FD_BASE_H];
static uint32_t ii[FD_STRIDE * (FD_BASE_H + 1)], sq[FD_STRIDE * (FD_BASE_H + 1)];

static void test_integral() {
    for (int i = 0; i < FD_BASE_W * FD_BASE_H; i++) img[i] = (uint8_t)(i % 7 == 0 ? 255 : rnd());
    integral(img, FD_BASE_W, FD_BASE_H, FD_BASE_W, ii, sq);
    for (int t = 0; t < 200; t++) {
        int x = rnd() % FD_BASE_W, y = rnd() % FD_BASE_H, w = 1 + rnd() % (FD_BASE_W - x), h = 1 + rnd() % (FD_BASE_H - y);
        uint64_t s = 0, q = 0;
        for (int j = y; j < y + h; j++)
            for (int i = x; i < x + w; i++) { s += img[j * FD_BASE_W + i]; q += img[j * FD_BASE_W + i] * img[j * FD_BASE_W + i]; }
        const int a = y * FD_STRIDE + x, b = a + w, c = a + h * FD_STRIDE, d = c + w;
        CHECK((uint32_t)(ii[a] - ii[b] - ii[c] + ii[d]) == (uint32_t)s);
        if (w * h <= 24 * 24) CHECK((uint64_t)(uint32_t)(sq[a] - sq[b] - sq[c] + sq[d]) == q);   // exact under wrap
    }
}

static void test_variance() {
    for (uint64_t v : {0ull, 1ull, 2ull, 3ull, 4ull, 15ull, 16ull, 17ull, 1000000ull, 15241383936ull, 15241383935ull, (1ull << 40) - 1})
        CHECK((uint64_t)isqrt64(v) * isqrt64(v) <= v && (uint64_t)(isqrt64(v) + 1) * (isqrt64(v) + 1) > v);
    for (int t = 0; t < 2000; t++) {
        uint64_t v = ((uint64_t)rnd() << 14) ^ rnd();
        uint32_t r = isqrt64(v);
        CHECK((uint64_t)r * r <= v && (uint64_t)(r + 1) * (r + 1) > v);
    }
    // nf = sqrt(A*sqsum - sum^2) == A * stddev
    for (int i = 0; i < 22 * 22; i++) img[i] = (uint8_t)rnd();
    integral(img, 22, 22, 22, ii, sq);
    const int A = 484, d = 22 * FD_STRIDE + 22;
    const int64_t var = (int64_t)A * sq[d] - (int64_t)ii[d] * ii[d];
    double m = 0, m2 = 0;
    for (int i = 0; i < A; i++) { m += img[i]; m2 += img[i] * img[i]; }
    m /= A; m2 /= A;
    CHECK(fabs(isqrt64((uint64_t)var) - A * sqrt(m2 - m * m)) < 1.0);
}

// Stage 0 decided in fixed point vs double-precision float maths on the same windows.
static void test_stage0() {
    for (int i = 0; i < FD_BASE_W * FD_BASE_H; i++) img[i] = (uint8_t)(128 + 60 * sin(i * 0.05) + rnd() % 40);
    integral(img, FD_BASE_W, FD_BASE_H, FD_BASE_W, ii, sq);
    DetectParams p;
    p.max_stages = 1;
    p.step_small = 1;
    static Detector det;
    const int RW = 40, RH = 60;   // keeps passing windows below FD_MAX_HITS
    det.begin(Gray{img, FD_BASE_W, FD_BASE_H, FD_BASE_W}, p, Rect{0, 0, RW, RH}, 65536, 65536);
    det.step(0xFFFFFFFFu);
    static bool hit[FD_BASE_H][FD_BASE_W];
    for (int k = 0; k < det.num_hits(); k++) hit[det.hits()[k].ly][det.hits()[k].lx] = true;
    int mismatch = 0, total = 0, pass = 0;
    for (int y = 0; y + FC_WIN_H <= RH; y++)
        for (int x = 0; x + FC_WIN_W <= RW; x++) {
            const uint32_t* I = ii + y * FD_STRIDE + x;
            const uint32_t* Q = sq + y * FD_STRIDE + x;
            const int n0 = FD_STRIDE + 1, n1 = n0 + FC_WIN_W - 2, n2 = n0 + (FC_WIN_H - 2) * FD_STRIDE, n3 = n2 + FC_WIN_W - 2;
            const double A = (FC_WIN_W - 2) * (FC_WIN_H - 2), s = I[n0] - I[n1] - I[n2] + I[n3], q = Q[n0] - Q[n1] - Q[n2] + Q[n3];
            double nf = A * q - s * s;
            nf = nf > 0 ? sqrt(nf) : 1;
            double acc = 0;
            for (int w = fc_stage_weak_begin[0]; w < fc_stage_weak_begin[1]; w++) {
                double F = 0;
                for (int r = fc_feat_rect_begin[fc_node_feat[w]]; r < fc_feat_rect_begin[fc_node_feat[w] + 1]; r++) {
                    const uint16_t* o = fc_rect_ofs + 4 * r;
                    F += fc_rect_wt[r] * (double)(int32_t)(I[o[0]] - I[o[1]] - I[o[2]] + I[o[3]]);
                }
                acc += (F / nf < fc_node_thr[w] / double(1 << FC_Q_THR) ? fc_leaf[2 * w] : fc_leaf[2 * w + 1]) / double(1 << FC_Q_LEAF);
            }
            const bool ok = acc >= fc_stage_thr[0] / double(1 << FC_Q_LEAF);
            total++;
            pass += ok;
            mismatch += ok != hit[y][x];
        }
    printf("stage0: %d/%d windows pass, %d float/fixed mismatches\n", pass, total, mismatch);
    CHECK(det.num_hits() < FD_MAX_HITS && pass > 0 && mismatch * 1000 <= total);
}

static void test_group() {
    Face out[8];
    // 5 near-identical rects -> one face with n=5; 2 stragglers elsewhere dropped (n <= 3)
    Rect r[] = {{10, 10, 30, 30}, {11, 10, 30, 30}, {10, 11, 31, 31}, {12, 12, 30, 30}, {9, 10, 30, 30},
                {100, 50, 24, 24}, {101, 50, 24, 24}};
    int n = group_rects(r, 7, out, 8, 3, 20);
    CHECK(n == 1 && out[0].n == 5 && out[0].x == 10 && out[0].y == 11 && out[0].w == 30 && out[0].h == 30);
    CHECK(group_rects(r, 7, out, 8, 1, 20) == 2);
    CHECK(group_rects(r, 7, out, 8, 0, 20) == 7);
    // small cluster inside a bigger, stronger one is suppressed
    Rect s[12];
    for (int i = 0; i < 8; i++) s[i] = Rect{(int16_t)(20 + (i & 1)), 20, 60, 60};
    for (int i = 8; i < 12; i++) s[i] = Rect{35, 35, 24, 24};
    n = group_rects(s, 12, out, 8, 3, 20);
    CHECK(n == 1 && out[0].w == 60);
}

int main() {
    cascade_init();
    test_integral();
    test_variance();
    test_stage0();
    test_group();
    printf(g_fail ? "%d FAILED\n" : "all tests passed\n", g_fail);
    return g_fail;
}
