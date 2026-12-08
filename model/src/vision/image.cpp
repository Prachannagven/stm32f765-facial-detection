#include "vision.h"
#include <math.h>
#include <string.h>

namespace fd {

void gray_from_rgb565(const uint16_t* src, int sw, int sh, bool swap, uint8_t* dst, int dw, int dh) {
    const int fx = sw / dw, fy = sh / dh, n = fx * fy;
    for (int y = 0; y < dh; y++) {
        for (int x = 0; x < dw; x++) {
            uint32_t acc = 0;
            for (int j = 0; j < fy; j++) {
                const uint16_t* s = src + (y * fy + j) * sw + x * fx;
                for (int i = 0; i < fx; i++) {
                    uint32_t v = s[i];
                    if (swap) v = ((v & 0xFF) << 8) | (v >> 8);
                    uint32_t r = v >> 11, g = (v >> 5) & 63, b = v & 31;
                    r = (r << 3) | (r >> 2); g = (g << 2) | (g >> 4); b = (b << 3) | (b >> 2);
                    acc += (77 * r + 150 * g + 29 * b + 128) >> 8;
                }
            }
            dst[y * dw + x] = (uint8_t)((acc + n / 2) / n);
        }
    }
}

void equalize(uint8_t* img, int w, int h) {
    uint32_t hist[256] = {0};
    const int n = w * h;
    for (int i = 0; i < n; i++) hist[img[i]]++;
    uint32_t cdf = 0, cmin = 0;
    uint8_t lut[256];
    for (int v = 0; v < 256; v++) if (hist[v]) { cmin = hist[v]; break; }
    if ((uint32_t)n == cmin) return;
    const uint32_t den = n - cmin;
    for (int v = 0; v < 256; v++) {
        cdf += hist[v];
        int64_t q = cdf < cmin ? 0 : ((int64_t)(cdf - cmin) * 255 + den / 2) / den;
        lut[v] = (uint8_t)(q > 255 ? 255 : q);
    }
    for (int i = 0; i < n; i++) img[i] = lut[img[i]];
}

// Q16 source coordinate of destination index d -> integer index + Q8 fraction (clamped).
static inline void src_coord(int r0, int d, uint32_t s, int lim, int& i, int& f) {
    int32_t q = r0 * 65536 + (int32_t)(((uint32_t)(2 * d + 1) * s) >> 1) - 32768;
    if (q < 0) q = 0;
    i = q >> 16;
    f = (q >> 8) & 255;
    if (i >= lim - 1) { i = lim - 1; f = 0; }
}

void resize_q(const Gray& src, int rx, int ry, uint32_t s, uint8_t* dst, int dw, int dh) {
    // Per-column coords are reused for every row; FD_BASE_W bounds dw.
    int16_t xi[FD_BASE_W];
    uint8_t xf[FD_BASE_W];
    for (int x = 0; x < dw; x++) {
        int i, f;
        src_coord(rx, x, s, src.w, i, f);
        xi[x] = (int16_t)i;
        xf[x] = (uint8_t)f;
    }
    for (int y = 0; y < dh; y++) {
        int iy, fy;
        src_coord(ry, y, s, src.h, iy, fy);
        const uint8_t* r0 = src.px + iy * src.stride;
        const uint8_t* r1 = src.px + (iy + 1 < src.h ? iy + 1 : iy) * src.stride;
        uint8_t* d = dst + y * dw;
        for (int x = 0; x < dw; x++) {
            const int i = xi[x], f = xf[x], i1 = i + 1 < src.w ? i + 1 : i;
            const uint32_t top = r0[i] * (256 - f) + r0[i1] * f;
            const uint32_t bot = r1[i] * (256 - f) + r1[i1] * f;
            d[x] = (uint8_t)((top * (256 - fy) + bot * fy + 32768) >> 16);
        }
    }
}

void integral(const uint8_t* img, int w, int h, int stride, uint32_t* ii, uint32_t* sq) {
    memset(ii, 0, (w + 1) * sizeof(uint32_t));
    memset(sq, 0, (w + 1) * sizeof(uint32_t));
    for (int y = 0; y < h; y++) {
        const uint8_t* p = img + y * stride;
        const uint32_t* ip = ii + y * FD_STRIDE;
        const uint32_t* qp = sq + y * FD_STRIDE;
        uint32_t* io = ii + (y + 1) * FD_STRIDE;
        uint32_t* qo = sq + (y + 1) * FD_STRIDE;
        uint32_t rs = 0, rq = 0;
        io[0] = qo[0] = 0;
        for (int x = 0; x < w; x++) {
            const uint32_t v = p[x];
            rs += v;
            rq += v * v;
            io[x + 1] = ip[x + 1] + rs;
            qo[x + 1] = qp[x + 1] + rq;
        }
    }
}

uint32_t isqrt64(uint64_t v) {
    uint32_t r = (uint32_t)sqrtf((float)v);   // single-precision FPU, then fix up to floor
    while ((uint64_t)r * r > v) r--;
    while ((uint64_t)(r + 1) * (r + 1) <= v) r++;
    return r;
}

}  // namespace fd
