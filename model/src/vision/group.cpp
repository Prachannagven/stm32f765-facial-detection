// OpenCV groupRectangles (eps, minNeighbors) in integers; same partition order as ref_detector.py.
#include "vision.h"

namespace fd {
namespace {

uint16_t g_parent[FD_MAX_HITS];
int16_t g_label[FD_MAX_HITS];
struct Acc { int32_t x, y, w, h, n; };
Acc g_cls[FD_MAX_HITS];

inline int iabs(int v) { return v < 0 ? -v : v; }
inline int imin(int a, int b) { return a < b ? a : b; }

int find(int a) {
    while (g_parent[a] != a) {
        g_parent[a] = g_parent[g_parent[a]];
        a = g_parent[a];
    }
    return a;
}

bool similar(const Rect& a, const Rect& b, int eps_pct) {
    const int d2 = eps_pct * (imin(a.w, b.w) + imin(a.h, b.h));   // delta * 200
    return 200 * iabs(a.x - b.x) <= d2 && 200 * iabs(a.y - b.y) <= d2 &&
           200 * iabs(a.x + a.w - b.x - b.w) <= d2 && 200 * iabs(a.y + a.h - b.y - b.h) <= d2;
}

}  // namespace

int group_rects(const Rect* r, int n, Face* out, int max_out, int min_nb, int eps_pct) {
    if (n > FD_MAX_HITS) n = FD_MAX_HITS;
    if (min_nb <= 0) {
        int k = 0;
        for (; k < n && k < max_out; k++) out[k] = Face{r[k].x, r[k].y, r[k].w, r[k].h, 1};
        return k;
    }
    for (int i = 0; i < n; i++) g_parent[i] = (uint16_t)i;
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++)
            if (similar(r[i], r[j], eps_pct)) {
                const int a = find(i), b = find(j);
                if (a != b) g_parent[a > b ? a : b] = (uint16_t)(a < b ? a : b);
            }
    int ncls = 0;
    for (int i = 0; i < n; i++) g_label[i] = -1;
    for (int i = 0; i < n; i++) {
        const int root = find(i);
        if (g_label[root] < 0) {
            g_label[root] = (int16_t)ncls;
            g_cls[ncls++] = Acc{0, 0, 0, 0, 0};
        }
        Acc& c = g_cls[g_label[root]];
        c.x += r[i].x; c.y += r[i].y; c.w += r[i].w; c.h += r[i].h; c.n++;
    }
    for (int k = 0; k < ncls; k++) {   // rounded average
        Acc& c = g_cls[k];
        const int d = 2 * c.n;
        c.x = (2 * c.x + c.n) / d; c.y = (2 * c.y + c.n) / d; c.w = (2 * c.w + c.n) / d; c.h = (2 * c.h + c.n) / d;
    }
    int nout = 0;
    for (int i = 0; i < ncls && nout < max_out; i++) {
        const Acc& a = g_cls[i];
        if (a.n <= min_nb) continue;
        bool inside = false;
        for (int j = 0; j < ncls && !inside; j++) {
            const Acc& b = g_cls[j];
            if (j == i || b.n <= min_nb) continue;
            const int dx = b.w * eps_pct / 100, dy = b.h * eps_pct / 100;
            inside = a.x >= b.x - dx && a.y >= b.y - dy && a.x + a.w <= b.x + b.w + dx && a.y + a.h <= b.y + b.h + dy &&
                     (b.n > (a.n > 3 ? a.n : 3) || a.n < 3);
        }
        if (!inside) out[nout++] = Face{(int16_t)a.x, (int16_t)a.y, (int16_t)a.w, (int16_t)a.h, (uint16_t)a.n};
    }
    return nout;
}

}  // namespace fd
