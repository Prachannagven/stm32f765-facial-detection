#!/usr/bin/env python3
"""Fixed-point reference detector: the golden model for src/vision (bit-exact).

All integer math here is mirrored 1:1 in C++:
  gray      : y = (77 r + 150 g + 29 b + 128) >> 8
  resize    : bilinear, Q16 source coords, Q8 weights (resize_q)
  pyramid   : s_0 = 1.0 (Q16), s_k+1 = (s_k * round(sf*65536) + 32768) >> 16
              level size = round(base / s); step = step_big if s >= 2.0 else step_small
  cascade   : see tools/cascade_convert.py docstring
  grouping  : OpenCV groupRectangles(eps=0.2) in integers
Prints "lvl x y" raw hits (with --raw) and "x y w h n" grouped faces.
"""
import argparse, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cascade_convert import load_cascade, Q_THR


def read_pnm(path):
    """PGM (P5) / PPM (P6), 8-bit. Returns uint8 gray HxW."""
    with open(path, 'rb') as f:
        data = f.read()
    toks, pos = [], 0
    while len(toks) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos)
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        toks.append(data[pos:end])
        pos = end
    pos += 1
    w, h = int(toks[1]), int(toks[2])
    if toks[0] == b'P5':
        return np.frombuffer(data, np.uint8, w * h, pos).reshape(h, w)
    rgb = np.frombuffer(data, np.uint8, w * h * 3, pos).reshape(h, w, 3).astype(np.int32)
    return ((77 * rgb[..., 0] + 150 * rgb[..., 1] + 29 * rgb[..., 2] + 128) >> 8).astype(np.uint8)


def write_pgm(path, img):
    with open(path, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(np.ascontiguousarray(img, np.uint8).tobytes())


def equalize(img):
    hist = np.bincount(img.ravel(), minlength=256).astype(np.int64)
    cdf = np.cumsum(hist)
    n, cmin = int(cdf[-1]), int(cdf[hist > 0][0])
    if n == cmin:
        return img.copy()
    lut = np.clip(((cdf - cmin) * 255 + (n - cmin) // 2) // (n - cmin), 0, 255).astype(np.uint8)
    return lut[img]


def _coords(r0, n, s, lim):
    """Q16 source coordinate per destination index -> (index, Q8 frac)."""
    f = (r0 << 16) + (((2 * np.arange(n, dtype=np.int64) + 1) * s) >> 1) - 32768
    f = np.maximum(f, 0)
    i, fr = f >> 16, (f >> 8) & 255
    over = i >= lim - 1
    i[over], fr[over] = lim - 1, 0
    return i, fr


def resize_q(src, rx, ry, s, dw, dh):
    """Bilinear: dst(x,y) samples src at (rx,ry) + ((x+.5)*s - .5), s in Q16 src px / dst px."""
    sh, sw = src.shape
    ix, fx = _coords(rx, dw, s, sw)
    iy, fy = _coords(ry, dh, s, sh)
    ix1, iy1 = np.minimum(ix + 1, sw - 1), np.minimum(iy + 1, sh - 1)
    S = src.astype(np.int64)
    fx, fy = fx[None, :], fy[:, None]
    top = S[iy][:, ix] * (256 - fx) + S[iy][:, ix1] * fx
    bot = S[iy1][:, ix] * (256 - fx) + S[iy1][:, ix1] * fx
    return ((top * (256 - fy) + bot * fy + 32768) >> 16).astype(np.uint8)


def integral(img):
    ii = np.zeros((img.shape[0] + 1, img.shape[1] + 1), np.int64)
    sq = np.zeros_like(ii)
    v = img.astype(np.int64)
    ii[1:, 1:] = v.cumsum(0).cumsum(1)
    sq[1:, 1:] = (v * v).cumsum(0).cumsum(1)
    return ii, sq


def _rsum(ii, ys, xs, x, y, w, h):
    return ii[ys + y, xs + x] - ii[ys + y, xs + x + w] - ii[ys + y + h, xs + x] + ii[ys + y + h, xs + x + w]


def isqrt_vec(v):
    r = np.sqrt(v.astype(np.float64)).astype(np.int64)
    r -= (r * r > v)
    r += ((r + 1) * (r + 1) <= v)
    return r


def eval_cascade(cas, ii, sq, ys, xs):
    """Run the cascade on windows with top-left (xs, ys). Returns bool mask of survivors."""
    W, H, lbp = cas['W'], cas['H'], cas['type'] == 'LBP'
    alive = np.ones(len(xs), bool)
    if not lbp:
        A = (W - 2) * (H - 2)
        s = _rsum(ii, ys, xs, 1, 1, W - 2, H - 2)
        q = _rsum(sq, ys, xs, 1, 1, W - 2, H - 2)
        var = A * q - s * s
        nf = np.where(var > 0, isqrt_vec(np.maximum(var, 0)), 1)
    feats = cas['features']
    idx = np.arange(len(xs))
    for st in cas['stages']:
        y, x = ys[idx], xs[idx]
        acc = np.zeros(len(idx), np.int64)
        for wk in st['weaks']:
            cur = np.zeros(len(idx), np.int64)
            leaf = np.full(len(idx), -1, np.int64)
            for _ in range(len(wk['nodes'])):
                for j, n in enumerate(wk['nodes']):
                    m = (leaf < 0) & (cur == j)
                    if not m.any():
                        continue
                    my, mx = y[m], x[m]
                    if lbp:
                        bx, by, bw, bh = feats[n['feat']][0]
                        blk = [[_rsum(ii, my, mx, bx + i * bw, by + k * bh, bw, bh) for i in range(3)] for k in range(3)]
                        c = blk[1][1]
                        code = ((blk[0][0] >= c) * 128 | (blk[0][1] >= c) * 64 | (blk[0][2] >= c) * 32 |
                                (blk[1][2] >= c) * 16 | (blk[2][2] >= c) * 8 | (blk[2][1] >= c) * 4 |
                                (blk[2][0] >= c) * 2 | (blk[1][0] >= c) * 1)
                        sub = np.array(n['subset'], np.int64)
                        go_left = ((sub[code >> 5] >> (code & 31)) & 1) == 1
                    else:
                        F = sum(r[4] * _rsum(ii, my, mx, *r[:4]) for r in feats[n['feat']])
                        go_left = (F << Q_THR) < n['thr_q'] * nf[idx][m]
                    nxt = np.where(go_left, n['left'], n['right'])
                    is_node = nxt > 0
                    sel = np.flatnonzero(m)
                    cur[sel[is_node]] = nxt[is_node]
                    leaf[sel[~is_node]] = -nxt[~is_node]
            acc += np.array(wk['leaves_q'], np.int64)[leaf]
        keep = acc >= st['thr_q']
        idx = idx[keep]
        if len(idx) == 0:
            break
    alive[:] = False
    alive[idx] = True
    return alive


def pyramid(bw, bh, cas, scale_factor, min_size=0, max_size=0):
    """Yields (s_q16, level_w, level_h)."""
    sf = int(round(scale_factor * 65536))
    s = 65536
    while True:
        lw, lh = ((bw << 16) + s // 2) // s, ((bh << 16) + s // 2) // s
        win = (cas['W'] * s + 32768) >> 16
        if lw < cas['W'] or lh < cas['H'] or (max_size and win > max_size):
            return
        if win >= min_size:
            yield s, lw, lh
        s = (s * sf + 32768) >> 16


def detect_raw(cas, img, scale_factor=1.25, step_small=2, step_big=1, min_size=0, max_size=0):
    hits = []
    bh, bw = img.shape
    for lvl, (s, lw, lh) in enumerate(pyramid(bw, bh, cas, scale_factor, min_size, max_size)):
        lev = resize_q(img, 0, 0, s, lw, lh)
        ii, sq = integral(lev)
        step = step_big if s >= 2 * 65536 else step_small
        gy, gx = np.mgrid[0:lh - cas['H'] + 1:step, 0:lw - cas['W'] + 1:step]
        ys, xs = gy.ravel().astype(np.int64), gx.ravel().astype(np.int64)
        ok = eval_cascade(cas, ii, sq, ys, xs)
        w, h = (cas['W'] * s + 32768) >> 16, (cas['H'] * s + 32768) >> 16
        for y, x in zip(ys[ok], xs[ok]):
            hits.append((lvl, int(x), int(y), (int(x) * s + 32768) >> 16, (int(y) * s + 32768) >> 16, w, h))
    return hits


def group_rects(rects, min_neighbors=3, eps_pct=20):
    """OpenCV groupRectangles in integers. rects: list of (x,y,w,h)."""
    n = len(rects)
    if min_neighbors <= 0:
        return [(x, y, w, h, 1) for x, y, w, h in rects]
    parent = list(range(n))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def similar(a, b):
        d2 = eps_pct * (min(a[2], b[2]) + min(a[3], b[3]))   # delta * 200
        return (200 * abs(a[0] - b[0]) <= d2 and 200 * abs(a[1] - b[1]) <= d2 and
                200 * abs(a[0] + a[2] - b[0] - b[2]) <= d2 and 200 * abs(a[1] + a[3] - b[1] - b[3]) <= d2)

    for i in range(n):
        for j in range(i + 1, n):
            if similar(rects[i], rects[j]):
                ri, rj = find(i), find(j)
                if ri != rj:
                    parent[max(ri, rj)] = min(ri, rj)
    label, cls = {}, []
    for i in range(n):
        r = find(i)
        if r not in label:
            label[r] = len(cls)
            cls.append([0, 0, 0, 0, 0])
        c = cls[label[r]]
        for k in range(4):
            c[k] += rects[i][k]
        c[4] += 1
    avg = [((c[0] * 2 + c[4]) // (2 * c[4]), (c[1] * 2 + c[4]) // (2 * c[4]),
            (c[2] * 2 + c[4]) // (2 * c[4]), (c[3] * 2 + c[4]) // (2 * c[4]), c[4]) for c in cls]
    out = []
    for i, r1 in enumerate(avg):
        n1 = r1[4]
        if n1 <= min_neighbors:
            continue
        inside = False
        for j, r2 in enumerate(avg):
            n2 = r2[4]
            if j == i or n2 <= min_neighbors:
                continue
            dx, dy = r2[2] * eps_pct // 100, r2[3] * eps_pct // 100
            if (r1[0] >= r2[0] - dx and r1[1] >= r2[1] - dy and r1[0] + r1[2] <= r2[0] + r2[2] + dx and
                    r1[1] + r1[3] <= r2[1] + r2[3] + dy and (n2 > max(3, n1) or n1 < 3)):
                inside = True
                break
        if not inside:
            out.append(r1)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cascade')
    ap.add_argument('images', nargs='+')
    ap.add_argument('--stages', type=int, default=0)
    ap.add_argument('--scale', type=float, default=1.25)
    ap.add_argument('--step-small', type=int, default=2)
    ap.add_argument('--step-big', type=int, default=1)
    ap.add_argument('--min-neighbors', type=int, default=3)
    ap.add_argument('--min-size', type=int, default=0)
    ap.add_argument('--equalize', action='store_true')
    ap.add_argument('--raw', action='store_true', help='also print raw window hits')
    a = ap.parse_args()
    cas = load_cascade(a.cascade, a.stages)
    for path in a.images:
        img = read_pnm(path)
        if a.equalize:
            img = equalize(img)
        hits = detect_raw(cas, img, a.scale, a.step_small, a.step_big, a.min_size)
        faces = group_rects([h[3:] for h in hits], a.min_neighbors)
        print('image %s raw %d faces %d' % (os.path.basename(path), len(hits), len(faces)))
        if a.raw:
            for h in hits:
                print('hit %d %d %d' % h[:3])
        for f in faces:
            print('face %d %d %d %d %d' % f)


if __name__ == '__main__':
    main()
