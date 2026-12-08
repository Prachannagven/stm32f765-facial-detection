#!/usr/bin/env python3
"""Convert an OpenCV cascade XML (Haar new/old format, or LBP) into a C header.

Fixed-point formats (shared with ref_detector.py and src/vision/detect.cpp):
  Haar node threshold : int32 Q24.  Node goes left iff  F << 24 < thr_q24 * nf  (int64),
                        F = sum(w_i * rectsum_i) (exact integer), nf = isqrt(A*sqsum - sum^2)
                        over the window's inner rect (1,1,W-2,H-2), nf = 1 if var <= 0.
  Leaf value / stage threshold : int32 Q16.  Stage passes iff sum(leaves) >= stage_thr.
  LBP : exact integer (8-bit code, 256-bit subset bitmask), no normalisation.

Rect corners are emitted as offsets into an integral image with a fixed row stride
(--stride, = base width + 1), so the device does no per-feature address math.
Arrays are in evaluation order, so the first FC_HOT_* entries cover the hot stages
and can be memcpy'd into DTCM at init.

Usage: cascade_convert.py IN.xml OUT.h [--stages N] [--stride S] [--hot-bytes B]
Also importable: load_cascade(path) -> dict, used by ref_detector.py.
"""
import argparse, math, re, sys, xml.etree.ElementTree as ET

Q_THR, Q_LEAF = 24, 16


def _nums(text):
    return [float(t) for t in text.split()]


def _parse_new(root):
    c = root.find('cascade')
    ftype = (c.findtext('featureType') or 'HAAR').strip().upper()
    W, H = int(c.findtext('width')), int(c.findtext('height'))
    stages = []
    for st in c.find('stages'):
        weaks = []
        for wc in st.find('weakClassifiers'):
            vals = wc.findtext('internalNodes').split()
            leaves = _nums(wc.findtext('leafValues'))
            per = 12 if ftype == 'LBP' else 4
            nodes = []
            for i in range(0, len(vals), per):
                l, r, f = int(vals[i]), int(vals[i + 1]), int(vals[i + 2])
                if ftype == 'LBP':
                    nodes.append(dict(left=l, right=r, feat=f, subset=[int(v) & 0xFFFFFFFF for v in vals[i + 3:i + 11]]))
                else:
                    nodes.append(dict(left=l, right=r, feat=f, thr=float(vals[i + 3])))
            weaks.append(dict(nodes=nodes, leaves=leaves))
        stages.append(dict(thr=float(st.findtext('stageThreshold')), weaks=weaks))
    feats = []
    for f in c.find('features'):
        if ftype == 'LBP':
            feats.append([[int(v) for v in f.findtext('rect').split()]])
        else:
            if (f.findtext('tilted') or '0').strip() not in ('0', ''):
                sys.exit('tilted Haar features are not supported')
            feats.append([[int(v[0]), int(v[1]), int(v[2]), int(v[3]), float(v[4])]
                          for v in (r.text.split() for r in f.find('rects'))])
    return dict(type=ftype, W=W, H=H, stages=stages, features=feats)


def _parse_old(c):
    """Old 'opencv-haar-classifier' format: features inline in tree nodes."""
    W, H = (int(v) for v in c.findtext('size').split())
    stages, feats = [], []
    for st in c.find('stages'):
        weaks = []
        for tree in st.find('trees'):
            raw = list(tree)
            nodes, leaves = [], []
            for nd in raw:
                fe = nd.find('feature')
                if (fe.findtext('tilted') or '0').strip() != '0':
                    sys.exit('tilted Haar features are not supported')
                feats.append([[int(v[0]), int(v[1]), int(v[2]), int(v[3]), float(v[4])]
                              for v in (r.text.split() for r in fe.find('rects'))])
                n = dict(feat=len(feats) - 1, thr=float(nd.findtext('threshold')))
                for side in ('left', 'right'):
                    if nd.find(side + '_node') is not None:
                        n[side] = int(nd.findtext(side + '_node'))
                    else:
                        leaves.append(float(nd.findtext(side + '_val')))
                        n[side] = -(len(leaves) - 1)
                nodes.append(n)
            weaks.append(dict(nodes=nodes, leaves=leaves))
        stages.append(dict(thr=float(st.findtext('stage_threshold')), weaks=weaks))
    return dict(type='HAAR', W=W, H=H, stages=stages, features=feats)


def load_cascade(path, max_stages=0):
    root = ET.parse(path).getroot()
    if root.find('cascade') is not None:
        cas = _parse_new(root)
    else:
        cas = _parse_old(root[0])
    if max_stages:
        cas['stages'] = cas['stages'][:max_stages]
    return quantize(cas)


def quantize(cas):
    """Renumber features in evaluation order and add fixed-point fields."""
    order, remap = [], {}
    for st in cas['stages']:
        st['thr_q'] = int(round(st['thr'] * (1 << Q_LEAF)))
        for wk in st['weaks']:
            wk['leaves_q'] = [int(round(v * (1 << Q_LEAF))) for v in wk['leaves']]
            for n in wk['nodes']:
                if n['feat'] not in remap:
                    remap[n['feat']] = len(order)
                    order.append(cas['features'][n['feat']])
                n['feat'] = remap[n['feat']]
                if 'thr' in n:
                    n['thr_q'] = int(round(n['thr'] * (1 << Q_THR)))
                    assert -2**31 <= n['thr_q'] < 2**31
    cas['features'] = order
    if cas['type'] == 'HAAR':
        for f in order:
            for r in f:
                assert r[4] == int(r[4]), 'non-integer rect weight'
                r[4] = int(r[4])
    return cas


def _arr(ctype, name, vals, per_line=16):
    lines = [', '.join(str(v) for v in vals[i:i + per_line]) for i in range(0, len(vals), per_line)]
    return 'static const %s %s[%d] FC_FLASH = {\n  %s\n};\n' % (ctype, name, max(len(vals), 1), ',\n  '.join(lines) or '0')


def emit(cas, src, stride, hot_bytes):
    lbp = cas['type'] == 'LBP'
    W, H = cas['W'], cas['H']
    st_begin, wk_node, nd_feat, nd_thr, nd_l, nd_r, leaves, subsets = [0], [0], [], [], [], [], [], []
    stumps, depth = True, 1
    for st in cas['stages']:
        for wk in st['weaks']:
            ns = wk['nodes']
            stumps &= len(ns) == 1
            for n in ns:
                nd_feat.append(n['feat'])
                nd_l.append(n['left'])
                nd_r.append(n['right'])
                if lbp:
                    subsets += [s if s < 2**31 else s - 2**32 for s in n['subset']]
                else:
                    nd_thr.append(n['thr_q'])
            assert len(wk['leaves_q']) == len(ns) + 1
            leaves += wk['leaves_q']
            wk_node.append(len(nd_feat))
            depth = max(depth, len(ns))
        st_begin.append(len(wk_node) - 1)
    # rects -> integral corner offsets (TL, TR, BL, BR) for row stride `stride`
    rect_begin, ofs, wts = [0], [], []
    for f in cas['features']:
        if lbp:   # one block size; emit the 4x4 corner grid of the 3x3 block layout
            x, y, w, h = f[0]
            assert x + 3 * w <= W and y + 3 * h <= H
            ofs += [(y + j * h) * stride + x + i * w for j in range(4) for i in range(4)]
        else:
            for x, y, w, h, wt in f:
                assert x + w <= W and y + h <= H
                b = y * stride + x
                ofs += [b, b + w, b + h * stride, b + h * stride + w]
                wts.append(wt)
        rect_begin.append(len(wts) if not lbp else len(ofs) // 16)
    assert max(ofs) < 65536, 'stride too large for uint16 offsets'

    # Hot prefix: whole stages whose node+feature data fits in hot_bytes.
    hot_stages, hot_nodes, hot_feats = 0, 0, 0
    for s in range(len(cas['stages'])):
        n_end = wk_node[st_begin[s + 1]]
        f_end = max(nd_feat[:n_end]) + 1
        r_end = rect_begin[f_end]
        size = n_end * (2 + 2 + (32 if lbp else 4)) + (n_end + st_begin[s + 1]) * 4 + r_end * (32 if lbp else 9)
        if size > hot_bytes:
            break
        hot_stages, hot_nodes, hot_feats = s + 1, n_end, f_end
    hot_leaves = hot_nodes + (st_begin[hot_stages] if hot_stages else 0)
    hot_rects = rect_begin[hot_feats] if not lbp else 0

    out = ['/* Generated by tools/cascade_convert.py from %s. Do not edit. */' % src,
           '/* Cascade data: OpenCV, BSD-3/Intel license (see source XML header). */',
           '#pragma once', '#include <stdint.h>', '#ifndef FC_FLASH', '#define FC_FLASH', '#endif',
           '#define FC_LBP %d' % lbp, '#define FC_WIN_W %d' % W, '#define FC_WIN_H %d' % H,
           '#define FC_STRIDE %d' % stride, '#define FC_Q_THR %d' % Q_THR, '#define FC_Q_LEAF %d' % Q_LEAF,
           '#define FC_NUM_STAGES %d' % len(cas['stages']), '#define FC_NUM_WEAK %d' % (len(wk_node) - 1),
           '#define FC_NUM_NODES %d' % len(nd_feat), '#define FC_NUM_LEAVES %d' % len(leaves),
           '#define FC_NUM_FEATURES %d' % len(cas['features']), '#define FC_NUM_RECTS %d' % len(wts),
           '#define FC_STUMPS %d' % stumps, '#define FC_MAX_TREE_NODES %d' % depth,
           '#define FC_HOT_STAGES %d' % hot_stages, '#define FC_HOT_NODES %d' % hot_nodes,
           '#define FC_HOT_FEATURES %d' % hot_feats, '#define FC_HOT_LEAVES %d' % hot_leaves,
           '#define FC_HOT_RECTS %d' % hot_rects, '']
    out.append(_arr('uint16_t', 'fc_stage_weak_begin', st_begin))
    out.append(_arr('int32_t', 'fc_stage_thr', [s['thr_q'] for s in cas['stages']]))
    out.append(_arr('uint16_t', 'fc_weak_node_begin', wk_node))
    out.append(_arr('uint16_t', 'fc_node_feat', nd_feat))
    out.append(_arr('int8_t', 'fc_node_left', nd_l))
    out.append(_arr('int8_t', 'fc_node_right', nd_r))
    out.append(_arr('int32_t', 'fc_leaf', leaves, 8))
    if lbp:
        out.append(_arr('int32_t', 'fc_node_subset', subsets, 8))
        out.append(_arr('uint16_t', 'fc_feat_ofs', ofs))
    else:
        out.append(_arr('int32_t', 'fc_node_thr', nd_thr, 8))
        out.append(_arr('uint16_t', 'fc_feat_rect_begin', rect_begin))
        out.append(_arr('uint16_t', 'fc_rect_ofs', ofs))
        out.append(_arr('int8_t', 'fc_rect_wt', wts, 32))
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('xml')
    ap.add_argument('out')
    ap.add_argument('--stages', type=int, default=0, help='truncate to N stages (0 = all)')
    ap.add_argument('--stride', type=int, default=161, help='integral row stride = base width + 1')
    ap.add_argument('--hot-bytes', type=int, default=16384, help='DTCM budget for hot stages')
    a = ap.parse_args()
    cas = load_cascade(a.xml, a.stages)
    with open(a.out, 'w') as f:
        f.write(emit(cas, a.xml.replace('\\', '/').split('/')[-1], a.stride, a.hot_bytes))


if __name__ == '__main__':
    main()
