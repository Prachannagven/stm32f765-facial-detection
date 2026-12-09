#!/usr/bin/env python3
"""Recall/precision on data/eval against labels, for:
  ref    : tools/ref_detector.py (fixed point)          [always]
  opencv : cv2.CascadeClassifier float detectMultiScale [if cv2 importable]
  file   : detections from the host runner (--dets FILE, lines "image NAME ..."/"face x y w h n")
A detection matches a label if IoU >= 0.4 (Haar boxes are square, WIDER boxes are tall).
Tracking: eval.py --track data/video/truth.txt TRACKS.txt  (TRACKS = fd_host track stdout);
  exits 1 unless >= 95% of visible frames are tracked with no ID switch or false track.
"""
import argparse, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ref_detector as R
from cascade_convert import load_cascade


def iou(a, b):
    ix = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    i = ix * iy
    return i / float(a[2] * a[3] + b[2] * b[3] - i)


def score(gt, dets, thr):
    tp = fp = fn = 0
    for name, g in gt.items():
        d = list(dets.get(name, []))
        for box in g:
            best = max(range(len(d)), key=lambda k: iou(box, d[k]), default=None)
            if best is not None and iou(box, d[best]) >= thr:
                tp += 1
                d.pop(best)
            else:
                fn += 1
        fp += len(d)
    return tp / max(1, tp + fn), tp / max(1, tp + fp), tp, fp, fn


def read_dets(path):
    out, cur = {}, None
    for line in open(path):
        t = line.split()
        if t and t[0] == 'image':
            cur = os.path.splitext(t[1])[0]
            out[cur] = []
        elif t and t[0] == 'face':
            out[cur].append(tuple(map(int, t[1:5])))
    return out


def eval_track(truth_path, tracks_path, iou_thr):
    truth = {int(t[0]): (list(map(float, t[1:5])), int(t[5])) for t in (l.split() for l in open(truth_path))}
    tracks = {}
    for line in open(tracks_path):
        t = line.split()
        if t and t[0] == 'F':
            tracks[int(t[1])] = [(int(a.split(':')[0]), tuple(map(int, a.split(':')[1].split(',')))) for a in t[3:]]
    first_vis = min(f for f, (_, v) in truth.items() if v)
    acquired, ids, errs, fp, vis_frames, hit_frames = None, [], [], 0, 0, 0
    for f in sorted(truth):
        (cx, cy, w, h), vis = truth[f]
        g = (cx - w / 2, cy - h / 2, w, h)
        best = max(tracks.get(f, []), key=lambda tr: iou(g, tr[1]), default=None)
        ok = best is not None and iou(g, best[1]) >= iou_thr
        fp += len(tracks.get(f, [])) - (1 if ok else 0)
        if vis:
            vis_frames += 1
            hit_frames += ok
        if ok:
            if acquired is None and f >= first_vis:
                acquired = f
            ids.append(best[0])
            b = best[1]
            errs.append(((b[0] + b[2] / 2 - cx) ** 2 + (b[1] + b[3] / 2 - cy) ** 2) ** 0.5)
    switches = sum(1 for a, b in zip(ids, ids[1:]) if a != b)
    lat = 'never' if acquired is None else '%d frames (%.0f ms @24fps)' % (acquired - first_vis, (acquired - first_vis) * 1000 / 24)
    print('face fully visible from frame %d; acquired after %s' % (first_vis, lat))
    print('tracked %d/%d visible frames, id switches %d, false track-frames %d' % (hit_frames, vis_frames, switches, fp))
    if errs:
        print('centre error: mean %.2f px, max %.2f px' % (sum(errs) / len(errs), max(errs)))
    return hit_frames >= 0.95 * vis_frames and switches == 0 and fp == 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cascade', nargs='?')
    ap.add_argument('--track', nargs=2, metavar=('TRUTH', 'TRACKS'))
    ap.add_argument('--eval-dir', default=os.path.join(os.path.dirname(__file__), '..', 'data', 'eval'))
    ap.add_argument('--dets', help='host runner output to score as well')
    ap.add_argument('--scale', type=float, default=1.25)
    ap.add_argument('--min-neighbors', type=int, default=3)
    ap.add_argument('--iou', type=float, default=0.4)
    a = ap.parse_args()
    if a.track:
        sys.exit(0 if eval_track(a.track[0], a.track[1], 0.3) else 1)
    gt = {}
    for line in open(os.path.join(a.eval_dir, 'labels.txt')):
        t = line.split()
        v = list(map(int, t[1:]))
        gt[t[0]] = [v[i:i + 4] for i in range(0, len(v), 4)]
    cas = load_cascade(a.cascade)
    results = {'ref': {}}
    try:
        import cv2
        cc = cv2.CascadeClassifier(a.cascade)
        results['opencv'] = {}
    except ImportError:
        cc = None
    for name in gt:
        img = R.read_pnm(os.path.join(a.eval_dir, name + '.pgm'))
        hits = R.detect_raw(cas, img, a.scale)
        results['ref'][name] = [f[:4] for f in R.group_rects([h[3:] for h in hits], a.min_neighbors)]
        if cc is not None:
            r = cc.detectMultiScale(img, scaleFactor=a.scale, minNeighbors=a.min_neighbors)
            results['opencv'][name] = [tuple(map(int, b)) for b in r]
    if a.dets:
        results['file'] = read_dets(a.dets)
    print('%d images, %d faces, IoU >= %.2f' % (len(gt), sum(map(len, gt.values())), a.iou))
    for k, d in results.items():
        print('%-7s recall %.3f precision %.3f  (tp %d fp %d fn %d)' % ((k,) + score(gt, d, a.iou)))


if __name__ == '__main__':
    main()
