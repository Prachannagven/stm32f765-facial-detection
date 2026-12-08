#!/usr/bin/env python3
"""Build the small labeled eval set (data/eval/) from WIDER FACE val, run with .venv/bin/python.

Only the selected JPEGs are pulled out of the remote WIDER_val.zip via HTTP range requests.
Selection ("easy-like", documented in README): 1-3 faces, every face valid, no heavy occlusion,
typical pose; after a 4:3 crop scaled to 160x120 every face is 24..110 px; at most 4 per event.
Output: NAME.pgm (160x120 gray) and labels.txt lines "NAME x y w h [x y w h ...]".
Also downloads the cascade XMLs into data/cascades/ and renders data/video/: a synthetic
120-frame sequence (pan/zoom/noise over eval image w00, face enters from off-frame) with
truth.txt lines "frame cx cy w h visible".
"""
import io, os, sys, urllib.request, zipfile
import cv2
import numpy as np

HF = 'https://huggingface.co/datasets/CUHK-CSE/wider_face/resolve/main/data/'
CV = 'https://raw.githubusercontent.com/opencv/opencv/4.x/data/'
CASCADES = ['haarcascades/haarcascade_frontalface_default.xml', 'haarcascades/haarcascade_frontalface_alt2.xml',
            'lbpcascades/lbpcascade_frontalface_improved.xml',
            'haarcascades_cuda/haarcascade_frontalface_alt2.xml']   # old format, parser test
OUT_W, OUT_H, N_IMAGES = 160, 120, 50


class HttpFile(io.RawIOBase):
    """Seekable read-only file over HTTP range requests (enough for zipfile)."""
    def __init__(self, url):
        self.url, self.pos = url, 0
        with urllib.request.urlopen(urllib.request.Request(url, method='HEAD')) as r:
            self.size = int(r.headers['Content-Length'])

    def seekable(self): return True
    def readable(self): return True
    def tell(self): return self.pos

    def seek(self, off, whence=0):
        self.pos = [off, self.pos + off, self.size + off][whence]
        return self.pos

    def read(self, n=-1):
        end = self.size if n < 0 else min(self.size, self.pos + n)
        if end <= self.pos:
            return b''
        req = urllib.request.Request(self.url, headers={'Range': 'bytes=%d-%d' % (self.pos, end - 1)})
        with urllib.request.urlopen(req) as r:
            data = r.read()
        self.pos += len(data)
        return data

    def readinto(self, b):
        d = self.read(len(b))
        b[:len(d)] = d
        return len(d)


def parse_gt(text):
    lines, i, out = text.splitlines(), 0, []
    while i < len(lines):
        name, n = lines[i].strip(), int(lines[i + 1])
        boxes = [list(map(int, l.split())) for l in lines[i + 2:i + 2 + max(n, 1)]]
        out.append((name, boxes[:n]))
        i += 2 + max(n, 1)
    return out


def select(entries):
    picked, per_event = [], {}
    for name, boxes in entries:
        ev = name.split('/')[0]
        if not 1 <= len(boxes) <= 3 or per_event.get(ev, 0) >= 4:
            continue
        # blur expr illum invalid occl pose
        if any(b[7] or b[8] == 2 or b[9] or b[2] <= 0 for b in boxes):
            continue
        picked.append((name, boxes))
        per_event[ev] = per_event.get(ev, 0) + 1
    return picked


def crop_scale(img, boxes):
    h, w = img.shape
    cw, ch = (h * 4 // 3, h) if h * 4 // 3 <= w else (w, w * 3 // 4)
    x0 = min(b[0] for b in boxes); x1 = max(b[0] + b[2] for b in boxes)
    y0 = min(b[1] for b in boxes); y1 = max(b[1] + b[3] for b in boxes)
    cx = int(np.clip((x0 + x1) // 2 - cw // 2, 0, w - cw)); cy = int(np.clip((y0 + y1) // 2 - ch // 2, 0, h - ch))
    if x0 < cx or y0 < cy or x1 > cx + cw or y1 > cy + ch:
        return None
    k = OUT_W / cw
    out = [[round((b[0] - cx) * k), round((b[1] - cy) * k), round(b[2] * k), round(b[3] * k)] for b in boxes]
    if any(not 24 <= min(b[2], b[3]) or max(b[2], b[3]) > 110 for b in out):
        return None
    return cv2.resize(img[cy:cy + ch, cx:cx + cw], (OUT_W, OUT_H), interpolation=cv2.INTER_AREA), out


def main():
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data')
    os.makedirs(os.path.join(root, 'cascades'), exist_ok=True)
    for c in CASCADES:
        dst = os.path.join(root, 'cascades', ('old_' if 'cuda' in c else '') + c.split('/')[-1])
        if not os.path.exists(dst):
            urllib.request.urlretrieve(CV + c, dst)
    ev = os.path.join(root, 'eval')
    if not os.path.exists(os.path.join(ev, 'labels.txt')):
        fetch_wider(ev)
    make_video(ev, os.path.join(root, 'video'))


def make_video(ev, out, n=120):
    name, *box = open(os.path.join(ev, 'labels.txt')).readline().split()
    fx, fy, fw, fh = map(int, box)
    src = cv2.imread(os.path.join(ev, name + '.pgm'), cv2.IMREAD_GRAYSCALE)
    os.makedirs(out, exist_ok=True)
    rng, truth = np.random.default_rng(1), []
    for t in range(n):
        z = 1 + 0.15 * np.sin(2 * np.pi * t / 60)                  # zoom
        u = -25 + 3 * t if t < 35 else 80 + 30 * np.sin(2 * np.pi * (t - 35) / 40)
        v = 60 + 8 * np.sin(2 * np.pi * t / 50)
        cx, cy = fx + fw / 2, fy + fh / 2
        M = np.float32([[z, 0, u - z * cx], [0, z, v - z * cy]])   # src -> frame
        f = cv2.warpAffine(src, M, (OUT_W, OUT_H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=int(src.mean()))
        f = np.clip(f + rng.normal(0, 2, f.shape), 0, 255).astype(np.uint8)
        cv2.imwrite(os.path.join(out, 'f%04d.pgm' % t), f)
        w, h = fw * z, fh * z
        vis = int(u - w / 2 >= 0 and u + w / 2 <= OUT_W and v - h / 2 >= 0 and v + h / 2 <= OUT_H)
        truth.append('%d %.1f %.1f %.1f %.1f %d' % (t, u, v, w, h, vis))
    with open(os.path.join(out, 'truth.txt'), 'w') as f:
        f.write('\n'.join(truth) + '\n')


def fetch_wider(ev):
    os.makedirs(ev, exist_ok=True)
    split = zipfile.ZipFile(io.BytesIO(urllib.request.urlopen(HF + 'wider_face_split.zip').read()))
    gt = parse_gt(split.read('wider_face_split/wider_face_val_bbx_gt.txt').decode())
    z = zipfile.ZipFile(io.BufferedReader(HttpFile(HF + 'WIDER_val.zip'), 1 << 20))
    labels = []
    for name, boxes in select(gt):
        img = cv2.imdecode(np.frombuffer(z.read('WIDER_val/images/' + name), np.uint8), cv2.IMREAD_GRAYSCALE)
        r = crop_scale(img, boxes)
        if r is None:
            continue
        stem = 'w%02d_' % len(labels) + os.path.basename(name)[:-4]
        cv2.imwrite(os.path.join(ev, stem + '.pgm'), r[0])
        labels.append(stem + ' ' + ' '.join('%d %d %d %d' % tuple(b) for b in r[1]))
        print(len(labels), stem, file=sys.stderr)
        if len(labels) == N_IMAGES:
            break
    with open(os.path.join(ev, 'labels.txt'), 'w') as f:
        f.write('\n'.join(labels) + '\n')


if __name__ == '__main__':
    main()
