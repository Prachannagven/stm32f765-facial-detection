#!/usr/bin/env python3
"""PC-side monitor for the board's USB CDC stream (or a captured file).

Decodes binary face packets  FA CE | frame u16 | n u8 | n x {id,x,y,w,h u16, hits u8} | crc8(0x07)
and text timing reports ("T ..." lines, every SchedParams::stats_every frames), then checks the
acceptance targets: fps >= 24, max total <= 41666 us, over_budget == 0.

  fd_monitor.py --port /dev/ttyACM0 [--seconds 30] [--log run.bin]   (needs pyserial)
  fd_monitor.py --file run.bin
Exit code 0 = all reports met the targets.
"""
import argparse, re, sys, time

FPS_MIN, FRAME_US_MAX = 24.0, 41666


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.packets, self.bad_crc, self.reports, self.cur = [], 0, [], None

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(b'\xfa\xce')
            t = self.buf.find(b'T ')
            if t >= 0 and (i < 0 or t < i):          # text line
                e = self.buf.find(b'\n', t)
                if e < 0:
                    return
                self.text(self.buf[t:e].decode(errors='replace').strip())
                del self.buf[:e + 1]
                continue
            if i < 0 or len(self.buf) < i + 5:
                return
            n = self.buf[i + 4]
            size = 5 + 11 * n + 1
            if len(self.buf) < i + size:
                return
            pkt = bytes(self.buf[i:i + size])
            if crc8(pkt[:-1]) != pkt[-1]:
                self.bad_crc += 1
                del self.buf[:i + 2]                 # resync
                continue
            frame = pkt[2] | pkt[3] << 8
            faces = []
            for k in range(n):
                o = 5 + 11 * k
                v = [pkt[o + 2 * j] | pkt[o + 2 * j + 1] << 8 for j in range(5)]
                faces.append(dict(id=v[0], x=v[1], y=v[2], w=v[3], h=v[4], hits=pkt[o + 10]))
            self.packets.append((frame, faces))
            del self.buf[:i + size]

    def text(self, line):
        m = re.match(r'T frames=(\d+) fps=([\d.]+) over_budget=(\d+) full=(\d+) roi=(\d+)', line)
        if m:
            self.cur = dict(frames=int(m[1]), fps=float(m[2]), over=int(m[3]), stages={})
            self.reports.append(self.cur)
            return
        m = re.match(r'T (\w+)\s+min\s+(\d+) avg\s+(\d+) max\s+(\d+) us', line)
        if m and self.cur is not None:
            self.cur['stages'][m[1]] = tuple(int(m[k]) for k in (2, 3, 4))


def summary(p):
    ok = True
    frames = [f for f, _ in p.packets]
    gaps = sum(1 for a, b in zip(frames, frames[1:]) if (b - a) & 0xFFFF != 1)
    ids = sorted({f['id'] for _, fs in p.packets for f in fs})
    print('packets %d (crc errors %d, frame gaps %d), track ids seen %s' % (len(p.packets), p.bad_crc, gaps, ids))
    for r in p.reports:
        tot = r['stages'].get('total', (0, 0, 0))
        good = r['fps'] >= FPS_MIN and tot[2] <= FRAME_US_MAX and r['over'] == 0
        ok &= good
        print('report: %d frames  %.2f fps  over_budget %d  -> %s' % (r['frames'], r['fps'], r['over'], 'PASS' if good else 'FAIL'))
        for name, (mn, avg, mx) in r['stages'].items():
            print('   %-9s min %6d  avg %6d  max %6d us' % (name, mn, avg, mx))
    if not p.reports:
        print('no timing reports received')
    return ok and p.bad_crc == 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--port')
    src.add_argument('--file')
    ap.add_argument('--seconds', type=float, default=30)
    ap.add_argument('--log', help='save raw bytes (with --port)')
    ap.add_argument('--quiet', action='store_true', help='do not print every face packet')
    a = ap.parse_args()
    p = Parser()
    if a.file:
        p.feed(open(a.file, 'rb').read())
    else:
        import serial
        log = open(a.log, 'wb') if a.log else None
        with serial.Serial(a.port, 115200, timeout=0.1) as s:
            end, shown = time.time() + a.seconds, 0
            while time.time() < end:
                d = s.read(4096)
                if log:
                    log.write(d)
                p.feed(d)
                if not a.quiet:
                    for f, fs in p.packets[shown:]:
                        print('frame %5d: ' % f + ' '.join('#%d(%d,%d %dx%d)' % (x['id'], x['x'], x['y'], x['w'], x['h']) for x in fs))
                    shown = len(p.packets)
    sys.exit(0 if summary(p) else 1)


if __name__ == '__main__':
    main()
