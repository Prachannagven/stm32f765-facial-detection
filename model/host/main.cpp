// Host runner.
//   fd_host_X detect [opts] IMG.pgm...   prints "image/hit/face" lines like tools/ref_detector.py
//   fd_host_X track  [opts] DIR [OUTDIR] runs the full app (scheduler+tracker) on DIR/*.pgm|ppm (sorted)
// opts: --raw --equalize --scale F --min-neighbors N --step-small N --step-big N --min-size N
//       --stages N --slice-rows N (detect: resumable pass, N rows per step)
//       --budget-us N (track: per-frame budget on the host clock, forces sliced full passes)
//       --binary (track: emit the target's binary packets)  --stats N (timing report every N frames)
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <string>
#include <vector>
#include "app.h"
#include "vision.h"

using namespace fd;

void fd::fd_write(const void* d, uint32_t n) { fwrite(d, 1, n, stdout); }

static bool read_pnm(const char* path, std::vector<uint8_t>& out, int& w, int& h) {
    FILE* f = fopen(path, "rb");
    if (!f) return false;
    char magic[3] = {0};
    int maxv = 0;
    bool ok = fscanf(f, "%2s", magic) == 1;
    // skip comments between header tokens
    auto num = [&](int& v) {
        int c;
        while ((c = fgetc(f)) != EOF) {
            if (c == '#') { while ((c = fgetc(f)) != EOF && c != '\n') {} }
            else if (!isspace(c)) { ungetc(c, f); break; }
        }
        return fscanf(f, "%d", &v) == 1;
    };
    ok = ok && num(w) && num(h) && num(maxv) && maxv == 255;
    fgetc(f);
    const bool rgb = !strcmp(magic, "P6");
    ok = ok && (rgb || !strcmp(magic, "P5"));
    std::vector<uint8_t> raw(ok ? (size_t)w * h * (rgb ? 3 : 1) : 0);
    ok = ok && fread(raw.data(), 1, raw.size(), f) == raw.size();
    fclose(f);
    if (!ok) return false;
    out.resize((size_t)w * h);
    for (int i = 0; i < w * h; i++)
        out[i] = rgb ? (uint8_t)((77 * raw[3 * i] + 150 * raw[3 * i + 1] + 29 * raw[3 * i + 2] + 128) >> 8) : raw[i];
    return true;
}

static void write_pgm(const std::string& path, const uint8_t* px, int w, int h) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return;
    fprintf(f, "P5\n%d %d\n255\n", w, h);
    fwrite(px, 1, (size_t)w * h, f);
    fclose(f);
}

static std::string base(const std::string& p) { return p.substr(p.find_last_of('/') + 1); }

int main(int argc, char** argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: %s detect|track [opts] inputs...\n", argv[0]);
        return 2;
    }
    const std::string mode = argv[1];
    DetectParams dp;
    bool raw = false, eq = false;
    int slice = 0, budget_us = 0, stats = 0;
    bool binary = false;
    std::vector<std::string> in;
    for (int i = 2; i < argc; i++) {
        std::string a = argv[i];
        auto val = [&]() { return i + 1 < argc ? atof(argv[++i]) : 0.0; };
        if (a == "--raw") raw = true;
        else if (a == "--equalize") eq = true;
        else if (a == "--scale") dp.scale_q16 = (uint32_t)(val() * 65536 + 0.5);
        else if (a == "--min-neighbors") dp.min_neighbors = (uint8_t)val();
        else if (a == "--step-small") dp.step_small = (uint8_t)val();
        else if (a == "--step-big") dp.step_big = (uint8_t)val();
        else if (a == "--min-size") dp.min_size = (uint16_t)val();
        else if (a == "--stages") dp.max_stages = (uint8_t)val();
        else if (a == "--slice-rows") slice = (int)val();
        else if (a == "--budget-us") budget_us = (int)val();
        else if (a == "--binary") binary = true;
        else if (a == "--stats") stats = (int)val();
        else in.push_back(a);
    }
    cascade_init();

    if (mode == "detect") {
        static Detector det;
        for (const auto& path : in) {
            std::vector<uint8_t> img;
            int w, h;
            if (!read_pnm(path.c_str(), img, w, h) || w > FD_BASE_W || h > FD_BASE_H) {
                fprintf(stderr, "%s: unreadable or larger than %dx%d\n", path.c_str(), FD_BASE_W, FD_BASE_H);
                return 1;
            }
            if (eq) equalize(img.data(), w, h);
            det.begin_full(Gray{img.data(), w, h, w}, dp);
            int steps = 0;
            while (!det.step(0xFFFFFFFFu, slice ? slice : 0xFFFFFFFFu)) steps++;
            Face faces[FD_MAX_FACES];
            const int nf = det.faces(faces, FD_MAX_FACES);
            printf("image %s raw %d faces %d\n", base(path).c_str(), det.num_hits(), nf);
            if (raw)
                for (int k = 0; k < det.num_hits(); k++)
                    printf("hit %d %d %d\n", det.hits()[k].lvl, det.hits()[k].lx, det.hits()[k].ly);
            for (int k = 0; k < nf; k++) printf("face %d %d %d %d %d\n", faces[k].x, faces[k].y, faces[k].w, faces[k].h, faces[k].n);
            if (slice) fprintf(stderr, "%s: %u windows, %d slices\n", base(path).c_str(), det.windows(), steps + 1);
        }
        return 0;
    }
    if (mode == "track") {
        // frames: DIR/*.pgm|ppm sorted by name, base size or an integer multiple of it
        std::vector<std::string> files;
        if (DIR* d = opendir(in.at(0).c_str())) {
            while (dirent* e = readdir(d)) {
                std::string n = e->d_name;
                if (n.size() > 4 && (n.substr(n.size() - 4) == ".pgm" || n.substr(n.size() - 4) == ".ppm")) files.push_back(in[0] + "/" + n);
            }
            closedir(d);
        }
        std::sort(files.begin(), files.end());
        const std::string outdir = in.size() > 1 ? in[1] : "";
        static App app;
        app.dp = dp;
        app.sp.text = !binary;
        app.sp.equalize = eq;
        app.sp.stats_every = (uint16_t)stats;
        if (budget_us) {   // host-clock budget, to exercise sliced full passes
            app.sp.budget_cyc = (uint32_t)budget_us * (FD_CPU_HZ / 1000000u);
            app.sp.reserve_cyc = 0;
        }
        app.init();
        std::vector<uint8_t> gray(FD_BASE_W * FD_BASE_H);
        for (const auto& f : files) {
            std::vector<uint8_t> img;
            int w, h;
            if (!read_pnm(f.c_str(), img, w, h) || w % FD_BASE_W || h % FD_BASE_H || w / FD_BASE_W != h / FD_BASE_H) {
                fprintf(stderr, "%s: needs %dx%d or an integer multiple\n", f.c_str(), FD_BASE_W, FD_BASE_H);
                return 1;
            }
            const int k = w / FD_BASE_W;
            for (int y = 0; y < FD_BASE_H; y++)
                for (int x = 0; x < FD_BASE_W; x++) {
                    int acc = 0;
                    for (int j = 0; j < k; j++)
                        for (int i = 0; i < k; i++) acc += img[(y * k + j) * w + x * k + i];
                    gray[y * FD_BASE_W + x] = (uint8_t)((acc + k * k / 2) / (k * k));
                }
            app.sp.out_scale = (uint8_t)k;
            app.process_gray(gray.data(), 0);
            if (!outdir.empty()) {
                app.draw(img.data(), w, h, k);
                write_pgm(outdir + "/" + base(f), img.data(), w, h);
            }
        }
        const Stats& st = app.stats();
        fprintf(stderr, "%lu frames, %u full passes, %u roi passes, %u motion skips, %lu over budget (host clock)\n",
                (unsigned long)app.frame(), app.full_passes, app.roi_passes, app.motion_skips, (unsigned long)st.over_budget);
        return 0;
    }
    fprintf(stderr, "unknown mode %s\n", mode.c_str());
    return 2;
}
