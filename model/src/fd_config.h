// Compile-time configuration (tuning knobs that size buffers). Runtime knobs live in
// DetectParams / TrackParams / SchedParams. Override any of these with -D.
#pragma once

#ifndef FD_BASE_W           // detector base image (grayscale), camera frame is decimated to this
#define FD_BASE_W 160
#endif
#ifndef FD_BASE_H
#define FD_BASE_H 120
#endif
#define FD_STRIDE (FD_BASE_W + 1)   // integral row stride; must equal FC_STRIDE of the cascade header

#ifndef FD_MAX_HITS         // raw window hits kept per detection pass (before grouping)
#define FD_MAX_HITS 512
#endif
#ifndef FD_MAX_FACES        // grouped faces returned per pass
#define FD_MAX_FACES 8
#endif
#ifndef FD_MAX_TRACKS
#define FD_MAX_TRACKS 4
#endif
#ifndef FD_TMPL             // tracker template side (px)
#define FD_TMPL 24
#endif
#ifndef FD_SEARCH           // template search radius (template px)
#define FD_SEARCH 8
#endif
#ifndef FD_CPU_HZ
#define FD_CPU_HZ 216000000u
#endif
#ifndef FD_FRAME_BUDGET_US  // 24 fps
#define FD_FRAME_BUDGET_US 41666u
#endif
