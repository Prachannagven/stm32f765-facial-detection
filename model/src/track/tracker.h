// Multi-face tracker: Kalman (cx, cy, w, h, vx, vy) + SAD template refinement + greedy IoU matching.
#pragma once
#include <stdint.h>
#include "vision.h"

namespace fd {

// State (cx, cy, w, h, vx, vy) with block-diagonal Q/R, which splits exactly into two
// constant-velocity [p, v] filters (x, y) and two random-walk scalars (w, h). Units: base px, frames.
struct Kalman {
    float x[6];       // cx, cy, w, h, vx, vy
    float pp[2][3];   // per axis (x, y): P00, P01, P11
    float ps[2];      // var(w), var(h)
    void init(float cx, float cy, float w, float h, float pos_var, float vel_var);
    void predict(float q_pos, float q_vel, float q_size);
    void update_pos(float zx, float zy, float r);
    void update_size(float zw, float zh, float r);
};

struct TrackParams {
    uint8_t confirm_hits = 2;     // detections needed to confirm a track
    uint8_t max_misses = 3;       // detection passes without a match before dropping
    uint8_t iou_pct = 30;         // min IoU (%) to match a detection to a track
    uint8_t max_sad = 28;         // template match rejected above this mean abs diff per pixel
    float q_pos = 0.5f, q_vel = 0.3f, q_size = 0.2f;
    float r_det = 4.0f, r_tmpl = 2.0f, r_size = 6.0f;
};

struct TrackOut { uint16_t id; Rect r; uint8_t confirmed, age_misses; uint16_t hits; };

// Template SAD search: best offset (dx, dy) in [-R, R] of tmpl (T x T) inside win ((T+2R)^2).
uint32_t sad_search(const uint8_t* win, const uint8_t* tmpl, int T, int R, int& dx, int& dy);

class Tracker {
public:
    TrackParams p;
    void reset();
    void predict();
    void refine(const Gray& img);                                   // template step, every frame
    // Call when a (possibly multi-frame) full detection pass starts on a snapshot of this frame.
    void mark_snapshot();
    // Detections and the image they were computed on. spawn=false for ROI passes.
    // stale=true: detections refer to the mark_snapshot() frame; they are matched against where each
    // track was then and applied shifted by the track's motion since.
    void update(const Face* f, int n, const Gray& img, bool spawn, bool stale = false);
    int outputs(TrackOut* out, int max) const;                     // confirmed tracks
    int rois(Rect* out, int max, int img_w, int img_h) const;      // search areas for ROI detection
    int count() const;

private:
    struct Track {
        uint16_t id, hits;
        uint8_t state, misses;   // state: 0 free, 1 tentative, 2 confirmed
        bool has_snap;
        float snap[2];           // centre at mark_snapshot()
        Kalman kf;
        uint8_t tmpl[FD_TMPL * FD_TMPL];
        bool has_tmpl;
    };
    void grab_template(Track& t, const Gray& img, const Face& f);
    Track t_[FD_MAX_TRACKS];
    uint16_t next_id_ = 1;
};

int iou_pct(const Rect& a, const Rect& b);

}  // namespace fd
