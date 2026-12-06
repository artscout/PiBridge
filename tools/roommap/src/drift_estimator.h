// SPDX-License-Identifier: MIT
// PiBridge (2026-12-05): the drift estimator of `pibridge-roommap auto --track` / `--confirm`
// (docs/research/head-yaw-correction.md C). Pure: fed with pooled window fits of the relocaliser (room_from_world over
// a 4 s window), it decides when the tracker world has drifted from the start offset O and what offset to write; the
// applier in pibridge-headtrack (world.h drift_step) then turns the world about the head while the user turns.
//
// Per fit: the quality gates (frames, inliers, rms, frame spread, no loss / still period in the window). State: the
// start offset O, the filtered drift target D_hat (yaw and horizontal translation, identity at the start), a buffer of
// the last N fits' residuals D_k = inv(O) * F_k. With >= 3 fits buffered: the median yaw, the fits within `agree_deg`
// of it agree, fewer than `consensus_min` agreeing = no consensus (a lone outlier never moves anything). A consensus is
// plausible when it is within 0.5 deg + 3 deg/min x (time since D_hat last changed) of D_hat (+5 deg for 60 s after a
// tracker loss and after the start); an implausible one is counted and after `implausible_run` in a row taken as a
// confirmed jump (`snap`). Accepted: D_hat = the candidate, the offset O * D_hat is to be written when it differs from
// the last written one by over 0.1 deg or 5 mm (a creep adds up). Vertical: not estimated (the chaperone carries the
// floor); the offset's y is 0.
#pragma once

#include "pibridge/cam/geom.h"

#include <cstddef>
#include <deque>
#include <string>

namespace pibridge::roommap::drift {

using cam::geom::Vec3;

struct Params {
    std::size_t min_frames = 15;        ///< a fit needs this many frames in its window
    std::size_t min_inliers = 300;      ///< ... and inliers
    double max_rms_deg = 1.0;           ///< ... and a reprojection rms under this
    double max_spread_deg = 3.0;        ///< ... and a per-frame hypothesis spread under this
    double max_spread_m = 0.15;         ///< ... and this
    std::size_t buffer = 5;             ///< fits kept (about 25 s at one per 5 s)
    std::size_t consensus_min = 3;      ///< agreeing fits for a decision
    double agree_deg = 0.6;             ///< agreeing = within this of the median yaw
    double plaus_floor_deg = 0.5;       ///< plausibility: |candidate - D_hat| <= floor + rate x elapsed
    double plaus_rate_deg_min = 3.0;    ///< (the measured drift is 0.6-1.7 deg/min and swings)
    std::size_t implausible_run = 5;    ///< implausible consensuses in a row taken as a confirmed jump
    double post_loss_s = 60.0;          ///< after a tracker loss (and the start) the gate is widened ...
    double post_loss_extra_deg = 5.0;   ///< ... by this
    double write_min_deg = 0.1;         ///< a change under this and write_min_m is not written
    double write_min_m = 0.005;
    double snap_deg = 5.0;              ///< a change over this or snap_m is marked `snap` (glided in at once)
    double snap_m = 0.25;
    /// The SteamVR backend: its chaperone carries the floor, a correction's vertical is written as 0. The Monado
    /// backend has no chaperone: the room map's floor is the floor, the vertical is kept.
    bool floor_from_chaperone = true;
};

/// One pooled window fit F = room_from_world (yaw about +Y in degrees, translation m) with its quality numbers.
struct Fit {
    double t_s = 0;             ///< the window's centre time (s; any clock shared with Estimator's t0_s)
    double yaw_deg = 0;
    Vec3 t{0.0, 0.0, 0.0};
    Vec3 head{0.0, 0.0, 0.0};  ///< the ring head position at the window's centre (world frame)
    std::size_t frames = 0;
    std::size_t inliers = 0;
    double rms_deg = 0;
    double spread_deg = 0;      ///< per-frame hypothesis scatter (JointFit::hyp_rms_deg / hyp_rms_m)
    double spread_m = 0;
    bool loss = false;          ///< a ring sample in the window had no position (3DoF)
    bool still = false;         ///< the ring stood still in the window (the gyro hold's regime)
};

/// D_hat: the drift from the start, world_start_from_world_now (yaw deg about +Y, translation m, y unused).
struct Target {
    double yaw_deg = 0;
    Vec3 t{0.0, 0.0, 0.0};
};

enum class Verdict {
    Gated,       ///< the fit failed a quality gate (why says which)
    Buffered,    ///< taken into the buffer, not enough fits yet
    NoConsensus, ///< fewer than consensus_min fits agree with the median
    Implausible, ///< a consensus too far from D_hat for the time elapsed (counted)
    Accepted,    ///< D_hat updated (write says whether the offset changes enough to be written)
    Jump,        ///< accepted after implausible_run implausible consensuses in a row: written with snap
};

struct Decision {
    Verdict verdict = Verdict::Gated;
    std::string why;
    // the fit's own residual (every fit that passed the gates)
    double resid_yaw_deg = 0; ///< yaw of D_k = inv(O) * F_k
    double head_err_m = 0;    ///< |D_k(head) - head| horizontal: the head's position error this fit implies
    double resid_y_m = 0;     ///< the vertical residual (logged, not corrected)
    // Accepted / Jump
    bool write = false;        ///< the change is beyond write_min_deg / write_min_m
    bool snap = false;         ///< ... and beyond snap_deg / snap_m (or a Jump)
    double dyaw_deg = 0;       ///< the change of D_hat
    double dpos_m = 0;         ///< ... at the latest head, horizontal
    double offset_yaw_deg = 0; ///< the offset to write: O * D_hat (room_from_world), yaw
    Vec3 offset_t{0.0, 0.0, 0.0}; ///< ... translation, y = 0
};

class Estimator {
public:
    /// `start_yaw_deg`, `start_t`: the start offset O (room_from_world at placement); `t0_s`: now (the start counts
    /// as a loss: the first consensus is taken with the widened gate).
    Estimator(double start_yaw_deg, const Vec3& start_t, double t0_s, Params p = {});

    Decision fit(const Fit& f);
    /// A tracker loss seen in the ring at `t_s`: the buffer is cleared, the gate widened for post_loss_s.
    void loss(double t_s);

    const Target& target() const { return target_; }
    const Target& written() const { return written_; }
    const Params& params() const { return p_; }
    std::size_t buffered() const { return buf_.size(); }
    std::size_t jumps() const { return jumps_; }
    std::size_t implausible_run() const { return implausible_; }
    /// The offset O * d (room_from_world; y = 0).
    void offset_of(const Target& d, double& yaw_deg, Vec3& t) const;

private:
    struct Entry {
        double t_s;
        double yaw_deg; ///< yaw of D_k
        Vec3 t;         ///< translation of D_k
        Vec3 head;
        double ex, ez;  ///< the head's position error under D_k
    };
    Params p_;
    double o_yaw_deg_;
    Vec3 o_t_;
    Target target_;  ///< D_hat: the last accepted consensus
    Target written_; ///< the last target written (the write deadband is against this, so a creep adds up)
    double t_change_;
    double t_loss_;
    std::deque<Entry> buf_;
    std::size_t implausible_ = 0, jumps_ = 0;
};

/// Wrap to (-180, 180].
double wrap_deg(double a);
/// Rotation of `v` about +Y by `deg`.
Vec3 rot_y(double deg, const Vec3& v);

} // namespace pibridge::roommap::drift
