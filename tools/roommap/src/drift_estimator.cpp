// SPDX-License-Identifier: MIT
#include "drift_estimator.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace pibridge::roommap::drift {

namespace g = cam::geom;

double wrap_deg(double a) {
    while (a > 180.0) {
        a -= 360.0;
    }
    while (a <= -180.0) {
        a += 360.0;
    }
    return a;
}

Vec3 rot_y(double deg, const Vec3& v) {
    const double r = deg * M_PI / 180.0, c = std::cos(r), s = std::sin(r);
    return {c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]};
}

namespace {
double median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    const std::size_t n = v.size();
    return n == 0 ? 0.0 : n % 2 == 1 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}
std::string fmt(double x, int prec) {
    char b[64];
    std::snprintf(b, sizeof b, "%.*f", prec, x);
    return b;
}
} // namespace

Estimator::Estimator(double start_yaw_deg, const Vec3& start_t, double t0_s, Params p)
    : p_(p), o_yaw_deg_(start_yaw_deg), o_t_(start_t), t_change_(t0_s), t_loss_(t0_s) {}

void Estimator::loss(double t_s) {
    buf_.clear();
    implausible_ = 0;
    t_loss_ = t_s;
}

void Estimator::offset_of(const Target& d, double& yaw_deg, Vec3& t) const {
    yaw_deg = wrap_deg(o_yaw_deg_ + d.yaw_deg);
    t = g::add(o_t_, rot_y(o_yaw_deg_, d.t));
    if (p_.floor_from_chaperone) {
        t[1] = 0.0; // the chaperone carries the floor
    }
}

Decision Estimator::fit(const Fit& f) {
    Decision d;
    // the quality gates (C): the 1-s first_fix of the live logs scattered 1.2 deg RMS with 7.5 % over 2 deg; a 4-s
    // pooled fit 0.65 deg with 2 %; frame spread and rms are the usable quality numbers, the formal sigma is not
    if (f.loss) {
        d.why = "a tracker loss in the window";
    } else if (f.still) {
        d.why = "the head stood still in the window (the gyro hold's regime)";
    } else if (f.frames < p_.min_frames) {
        d.why = fmt(static_cast<double>(f.frames), 0) + " frames (need " + fmt(static_cast<double>(p_.min_frames), 0) + ")";
    } else if (f.inliers < p_.min_inliers) {
        d.why = fmt(static_cast<double>(f.inliers), 0) + " inliers (need " + fmt(static_cast<double>(p_.min_inliers), 0) + ")";
    } else if (f.rms_deg > p_.max_rms_deg) {
        d.why = "rms " + fmt(f.rms_deg, 2) + " deg (max " + fmt(p_.max_rms_deg, 1) + ")";
    } else if (f.spread_deg > p_.max_spread_deg || f.spread_m > p_.max_spread_m) {
        d.why = "frame spread " + fmt(f.spread_m * 1e3, 0) + " mm / " + fmt(f.spread_deg, 2) + " deg (max " +
                fmt(p_.max_spread_m * 1e3, 0) + " mm / " + fmt(p_.max_spread_deg, 1) + " deg)";
    }
    if (!d.why.empty()) {
        d.verdict = Verdict::Gated;
        return d;
    }
    // the residual D_k = inv(O) * F_k: how far the ring world has drifted from the start; the head's position error
    // it implies is D_k(head) - head (the applier's translation acts on exactly that)
    Entry e;
    e.t_s = f.t_s;
    e.yaw_deg = wrap_deg(f.yaw_deg - o_yaw_deg_);
    e.t = rot_y(-o_yaw_deg_, g::sub(f.t, o_t_));
    e.head = f.head;
    const Vec3 dh = g::sub(g::add(rot_y(e.yaw_deg, f.head), e.t), f.head);
    e.ex = dh[0];
    e.ez = dh[2];
    d.resid_yaw_deg = e.yaw_deg;
    d.head_err_m = std::hypot(e.ex, e.ez);
    d.resid_y_m = e.t[1];
    buf_.push_back(e);
    while (buf_.size() > p_.buffer) {
        buf_.pop_front();
    }
    if (buf_.size() < p_.consensus_min) {
        d.verdict = Verdict::Buffered;
        d.why = fmt(static_cast<double>(buf_.size()), 0) + " of " + fmt(static_cast<double>(p_.consensus_min), 0) + " fits";
        return d;
    }
    // consensus: the median yaw, the fits within agree_deg of it
    std::vector<double> yaws;
    for (const Entry& b : buf_) {
        yaws.push_back(b.yaw_deg);
    }
    const double m = median(yaws);
    std::vector<double> exs, ezs;
    for (const Entry& b : buf_) {
        if (std::fabs(wrap_deg(b.yaw_deg - m)) <= p_.agree_deg) {
            exs.push_back(b.ex);
            ezs.push_back(b.ez);
        }
    }
    if (exs.size() < p_.consensus_min) {
        d.verdict = Verdict::NoConsensus;
        d.why = fmt(static_cast<double>(exs.size()), 0) + " of " + fmt(static_cast<double>(buf_.size()), 0) +
                " fits within " + fmt(p_.agree_deg, 1) + " deg of the median " + fmt(m, 2) + " deg";
        return d;
    }
    // the candidate: yaw m, the median head error of the agreeing fits, as a translation at the latest head
    Target cand;
    cand.yaw_deg = m;
    const Vec3& h = buf_.back().head;
    const Vec3 lever = g::sub(rot_y(m, h), h);
    cand.t = {median(exs) - lever[0], 0.0, median(ezs) - lever[2]};
    // plausibility: the drift since D_hat last changed cannot exceed the rate; widened after a loss and at the start
    const double elapsed = std::max(0.0, f.t_s - t_change_);
    double allow = p_.plaus_floor_deg + p_.plaus_rate_deg_min * elapsed / 60.0;
    if (f.t_s - t_loss_ < p_.post_loss_s) {
        allow += p_.post_loss_extra_deg;
    }
    const double dyaw = wrap_deg(cand.yaw_deg - target_.yaw_deg);
    bool jump = false;
    if (std::fabs(dyaw) > allow) {
        implausible_++;
        if (implausible_ < p_.implausible_run) {
            d.verdict = Verdict::Implausible;
            d.why = "consensus " + fmt(cand.yaw_deg, 2) + " deg is " + fmt(std::fabs(dyaw), 2) + " deg from the target, " +
                    fmt(allow, 2) + " deg allowed after " + fmt(elapsed, 0) + " s (" +
                    fmt(static_cast<double>(implausible_), 0) + " of " + fmt(static_cast<double>(p_.implausible_run), 0) +
                    " in a row)";
            return d;
        }
        jump = true;
        jumps_++;
    }
    // accepted: D_hat = the candidate; the change against the last WRITTEN target (yaw, and the head's position under
    // either) decides the write, so a creep under the deadband adds up instead of being lost
    const Vec3 old_h = g::add(rot_y(written_.yaw_deg, h), written_.t), new_h = g::add(rot_y(cand.yaw_deg, h), cand.t);
    d.dyaw_deg = wrap_deg(cand.yaw_deg - written_.yaw_deg);
    d.dpos_m = std::hypot(new_h[0] - old_h[0], new_h[2] - old_h[2]);
    target_ = cand;
    t_change_ = f.t_s;
    implausible_ = 0;
    d.verdict = jump ? Verdict::Jump : Verdict::Accepted;
    d.write = std::fabs(d.dyaw_deg) >= p_.write_min_deg || d.dpos_m >= p_.write_min_m;
    d.snap = jump || std::fabs(d.dyaw_deg) > p_.snap_deg || d.dpos_m > p_.snap_m;
    if (d.write) {
        written_ = cand;
    }
    offset_of(target_, d.offset_yaw_deg, d.offset_t);
    d.why = (jump ? "confirmed jump: " : "") + fmt(static_cast<double>(exs.size()), 0) + " of " +
            fmt(static_cast<double>(buf_.size()), 0) + " fits agree; drift " + fmt(target_.yaw_deg, 2) + " deg, change " +
            fmt(d.dyaw_deg, 2) + " deg / " + fmt(d.dpos_m * 1e3, 0) + " mm" +
            (d.write ? (d.snap ? " (write, snap)" : " (write)") : " (under the write deadband)");
    return d;
}

} // namespace pibridge::roommap::drift
