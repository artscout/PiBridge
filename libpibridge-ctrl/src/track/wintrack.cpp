// SPDX-License-Identifier: MIT
// PiBridge: the controller tracker after Pimax's LED engine (wintrack.h).
#include "pibridge/ctrl/track/wintrack.h"

#include "pibridge/cam/rustfmt.h"
#include "pibridge/ctrl/track/p3p.h"
#include "pibridge/ctrl/track/quads.h"
#include "pibridge/ctrl/track/trackutil.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <format>
#include <limits>
#include <string_view>

namespace pibridge::ctrl::track {

namespace g = cam::geom;
namespace rf = cam::rfmt;

namespace {

constexpr double G = 9.80665;

/// WT_DEBUG: a per-frame trace on stderr (the bench).
bool wt_debug() {
    static const bool d = std::getenv("WT_DEBUG") != nullptr;
    return d;
}

bool env_flag(const char* name, bool def) {
    const char* e = std::getenv(name);
    if (e == nullptr) {
        return def;
    }
    return std::string_view(e) != "0";
}

/// Minimum-cost assignment of rows to columns (Hungarian, O(n^3), potentials; e-maxx form). Rectangular matrices are
/// padded; the result is the column of each row (-1: none). Costs must be finite.
std::vector<int> hungarian(const std::vector<std::vector<double>>& a) {
    const std::size_t n = a.size();
    const std::size_t m = n == 0 ? 0 : a[0].size();
    if (n == 0 || m == 0) {
        return std::vector<int>(n, -1);
    }
    const bool transposed = n > m;
    const std::size_t R = transposed ? m : n, C = transposed ? n : m; // R <= C
    const auto cost = [&](std::size_t i, std::size_t j) { return transposed ? a[j][i] : a[i][j]; };
    const double INF = std::numeric_limits<double>::infinity();
    std::vector<double> u(R + 1, 0.0), v(C + 1, 0.0);
    std::vector<int> p(C + 1, 0), way(C + 1, 0);
    for (std::size_t i = 1; i <= R; i++) {
        p[0] = static_cast<int>(i);
        std::size_t j0 = 0;
        std::vector<double> minv(C + 1, INF);
        std::vector<char> used(C + 1, 0);
        do {
            used[j0] = 1;
            const std::size_t i0 = static_cast<std::size_t>(p[j0]);
            double delta = INF;
            std::size_t j1 = 0;
            for (std::size_t j = 1; j <= C; j++) {
                if (used[j]) {
                    continue;
                }
                const double cur = cost(i0 - 1, j - 1) - u[i0] - v[j];
                if (cur < minv[j]) {
                    minv[j] = cur;
                    way[j] = static_cast<int>(j0);
                }
                if (minv[j] < delta) {
                    delta = minv[j];
                    j1 = j;
                }
            }
            for (std::size_t j = 0; j <= C; j++) {
                if (used[j]) {
                    u[static_cast<std::size_t>(p[j])] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);
        do {
            const std::size_t j1 = static_cast<std::size_t>(way[j0]);
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }
    std::vector<int> row_to_col(n, -1);
    for (std::size_t j = 1; j <= C; j++) {
        if (p[j] > 0) {
            const std::size_t r = static_cast<std::size_t>(p[j]) - 1, c = j - 1;
            if (transposed) {
                row_to_col[c] = static_cast<int>(r);
            } else {
                row_to_col[r] = static_cast<int>(c);
            }
        }
    }
    return row_to_col;
}

/// Pimax's inlier gate by the nearest LED's distance to the camera.
double gate_px(double d_min) {
    if (d_min < 0.05) {
        return 60.0;
    }
    if (d_min < 0.1) {
        return 10.0;
    }
    if (d_min <= 0.4) {
        return 5.0;
    }
    if (d_min <= 0.7) {
        return 3.0;
    }
    return 1.5;
}

/// The LED projected from `cam_from_model` if visible (z > 1 mm, normal within `cos_vis` of the direction to the
/// camera, inside the image with a 15 px margin).
std::optional<std::pair<double, double>> project_visible(const Cam& cam, const g::Pose& cam_from_model, const Led& led,
                                                         double cos_vis, g::Vec3* pc_out = nullptr) {
    const g::Vec3 pc = cam_from_model.apply(led.p);
    if (pc[2] <= 0.001) {
        return std::nullopt;
    }
    const g::Vec3 nc = g::mat_vec(cam_from_model.r, led.n);
    const g::Vec3 to_cam = g::scale(pc, -1.0 / g::norm(pc));
    if (g::dot(nc, to_cam) < cos_vis) {
        return std::nullopt;
    }
    const auto uv = cam.intr.project(pc);
    if (!uv) {
        return std::nullopt;
    }
    if (uv->first < -15.0 || uv->second < -15.0 || uv->first > cam.intr.width + 15.0 ||
        uv->second > cam.intr.height + 15.0) {
        return std::nullopt;
    }
    if (pc_out != nullptr) {
        *pc_out = pc;
    }
    return uv;
}

} // namespace

WinTracker::WinTracker(WinTrackCfg c, TrackCfg fallback) : cfg(c), fallback_(fallback) {
    // offline tuning knobs (the bench)
    if (const char* e = std::getenv("WT_REVERT")) {
        cfg.revert_rms_px = std::atof(e);
    }
    if (const char* e = std::getenv("WT_RELOCK")) {
        cfg.min_leds_relock = static_cast<std::size_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_P3P_DEG")) {
        cfg.p3p_max_deg = std::atof(e);
    }
    if (const char* e = std::getenv("WT_GATE_SCALE")) {
        cfg.gate_scale = std::atof(e);
    }
    if (const char* e = std::getenv("WT_RELOCK_FRAMES")) {
        cfg.relock_frames = static_cast<std::uint32_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_PIMAX_TEST")) {
        cfg.pimax_test = std::string_view(e) != "0";
        cfg.pimax_test_and = std::string_view(e) == "2";
    }
    if (const char* e = std::getenv("WT_PT_GRAV_RAD")) {
        cfg.pt_grav_rad = std::atof(e);
    }
    if (const char* e = std::getenv("WT_TWIN_COS")) {
        cfg.twin_cos = std::atof(e);
    }
    if (const char* e = std::getenv("WT_TWIN_FRAC")) {
        cfg.twin_frac = std::atof(e);
    }
    if (const char* e = std::getenv("WT_TWIN_WINDOW")) {
        cfg.twin_window = static_cast<std::size_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_TWIN_SPAN")) {
        cfg.twin_span = static_cast<std::size_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_TWIN_FRAMES")) {
        cfg.twin_frames = static_cast<std::size_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_TWIN_MOTION")) {
        cfg.twin_motion = std::atof(e);
    }
    if (const char* e = std::getenv("WT_PUBLISH_LOST")) {
        cfg.publish_lost = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_FAR_LAST")) {
        cfg.far_from_last = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_ACC_HOLD")) {
        cfg.acc_hold = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_FAR_M")) {
        cfg.far_m = std::atof(e);
    }
    if (const char* e = std::getenv("WT_STRONG")) {
        cfg.relock_strong = static_cast<std::size_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_HYP_FEW_RAD")) {
        cfg.hyp_gyro_rad_few = std::atof(e);
    }
    if (const char* e = std::getenv("WT_WARM_S")) {
        cfg.warm_s = std::atof(e);
    }
    if (const char* e = std::getenv("WT_RELOCK_BOX")) {
        cfg.relock_box_frac = std::atof(e);
    }
    if (const char* e = std::getenv("WT_REFIT")) {
        cfg.refit_turned = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_TENTATIVE")) {
        cfg.tentative_below = static_cast<std::size_t>(std::atoi(e));
        cfg.tentative_one_cam = cfg.tentative_below > 0;
    }
    if (const char* e = std::getenv("WT_RELOCK_INIT")) {
        cfg.relock_init_scale = std::atof(e);
    }
    if (const char* e = std::getenv("WT_ASSIGN")) {
        cfg.assign_optimal = std::string_view(e) == "optimal";
    }
    if (const char* e = std::getenv("WT_TENTATIVE_RMS")) {
        cfg.tentative_rms_px = std::atof(e);
    }
    if (const char* e = std::getenv("WT_TENTATIVE_MIN")) {
        cfg.tentative_min_leds = static_cast<std::size_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_TENTATIVE_ONECAM")) {
        cfg.tentative_one_cam = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_WARM_ROT")) {
        // "base,per_s"; "0": the flat 30 deg
        cfg.warm_rot_deg = std::atof(e);
        cfg.warm_rot_deg_per_s = 0.0;
        if (const char* k = std::strchr(e, ',')) {
            cfg.warm_rot_deg_per_s = std::atof(k + 1);
        }
        if (cfg.warm_rot_deg <= 0.0) {
            cfg.warm_rot_deg = 30.0; // off: the flat 30 for one-camera fits too
            cfg.warm_rot_deg_per_s = 0.0;
        }
    }
    if (const char* e = std::getenv("WT_LEVER")) {
        cfg.lever_arm = std::string_view(e) != "0";
        cfg.lever_sign = std::string_view(e) == "-1" ? -1.0 : 1.0;
    }
    if (const char* e = std::getenv("WT_AXES")) {
        cfg.imu_axes_json = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_HOLD_OLDEST")) {
        cfg.window.hold_oldest_few = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_BA_W")) {
        cfg.window.bias_prior_w_a = std::atof(e);
    }
    if (const char* e = std::getenv("WT_BG_W")) {
        cfg.window.bias_prior_w_g = std::atof(e);
    }
    if (const char* e = std::getenv("WT_IMU_SHIFT_MS")) {
        cfg.imu_shift_ms = std::atof(e);
    }
    if (const char* e = std::getenv("WT_ACQ_TILT")) {
        cfg.acq_tilt_deg = std::atof(e);
    }
    if (const char* e = std::getenv("WT_ACQ_CARRY")) {
        cfg.acq_carry_deg = std::atof(e);
    }
    if (const char* e = std::getenv("WT_SEARCH_EVERY")) {
        cfg.search_every = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_PRIOR_OVERRIDE_LEDS")) {
        cfg.prior_override_leds = static_cast<std::size_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_CARRY_R")) {
        cfg.carry_r = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_WARM_POS_FREE")) {
        cfg.warm_pos_free_s = std::atof(e);
    }
    if (const char* e = std::getenv("WT_PRIOR_OVERRIDE")) {
        cfg.prior_override_frames = static_cast<std::uint32_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_PRIOR_OVERRIDE_AFTER")) {
        cfg.prior_override_after = static_cast<std::uint32_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_LABEL_DEG")) {
        cfg.label_max_deg = std::atof(e);
    }
    if (const char* e = std::getenv("WT_LABELS")) {
        cfg.labels = std::string_view(e) != "0";
    }
    if (const char* e = std::getenv("WT_WARM_MIN")) {
        cfg.warm_min_leds = static_cast<std::size_t>(std::atoi(e));
    }
    if (const char* e = std::getenv("WT_WARM_BOX")) {
        cfg.warm_box_frac = std::atof(e);
    }
    for (Hand& h : h_) {
        h.win = Window(cfg.window);
    }
}

std::optional<g::Mat3> aim_from_raw_of(const std::array<double, 3>& v) {
    const double n2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if (n2 <= 0.0 || n2 > 1.0 + 1e-6) {
        return std::nullopt;
    }
    return quat_to_mat({v[0], v[1], v[2], std::sqrt(std::max(0.0, 1.0 - n2))});
}

g::Mat3 WinTracker::dfa(std::size_t slot, const ImuIn* im) const {
    if (!cfg.imu_axes_json || !axes_ready_) {
        return device_from_aim;
    }
    const std::optional<g::Mat3>& afr = im != nullptr && im->aim_from_raw ? im->aim_from_raw : aim_from_raw_default[slot];
    if (!afr) {
        return device_from_aim;
    }
    return g::mat_mul(rjson_[slot], g::transpose(*afr));
}

const Rig& WinTracker::imu_rig(const Rig& rig) {
    if (rig_src_ != &rig || !axes_ready_) {
        for (std::size_t m = 0; m < 2 && m < rig.models.size(); m++) {
            rjson_[m] = rig.models[m].imu_to_device.r;
        }
        axes_ready_ = true;
    }
    if (!cfg.lever_arm) {
        lever_ = {};
        rig_src_ = &rig;
        return rig;
    }
    if (rig_src_ == &rig && imu_rig_) {
        return *imu_rig_;
    }
    Rig r = rig;
    for (std::size_t m = 0; m < 2 && m < r.models.size(); m++) {
        const g::Vec3 L = g::scale(rig.models[m].imu_to_device.t, cfg.lever_sign);
        lever_[m] = L;
        for (Led& led : r.models[m].leds) {
            led.p = g::sub(led.p, L);
        }
        if (rig.prm.quads[m]) {
            QuadParams qp;
            qp.facing_deg = rig.prm.facing_deg;
            r.prm.quads[m] = QuadIndex::build(r.models[m], qp);
        }
    }
    imu_rig_ = std::move(r);
    rig_src_ = &rig;
    return *imu_rig_;
}

g::Vec3 WinTracker::omega_dev(std::size_t slot, std::uint64_t t) const {
    const auto& d = imu_[slot];
    if (d.size() < 2) {
        return {0.0, 0.0, 0.0};
    }
    std::size_t i = d.size() - 1;
    while (i > 1 && d[i].t > t) {
        i--;
    }
    const ImuIn& a = d[i - 1];
    const ImuIn& b = d[i];
    if (b.t <= a.t) {
        return {0.0, 0.0, 0.0};
    }
    const double dt = static_cast<double>(b.t - a.t) * 1e-9;
    const g::Mat3 D = dfa(slot, &b);
    return g::scale(rotvec(g::mat_mul(g::mat_mul(D, g::mat_mul(g::transpose(a.qg), b.qg)), g::transpose(D))), 1.0 / dt);
}

void WinTracker::to_device(std::size_t slot, Fix& fx, std::uint64_t t) const {
    const g::Vec3& L = lever_[slot];
    if (g::norm(L) == 0.0) {
        return;
    }
    // x_body = R x_imu + p, and the model origin sits at x_imu = -L: p_dev = p - R L
    const g::Mat3 r = fx.found.joint.body_from_model.r;
    const auto shift = [&](g::Pose& b) { b.t = g::sub(b.t, g::mat_vec(b.r, L)); };
    shift(fx.found.joint.body_from_model);
    if (fx.found.alt) {
        shift(fx.found.alt->body_from_model);
    }
    if (fx.published) {
        shift(*fx.published);
    }
    if (fx.velocity) {
        // the origin moves with the IMU point plus the turn about it: v_dev = v_imu - R (w x L)
        *fx.velocity = g::sub(*fx.velocity, g::mat_vec(r, g::cross(omega_dev(slot, t), L)));
    }
}

void WinTracker::imu_push(std::size_t slot, const ImuIn& s) {
    for (const auto& row : s.qg) {
        for (const double x : row) {
            if (!std::isfinite(x)) {
                return;
            }
        }
    }
    for (const double x : s.f_aim) {
        if (!std::isfinite(x)) {
            return;
        }
    }
    auto& d = imu_[slot];
    ImuIn in = s;
    if (cfg.imu_shift_ms != 0.0) {
        in.t = static_cast<std::uint64_t>(std::max(0.0, static_cast<double>(s.t) + cfg.imu_shift_ms * 1e6));
    }
    if (!d.empty() && in.t <= d.back().t) {
        return;
    }
    if (cfg.acc_hold && in.f_aim == g::Vec3{0.0, 0.0, 0.0}) {
        // PiBridge: the hint writes f_aim = 0 when no accelerometer sample came with the IMU sample (live 1-2.5 % of
        // samples; the recordings' logs never do); taken as a measurement it is a free fall (9.8 m/s^2 for a step)
        // and the window absorbed it into the biases and the velocity. The previous sample's force is held instead.
        counts.imu_no_acc += 1;
        in.f_aim = d.empty() ? g::Vec3{0.0, G, 0.0} : d.back().f_aim;
    }
    d.push_back(in);
    if (s.world_from_head.t != g::Vec3{0.0, 0.0, 0.0} || s.world_from_head.r != g::IDENTITY) {
        head_seen_ = in.t;
    }
    ImuSample is;
    is.t = in.t;
    is.qg = s.qg;
    is.up_aim = s.up_aim;
    is.up_ok = s.up_ok;
    is.up_body = g::mat_vec(g::transpose(s.world_from_head.r), {0.0, 1.0, 0.0});
    is.still_s = s.still_s;
    fallback_.imu_push(slot, is);
    while (!d.empty() && s.t - d.front().t > 3'000'000'000ull) {
        d.pop_front();
    }
}

WinState WinTracker::lost_pred(std::size_t slot, Hand& hd, std::span<const ImuStep> st, std::uint64_t t) {
    WinState pred = hd.win.predict(st, t);
    const std::uint64_t newest = hd.win.newest().t;
    // carried: the carry is from this loss (after the window's newest frame), recent enough for the IMU buffer to
    // cover the step from it, and the window's own prediction no longer covers the loss
    const bool carried = cfg.carry_r && hd.carry_r && hd.carry_t >= newest && hd.carry_t <= t &&
                         static_cast<double>(sat_sub(t, newest)) * 1e-9 > cfg.carry_after_s &&
                         static_cast<double>(sat_sub(t, hd.carry_t)) * 1e-9 < 2.5;
    if (carried) {
        g::Mat3 r = *hd.carry_r;
        const g::Vec3 bg = hd.win.newest().bg;
        for (const ImuStep& k : steps(slot, hd.carry_t, t, nullptr)) {
            r = g::mat_mul(r, g::rodrigues(g::sub(k.dtheta, g::scale(bg, k.dt))));
        }
        pred.r = r;
    }
    if (cfg.carry_r) {
        hd.carry_r = pred.r;
        hd.carry_t = t;
    }
    return pred;
}

const ImuIn* WinTracker::imu_at(std::size_t slot, std::uint64_t t) const {
    const auto& d = imu_[slot];
    const auto it = std::lower_bound(d.begin(), d.end(), t, [](const ImuIn& e, std::uint64_t x) { return e.t < x; });
    const ImuIn* best = nullptr;
    std::uint64_t bd = 30'000'000;
    for (auto j = it == d.begin() ? it : it - 1; j != d.end() && j <= it; ++j) {
        const std::uint64_t dd = j->t > t ? j->t - t : t - j->t;
        if (dd <= bd) {
            bd = dd;
            best = &*j;
        }
    }
    return best;
}

bool WinTracker::imu_live(std::size_t slot, std::uint64_t t) const {
    return !imu_[slot].empty() && sat_sub(t, imu_[slot].back().t) < 500'000'000 &&
           imu_[slot].back().t + 500'000'000 > t;
}

std::vector<ImuStep> WinTracker::steps(std::size_t slot, std::uint64_t t0, std::uint64_t t1, bool* gap) const {
    std::vector<ImuStep> out;
    if (gap != nullptr) {
        *gap = false;
    }
    const auto& d = imu_[slot];
    if (d.size() < 2 || t1 <= t0) {
        return out;
    }
    std::uint64_t covered_to = t0;
    g::Vec3 last_rate{0.0, 0.0, 0.0};
    g::Vec3 last_f{0.0, G, 0.0};
    for (std::size_t i = 1; i < d.size(); i++) {
        const ImuIn& a = d[i - 1];
        const ImuIn& b = d[i];
        if (b.t <= t0) {
            continue;
        }
        if (a.t >= t1) {
            break;
        }
        const std::uint64_t lo = std::max(a.t, t0), hi = std::min(b.t, t1);
        if (hi <= lo || b.t <= a.t) {
            continue;
        }
        const double full = static_cast<double>(b.t - a.t) * 1e-9;
        const double part = static_cast<double>(hi - lo) * 1e-9;
        const g::Mat3 D = dfa(slot, &b);
        const g::Mat3 Dt = g::transpose(D);
        const g::Vec3 dth_full = rotvec(g::mat_mul(g::mat_mul(D, g::mat_mul(g::transpose(a.qg), b.qg)), Dt));
        const g::Vec3 f = g::mat_vec(D, b.f_aim);
        ImuStep s;
        s.dt = part;
        s.dtheta = g::scale(dth_full, part / full);
        s.f = f;
        out.push_back(s);
        last_rate = g::scale(dth_full, 1.0 / full);
        last_f = f;
        covered_to = hi;
    }
    if (covered_to < t1) {
        // the IMU has not reached the frame yet: hold the last rates (Pimax waits up to 12 ms instead)
        const double dt = static_cast<double>(t1 - covered_to) * 1e-9;
        if (dt < 0.05) {
            ImuStep s;
            s.dt = dt;
            s.dtheta = g::scale(last_rate, dt);
            s.f = last_f;
            out.push_back(s);
            if (gap != nullptr) {
                *gap = true;
            }
        }
    }
    return out;
}

WinTracker::ImuStats WinTracker::imu_stats(std::size_t slot, std::uint64_t t, const g::Vec3& bg,
                                           const g::Vec3& ba) const {
    ImuStats st;
    const auto& d = imu_[slot];
    if (d.size() < 3) {
        return st;
    }
    const g::Mat3 D = dfa(slot, imu_at(slot, t));
    const g::Mat3 Dt = g::transpose(D);
    std::vector<double> gn, an;
    double max_dev = 0.0;
    for (std::size_t i = d.size() - 1; i >= 1 && gn.size() < 16; i--) {
        const ImuIn& a = d[i - 1];
        const ImuIn& b = d[i];
        if (b.t > t + 20'000'000) {
            continue;
        }
        const double dt = static_cast<double>(b.t - a.t) * 1e-9;
        if (dt <= 0.0) {
            continue;
        }
        const g::Vec3 w = g::sub(g::scale(rotvec(g::mat_mul(g::mat_mul(D, g::mat_mul(g::transpose(a.qg), b.qg)), Dt)), 1.0 / dt), bg);
        const g::Vec3 acc = g::sub(g::mat_vec(D, b.f_aim), ba);
        gn.push_back(g::norm(w));
        an.push_back(g::norm(acc));
        max_dev = std::max(max_dev, std::abs(g::norm(acc) - G));
        if (i == 1) {
            break;
        }
    }
    if (gn.size() < 2) {
        return st;
    }
    const auto mean = [](const std::vector<double>& v) {
        double s = 0;
        for (const double x : v) {
            s += x;
        }
        return s / static_cast<double>(v.size());
    };
    const auto sd = [&](const std::vector<double>& v, double m) {
        double s = 0;
        for (const double x : v) {
            s += (x - m) * (x - m);
        }
        return std::sqrt(s / static_cast<double>(v.size()));
    };
    st.ok = true;
    st.mean_g = mean(gn);
    st.std_g = sd(gn, st.mean_g);
    st.max_g = *std::max_element(gn.begin(), gn.end());
    st.mean_a = mean(an);
    st.std_a = sd(an, st.mean_a);
    st.max_dev = max_dev;
    return st;
}

// ---------------------------------------------------------------- matching (Pimax's matcher)

namespace {
/// The fraction of the free blobs inside the box of the pose's projected LEDs (15 px margin, all cameras) that the
/// fit's `matched` inliers leave unexplained; 0 when the box holds no blob.
double box_unexplained(const Rig& rig, const LedModel& model, const g::Pose& body_pose, const std::vector<CamObs>& obs,
                       const std::vector<std::vector<bool>>& used, std::size_t matched, double cos_vis) {
    std::size_t box = 0;
    for (std::size_t ci = 0; ci < rig.cams.size() && ci < obs.size(); ci++) {
        const g::Pose cfm = rig.cams[ci].cam_from_body.compose(body_pose);
        double u0 = 1e9, v0 = 1e9, u1 = -1e9, v1 = -1e9;
        std::size_t n = 0;
        for (const Led& led : model.leds) {
            if (const auto uv = project_visible(rig.cams[ci], cfm, led, cos_vis)) {
                u0 = std::min(u0, uv->first);
                v0 = std::min(v0, uv->second);
                u1 = std::max(u1, uv->first);
                v1 = std::max(v1, uv->second);
                n += 1;
            }
        }
        if (n == 0) {
            continue;
        }
        for (std::size_t b = 0; b < obs[ci].px.size(); b++) {
            const auto& [u, v] = obs[ci].px[b];
            if (!used[ci][b] && u >= u0 - 15.0 && u <= u1 + 15.0 && v >= v0 - 15.0 && v <= v1 + 15.0) {
                box += 1;
            }
        }
    }
    if (box == 0) {
        return 0.0;
    }
    return static_cast<double>(box - std::min(box, matched)) / static_cast<double>(box);
}
} // namespace

std::optional<WinTracker::Match> WinTracker::match(const Rig& rig, std::size_t slot, const WinState& pred,
                                                   const g::Pose& bfw, const std::vector<CamObs>& obs,
                                                   const std::vector<std::vector<bool>>& used) {
    const LedModel& model = rig.models[slot];
    Hand& hd = h_[slot];
    const double cos_vis = std::cos(rf::to_radians(cfg.visible_deg));
    const g::Pose pred_body{g::mat_mul(bfw.r, pred.r), bfw.apply(pred.p)};
    const double radius = hd.frames_tracked < cfg.first_frames ? cfg.radius_first
                          : hd.last_valid < 4                 ? cfg.radius_few
                                                              : cfg.radius;
    // candidate pairs from the prediction, per camera
    struct Pair {
        double d;
        std::size_t cam, led, blob;
        g::Vec3 pc; // predicted LED in the camera frame
    };
    std::vector<Pair> pairs;
    std::size_t blobs_total = 0;
    for (std::size_t ci = 0; ci < rig.cams.size() && ci < obs.size(); ci++) {
        blobs_total += obs[ci].px.size();
        const g::Pose cfm = rig.cams[ci].cam_from_body.compose(pred_body);
        for (std::size_t l = 0; l < model.leds.size(); l++) {
            g::Vec3 pc;
            const auto uv = project_visible(rig.cams[ci], cfm, model.leds[l], cos_vis, &pc);
            if (!uv) {
                continue;
            }
            for (std::size_t b = 0; b < obs[ci].px.size(); b++) {
                if (used[ci][b] || !obs[ci].bearing[b]) {
                    continue;
                }
                const double d = std::hypot(uv->first - obs[ci].px[b].first, uv->second - obs[ci].px[b].second);
                if (d <= radius) {
                    pairs.push_back({d, ci, l, b, pc});
                }
            }
        }
    }
    if (pairs.empty()) {
        counts.miss_no_pairs += 1;
        if (wt_debug()) {
            std::fprintf(stderr, "wt %llu slot %zu MISS no pairs (radius %.0f, blobs %zu)\n",
                         static_cast<unsigned long long>(frame_no_), slot, radius, blobs_total);
        }
        return std::nullopt;
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.d < b.d; });
    // rough matches: greedy one-to-one over the sorted pairs
    std::vector<Pair> rough;
    {
        std::vector<std::vector<bool>> bused(obs.size());
        for (std::size_t ci = 0; ci < obs.size(); ci++) {
            bused[ci].assign(obs[ci].px.size(), false);
        }
        std::vector<std::vector<bool>> lused(obs.size(), std::vector<bool>(model.leds.size(), false));
        for (const Pair& p : pairs) {
            if (bused[p.cam][p.blob] || lused[p.cam][p.led]) {
                continue;
            }
            bused[p.cam][p.blob] = true;
            lused[p.cam][p.led] = true;
            rough.push_back(p);
            if (rough.size() >= 30) {
                break;
            }
        }
    }
    // hypotheses: body_from_model poses
    struct Hyp {
        g::Pose pose;
        int kind;
    };
    std::vector<Hyp> hyps;
    hyps.push_back({pred_body, 0});
    // PiBridge: the blobs still labelled for this controller from the last fits (cfg.labels): P3P on their triples,
    // independent of how far the IMU prediction has run (Constellation's blob recovery)
    if (cfg.labels) {
        for (std::size_t ci = 0; ci < rig.cams.size() && ci < obs.size() && ci < cur_labels_.size(); ci++) {
            std::vector<std::pair<std::size_t, std::size_t>> lab; // (led, blob)
            for (std::size_t b = 0; b < obs[ci].px.size() && b < cur_labels_[ci].size(); b++) {
                const auto& l = cur_labels_[ci][b];
                if (l && l->first == slot && !used[ci][b] && obs[ci].bearing[b] && l->second < model.leds.size()) {
                    lab.emplace_back(l->second, b);
                }
            }
            if (lab.size() < 3) {
                continue;
            }
            const g::Pose body_from_cam = rig.cams[ci].cam_from_body.inverse();
            std::size_t triples = 0;
            for (std::size_t a = 0; a < lab.size() && triples < 10 && hyps.size() < cfg.max_hyp; a++) {
                for (std::size_t b = a + 1; b < lab.size() && triples < 10 && hyps.size() < cfg.max_hyp; b++) {
                    for (std::size_t c = b + 1; c < lab.size() && triples < 10 && hyps.size() < cfg.max_hyp; c++) {
                        triples += 1;
                        const std::array<g::Vec3, 3> y{*obs[ci].bearing[lab[a].second], *obs[ci].bearing[lab[b].second],
                                                       *obs[ci].bearing[lab[c].second]};
                        const std::array<g::Vec3, 3> x{model.leds[lab[a].first].p, model.leds[lab[b].first].p,
                                                       model.leds[lab[c].first].p};
                        for (const g::Pose& cfm : p3p(y, x)) {
                            if (cfm.t[2] <= 0.0 || g::norm(cfm.t) > 2.0) {
                                continue;
                            }
                            const g::Pose bfm = body_from_cam.compose(cfm);
                            if (g::norm(g::sub(bfm.t, pred_body.t)) > cfg.label_max_m ||
                                angle_deg(bfm.r, pred_body.r) > cfg.label_max_deg) {
                                continue;
                            }
                            hyps.push_back({bfm, 4});
                            counts.hyp_label += 1;
                        }
                    }
                }
            }
        }
    }
    // P3P on triples of rough matches of one camera (the first 6 per camera)
    for (std::size_t ci = 0; ci < rig.cams.size(); ci++) {
        std::vector<const Pair*> rc;
        for (const Pair& p : rough) {
            if (p.cam == ci && rc.size() < 6) {
                rc.push_back(&p);
            }
        }
        if (rc.size() < 3) {
            continue;
        }
        const g::Pose body_from_cam = rig.cams[ci].cam_from_body.inverse();
        for (std::size_t a = 0; a < rc.size() && hyps.size() < cfg.max_hyp; a++) {
            for (std::size_t b = a + 1; b < rc.size() && hyps.size() < cfg.max_hyp; b++) {
                for (std::size_t c = b + 1; c < rc.size() && hyps.size() < cfg.max_hyp; c++) {
                    const std::array<g::Vec3, 3> y{*obs[ci].bearing[rc[a]->blob], *obs[ci].bearing[rc[b]->blob],
                                                   *obs[ci].bearing[rc[c]->blob]};
                    const std::array<g::Vec3, 3> x{model.leds[rc[a]->led].p, model.leds[rc[b]->led].p,
                                                   model.leds[rc[c]->led].p};
                    for (const g::Pose& cfm : p3p(y, x)) {
                        if (cfm.t[2] <= 0.0 || g::norm(cfm.t) > 2.0) {
                            continue;
                        }
                        const g::Pose bfm = body_from_cam.compose(cfm);
                        if (g::norm(g::sub(bfm.t, pred_body.t)) > cfg.p3p_max_m ||
                            angle_deg(bfm.r, pred_body.r) > cfg.p3p_max_deg) {
                            continue;
                        }
                        hyps.push_back({bfm, 1});
                        counts.hyp_p3p += 1;
                    }
                }
            }
        }
    }
    // P2P: the predicted rotation, the translation from two rough matches (least squares on the two rays)
    if (blobs_total < 46) {
        for (std::size_t a = 0; a < rough.size() && hyps.size() < cfg.max_hyp; a++) {
            for (std::size_t b = a + 1; b < rough.size() && hyps.size() < cfg.max_hyp; b++) {
                // (I - r r^T)(u_k + Rcb t) = 0, u_k = Rcb R pl + tcb
                double A[6][3], rhs[6];
                for (int q = 0; q < 2; q++) {
                    const Pair& p = q == 0 ? rough[a] : rough[b];
                    const Cam& cam = rig.cams[p.cam];
                    const g::Vec3 r = *obs[p.cam].bearing[p.blob];
                    const g::Vec3 u = g::add(g::mat_vec(cam.cam_from_body.r, g::mat_vec(pred_body.r, model.leds[p.led].p)),
                                             cam.cam_from_body.t);
                    for (int i = 0; i < 3; i++) {
                        for (int j = 0; j < 3; j++) {
                            const double Pij = (i == j ? 1.0 : 0.0) - r[i] * r[j];
                            A[3 * q + i][j] = 0.0;
                            for (int k = 0; k < 3; k++) {
                                A[3 * q + i][j] += Pij * 0.0; // placeholder for clarity
                            }
                        }
                    }
                    // A_rows = (I - r r^T) Rcb ; rhs = -(I - r r^T) u
                    for (int i = 0; i < 3; i++) {
                        double ru = 0.0;
                        for (int k = 0; k < 3; k++) {
                            ru += r[k] * u[k];
                        }
                        rhs[3 * q + i] = -(u[i] - r[i] * ru);
                        for (int j = 0; j < 3; j++) {
                            double s = 0.0;
                            for (int k = 0; k < 3; k++) {
                                const double Pik = (i == k ? 1.0 : 0.0) - r[i] * r[k];
                                s += Pik * cam.cam_from_body.r[k][j];
                            }
                            A[3 * q + i][j] = s;
                        }
                    }
                }
                // normal equations 3x3
                g::Mat3 N{};
                g::Vec3 nb{0.0, 0.0, 0.0};
                for (int i = 0; i < 6; i++) {
                    for (int j = 0; j < 3; j++) {
                        nb[j] += A[i][j] * rhs[i];
                        for (int k = 0; k < 3; k++) {
                            N[j][k] += A[i][j] * A[i][k];
                        }
                    }
                }
                const double det = g::det(N);
                if (std::abs(det) < 1e-9) {
                    continue;
                }
                g::Mat3 inv{};
                inv[0] = g::scale(g::cross(N[1], N[2]), 1.0 / det);
                inv[1] = g::scale(g::cross(N[2], N[0]), 1.0 / det);
                inv[2] = g::scale(g::cross(N[0], N[1]), 1.0 / det);
                const g::Mat3 invT = g::transpose(inv);
                const g::Vec3 t = g::mat_vec(invT, nb);
                if (!std::isfinite(t[0]) || g::norm(g::sub(t, pred_body.t)) > cfg.p2p_max_m) {
                    continue;
                }
                hyps.push_back({g::Pose{pred_body.r, t}, 2});
                counts.hyp_p2p += 1;
            }
        }
    }
    // P1P: the predicted rotation, the translation moving one LED onto its blob's ray (the ray's nearest point)
    for (const Pair& p : rough) {
        if (hyps.size() >= cfg.max_hyp) {
            break;
        }
        const Cam& cam = rig.cams[p.cam];
        const g::Vec3 ray = *obs[p.cam].bearing[p.blob];
        const double s = g::dot(ray, p.pc);
        if (s <= 0.02) {
            continue;
        }
        const g::Vec3 shift_c = g::sub(g::scale(ray, s), p.pc);
        if (g::norm(shift_c) > cfg.p1p_max_m) {
            continue;
        }
        const g::Vec3 shift_b = g::mat_vec(g::transpose(cam.cam_from_body.r), shift_c);
        hyps.push_back({g::Pose{pred_body.r, g::add(pred_body.t, shift_b)}, 3});
        counts.hyp_p1p += 1;
    }
    counts.hyp_total += hyps.size();
    // score every hypothesis: greedy one-to-one within the distance gate, in all cameras
    std::vector<Match> scored;
    scored.reserve(hyps.size());
    for (const Hyp& h : hyps) {
        Match m;
        m.kind = h.kind;
        m.body_pose = h.pose;
        m.per_cam.assign(obs.size(), {});
        m.dt = g::norm(g::sub(h.pose.t, pred_body.t));
        m.dr = rf::to_radians(angle_deg(h.pose.r, pred_body.r));
        struct C3 {
            double d;
            std::size_t cam, led, blob;
        };
        std::vector<C3> cand;
        for (std::size_t ci = 0; ci < rig.cams.size() && ci < obs.size(); ci++) {
            const g::Pose cfm = rig.cams[ci].cam_from_body.compose(h.pose);
            double d_min = 1e9;
            std::vector<std::pair<std::size_t, std::pair<double, double>>> proj;
            for (std::size_t l = 0; l < model.leds.size(); l++) {
                g::Vec3 pc;
                const auto uv = project_visible(rig.cams[ci], cfm, model.leds[l], cos_vis, &pc);
                if (!uv) {
                    continue;
                }
                d_min = std::min(d_min, g::norm(pc));
                proj.emplace_back(l, *uv);
            }
            const double gate = gate_px(d_min) * cfg.gate_scale;
            for (const auto& [l, uv] : proj) {
                for (std::size_t b = 0; b < obs[ci].px.size(); b++) {
                    if (used[ci][b]) {
                        continue;
                    }
                    const double d = std::hypot(uv.first - obs[ci].px[b].first, uv.second - obs[ci].px[b].second);
                    if (d <= gate) {
                        cand.push_back({d, ci, l, b});
                    }
                }
            }
        }
        if (cfg.assign_optimal) {
            // per camera: the assignment with the most pairs and, among those, the least summed distance (Hungarian on
            // the candidate pairs; a missing pair costs far more than any distance). Greedy nearest-first mislabels
            // neighbouring LEDs when the ring is seen edge-on and two blobs sit near one LED.
            for (std::size_t ci = 0; ci < obs.size(); ci++) {
                std::vector<std::size_t> leds, blobs;
                for (const C3& c : cand) {
                    if (c.cam != ci) {
                        continue;
                    }
                    if (std::find(leds.begin(), leds.end(), c.led) == leds.end()) {
                        leds.push_back(c.led);
                    }
                    if (std::find(blobs.begin(), blobs.end(), c.blob) == blobs.end()) {
                        blobs.push_back(c.blob);
                    }
                }
                if (leds.empty()) {
                    continue;
                }
                constexpr double NONE = 1e6;
                std::vector<std::vector<double>> cost(leds.size(), std::vector<double>(blobs.size(), NONE));
                for (const C3& c : cand) {
                    if (c.cam != ci) {
                        continue;
                    }
                    const std::size_t i = std::find(leds.begin(), leds.end(), c.led) - leds.begin();
                    const std::size_t j = std::find(blobs.begin(), blobs.end(), c.blob) - blobs.begin();
                    cost[i][j] = std::min(cost[i][j], c.d);
                }
                const std::vector<int> col = hungarian(cost);
                for (std::size_t i = 0; i < leds.size(); i++) {
                    if (col[i] >= 0 && cost[i][static_cast<std::size_t>(col[i])] < NONE) {
                        m.per_cam[ci].emplace_back(leds[i], blobs[static_cast<std::size_t>(col[i])]);
                        m.count += 1;
                        m.err += cost[i][static_cast<std::size_t>(col[i])];
                    }
                }
            }
        } else {
            std::sort(cand.begin(), cand.end(), [](const C3& a, const C3& b) { return a.d < b.d; });
            std::vector<std::vector<bool>> bused(obs.size());
            for (std::size_t ci = 0; ci < obs.size(); ci++) {
                bused[ci].assign(obs[ci].px.size(), false);
            }
            std::vector<std::vector<bool>> lused(obs.size(), std::vector<bool>(model.leds.size(), false));
            for (const C3& c : cand) {
                if (bused[c.cam][c.blob] || lused[c.cam][c.led]) {
                    continue;
                }
                bused[c.cam][c.blob] = true;
                lused[c.cam][c.led] = true;
                m.per_cam[c.cam].emplace_back(c.led, c.blob);
                m.count += 1;
                m.err += c.d;
            }
        }
        scored.push_back(std::move(m));
    }
    if (scored.empty()) {
        return std::nullopt;
    }
    // the choice: most inliers, then the error, then nearness to the prediction
    std::size_t best = 0;
    for (std::size_t i = 1; i < scored.size(); i++) {
        const Match& a = scored[i];
        const Match& b = scored[best];
        if (a.count > b.count || (a.count == b.count && (a.err < b.err || (a.err == b.err && (a.dt < b.dt || (a.dt == b.dt && a.dr < b.dr)))))) {
            best = i;
        }
    }
    const Match& bm = scored[best];
    if (bm.dt > 0.09 && bm.dr > 0.1) {
        // far from the prediction: a near alternative with nearly as many inliers wins
        const std::size_t need = bm.count >= 10 ? bm.count - 3 : bm.count >= 2 ? bm.count - 2 : 0;
        const double dt_lim = std::clamp(0.5 * bm.dt, 0.015, 0.035);
        const double dr_lim = std::clamp(0.5 * bm.dr, 0.02, 0.05);
        std::optional<std::size_t> alt;
        double alt_score = 1e18;
        for (std::size_t i = 0; i < scored.size(); i++) {
            const Match& a = scored[i];
            if (i == best || a.count < need || a.dt > dt_lim || a.dr > dr_lim) {
                continue;
            }
            const double sc = static_cast<double>(bm.count - a.count) + a.err + 80.0 * a.dt + 20.0 * a.dr;
            if (sc < alt_score) {
                alt_score = sc;
                alt = i;
            }
        }
        if (alt) {
            best = *alt;
            counts.pick_alt += 1;
        }
    }
    Match out = scored[best];
    out.pred_count = scored[0].count;
    out.pred_err = scored[0].err;
    // the blobs the hypothesis should explain: free blobs inside the box of its projected LEDs (15 px margin), per camera
    for (std::size_t ci = 0; ci < rig.cams.size() && ci < obs.size(); ci++) {
        const g::Pose cfm = rig.cams[ci].cam_from_body.compose(out.body_pose);
        double u0 = 1e9, v0 = 1e9, u1 = -1e9, v1 = -1e9;
        std::size_t n = 0;
        for (const Led& led : model.leds) {
            if (const auto uv = project_visible(rig.cams[ci], cfm, led, cos_vis)) {
                u0 = std::min(u0, uv->first);
                v0 = std::min(v0, uv->second);
                u1 = std::max(u1, uv->first);
                v1 = std::max(v1, uv->second);
                n += 1;
            }
        }
        out.expected += n;
        if (n == 0) {
            continue;
        }
        for (std::size_t b = 0; b < obs[ci].px.size(); b++) {
            const auto& [u, v] = obs[ci].px[b];
            if (!used[ci][b] && u >= u0 - 15.0 && u <= u1 + 15.0 && v >= v0 - 15.0 && v <= v1 + 15.0) {
                out.box_blobs += 1;
            }
        }
    }
    if (out.count < cfg.min_leds) {
        counts.miss_one += 1;
        if (wt_debug()) {
            std::fprintf(stderr, "wt %llu slot %zu MISS one (pairs %zu rough %zu hyps %zu best %zu kind %d pred %zu/%.1f)\n",
                         static_cast<unsigned long long>(frame_no_), slot, pairs.size(), rough.size(), hyps.size(),
                         out.count, out.kind, out.pred_count, out.pred_err);
        }
        return std::nullopt;
    }
    switch (out.kind) {
    case 0: counts.pick_pred += 1; break;
    case 1: counts.pick_p3p += 1; break;
    case 2: counts.pick_p2p += 1; break;
    case 4: counts.pick_label += 1; break;
    default: counts.pick_p1p += 1; break;
    }
    return out;
}

// ---------------------------------------------------------------- acquisition hypotheses (imutrack's port)

std::optional<double> WinTracker::twin_cos(std::size_t slot, const Hand& hd, double& motion) const {
    motion = 0.0;
    const auto& d = imu_[slot];
    const auto& o = hd.tw;
    if (o.size() < cfg.twin_frames / 2 || d.empty()) {
        return std::nullopt;
    }
    const g::Vec3 up = hd.up_n >= 20 ? hd.up_w : g::Vec3{0.0, 1.0, 0.0};
    const auto horiz = [&](const g::Vec3& v) { return g::sub(v, g::scale(up, g::dot(v, up))); };
    double dot = 0.0, nv = 0.0, ni = 0.0;
    std::size_t k_n = 0;
    const std::size_t sp = std::max<std::size_t>(1, cfg.twin_span);
    for (std::size_t k = 0; k + 2 * sp < o.size(); k++) {
        const auto& f0 = o[k];
        const auto& f1 = o[k + sp];
        const auto& f2 = o[k + 2 * sp];
        const double dt0 = static_cast<double>(f1.t - f0.t) * 1e-9;
        const double dt1 = static_cast<double>(f2.t - f1.t) * 1e-9;
        if (dt0 <= 1e-3 || dt1 <= 1e-3 || dt0 > 0.1 * static_cast<double>(sp) || dt1 > 0.1 * static_cast<double>(sp)) {
            continue;
        }
        const g::Vec3 dvv = g::sub(g::scale(g::sub(f2.p, f1.p), 1.0 / dt1), g::scale(g::sub(f1.p, f0.p), 1.0 / dt0));
        const std::uint64_t ta = f0.t + (f1.t - f0.t) / 2;
        const std::uint64_t tb = f1.t + (f2.t - f1.t) / 2;
        g::Vec3 dvi{0.0, 0.0, 0.0};
        double covered = 0.0;
        std::uint64_t prev = 0;
        auto it = std::lower_bound(d.begin(), d.end(), ta, [](const ImuIn& e, std::uint64_t x) { return e.t < x; });
        if (it != d.begin()) {
            --it;
        }
        for (; it != d.end(); ++it) {
            const ImuIn& s = *it;
            if (s.t <= ta || prev == 0) {
                prev = s.t;
                continue;
            }
            const std::uint64_t a = std::max(prev, ta);
            const std::uint64_t b = std::min(s.t, tb);
            prev = s.t;
            if (b > a) {
                const double dt = static_cast<double>(b - a) * 1e-9;
                const g::Mat3 D = dfa(slot, &s);
                const g::Mat3 r = g::mat_mul(f1.r, g::mat_mul(g::mat_mul(D, g::mat_mul(g::transpose(f1.qg), s.qg)), g::transpose(D)));
                dvi = g::add(dvi, g::scale(g::mat_vec(r, g::mat_vec(D, s.f_aim)), dt));
                covered += dt;
            }
            if (s.t >= tb) {
                break;
            }
        }
        if (covered < 0.8 * static_cast<double>(tb - ta) * 1e-9) {
            continue;
        }
        const g::Vec3 hv = horiz(dvv), hi = horiz(dvi);
        dot += g::dot(hv, hi);
        nv += g::dot(hv, hv);
        ni += g::dot(hi, hi);
        k_n += 1;
    }
    if (k_n < 6 || nv <= 0.0 || ni <= 0.0) {
        return std::nullopt;
    }
    motion = std::sqrt(ni / static_cast<double>(k_n));
    return dot / std::sqrt(nv * ni);
}

void WinTracker::twin_watch(std::size_t slot, Hand& hd, std::uint64_t frame_ns) {
    const ImuIn* im = imu_at(slot, frame_ns);
    if (cfg.twin_cos == 0.0 || im == nullptr || hd.win.empty()) {
        hd.tw.clear();
        hd.tw_cos.clear();
        return;
    }
    if (!hd.tw.empty() && (frame_ns <= hd.tw.back().t || frame_ns - hd.tw.back().t > 100'000'000ull)) {
        hd.tw.clear();
        hd.tw_cos.clear();
    }
    const WinState& x = hd.win.newest();
    hd.tw.push_back(Hand::TwinObs{frame_ns, x.p, x.r, im->qg});
    while (hd.tw.size() > cfg.twin_frames) {
        hd.tw.pop_front();
    }
    double motion = 0.0;
    const auto c = twin_cos(slot, hd, motion);
    if (wt_debug() && c) {
        std::fprintf(stderr, "wt %llu slot %zu twin cos %.2f motion %.2f\n", static_cast<unsigned long long>(frame_no_),
                     slot, *c, motion);
    }
    if (!c || motion < cfg.twin_motion) {
        return; // too little motion to tell: the run stands
    }
    hd.tw_cos.push_back(*c);
    while (hd.tw_cos.size() > cfg.twin_window) {
        hd.tw_cos.pop_front();
    }
    if (hd.tw_cos.size() < cfg.twin_window) {
        return;
    }
    double neg = 0.0, sum = 0.0;
    for (const double x : hd.tw_cos) {
        neg += x < 0.0 ? 1.0 : 0.0;
        sum += x;
    }
    const double n = static_cast<double>(hd.tw_cos.size());
    if (neg / n < cfg.twin_frac || sum / n > cfg.twin_cos) {
        return;
    }
    // the yaw twin: drop it, and let the next acquisition through only on the other side of the vertical
    const g::Vec3 up = hd.up_n >= 20 ? hd.up_w : g::Vec3{0.0, 1.0, 0.0};
    g::Mat3 flip{};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            flip[i][j] = 2.0 * up[i] * up[j] - (i == j ? 1.0 : 0.0);
        }
    }
    hd.acq_r = g::mat_mul(flip, x.r);
    hd.acq_t = hd.acq_since = frame_ns;
    hd.acq_refused = 0;
    hd.mode = Mode::Initing;
    hd.frames_tracked = 0;
    hd.tw.clear();
    hd.tw_cos.clear();
    counts.twin_drops += 1;
    static const bool twin_log = std::getenv("WT_TWIN_LOG") != nullptr;
    if (wt_debug() || twin_log) {
        std::fprintf(stderr, "wt %llu slot %zu TWIN dropped cos %.2f motion %.2f\n",
                     static_cast<unsigned long long>(frame_no_), slot, *c, motion);
    }
}

bool WinTracker::pimax_test(std::size_t slot, const Hyp& h) const {
    const auto& d = imu_[slot];
    const std::size_t n = h.f.size();
    if (n < 3 || d.empty()) {
        return false;
    }
    const HypFrame& F0 = h.f[n - 3];
    const HypFrame& F1 = h.f[n - 2];
    const HypFrame& F2 = h.f[n - 1];
    const g::Vec3 GV{0.0, G, 0.0};
    const g::Vec3& L = lever_[slot];
    const auto imu_p = [&](const HypFrame& f) { return g::add(f.p, g::mat_vec(f.r, L)); }; // the IMU point
    // preintegration over [ta, tb] in the IMU (device) frame of ta: dp, dv; and the first / last specific force
    struct Pre {
        g::Vec3 dp{0.0, 0.0, 0.0}, dv{0.0, 0.0, 0.0}, first{0.0, 0.0, 0.0}, last{0.0, 0.0, 0.0};
        double covered = 0.0;
        bool any = false;
    };
    const auto pre = [&](const HypFrame& fa, std::uint64_t tb) {
        Pre p;
        std::uint64_t prev = 0;
        auto it = std::lower_bound(d.begin(), d.end(), fa.t, [](const ImuIn& e, std::uint64_t x) { return e.t < x; });
        if (it != d.begin()) {
            --it;
        }
        for (; it != d.end(); ++it) {
            const ImuIn& s = *it;
            if (s.t <= fa.t || prev == 0) {
                prev = s.t;
                continue;
            }
            const std::uint64_t a = std::max(prev, fa.t);
            const std::uint64_t b = std::min(s.t, tb);
            prev = s.t;
            if (b > a) {
                const double dt = static_cast<double>(b - a) * 1e-9;
                const g::Mat3 D = dfa(slot, &s);
                const g::Vec3 f_dev = g::mat_vec(D, s.f_aim);
                const g::Mat3 rr = g::mat_mul(g::mat_mul(D, g::mat_mul(g::transpose(fa.qg), s.qg)), g::transpose(D));
                const g::Vec3 acc = g::mat_vec(rr, f_dev);
                p.dp = g::add(p.dp, g::add(g::scale(p.dv, dt), g::scale(acc, 0.5 * dt * dt)));
                p.dv = g::add(p.dv, g::scale(acc, dt));
                p.covered += dt;
                if (!p.any) {
                    p.first = f_dev;
                }
                p.last = f_dev;
                p.any = true;
            }
            if (s.t >= tb) {
                break;
            }
        }
        return p;
    };
    const Pre P0 = pre(F0, F1.t);
    const Pre P1 = pre(F1, F2.t);
    const double dt0 = static_cast<double>(F1.t - F0.t) * 1e-9;
    const double dt1 = static_cast<double>(F2.t - F1.t) * 1e-9;
    if (!P0.any || !P1.any || dt0 <= 1e-3 || dt1 <= 1e-3 || P0.covered < 0.8 * dt0 || P1.covered < 0.8 * dt1) {
        return false;
    }
    // the hypothesis' orientation is world_from_model; the IMU frame is the device frame (model = device)
    const g::Mat3& R0 = F0.r;
    const g::Mat3& R1 = F1.r;
    const g::Vec3 p0 = imu_p(F0), p1 = imu_p(F1), p2 = imu_p(F2);
    const g::Vec3 v0 = g::scale(g::sub(g::add(g::sub(p1, p0), g::scale(GV, 0.5 * dt0 * dt0)), g::mat_vec(R0, P0.dp)), 1.0 / dt0);
    const g::Vec3 v1 = g::scale(g::sub(g::add(g::sub(p2, p1), g::scale(GV, 0.5 * dt1 * dt1)), g::mat_vec(R1, P1.dp)), 1.0 / dt1);
    const g::Vec3 v1_pred = g::add(g::sub(v0, g::scale(GV, dt0)), g::mat_vec(R0, P0.dv));
    const g::Vec3 vis_v = g::scale(g::sub(p2, p1), 1.0 / dt1);
    const g::Vec3 a_vis = g::scale(g::sub(vis_v, g::scale(g::sub(p1, p0), 1.0 / dt0)), 2.0 / (dt0 + dt1));
    const g::Vec3 acc_1 = g::mat_vec(g::transpose(R1), g::add(a_vis, GV));
    const g::Vec3 acc_m = g::scale(g::add(P0.last, P1.first), 0.5);
    const auto ang = [](const g::Vec3& a, const g::Vec3& b) {
        const double na = g::norm(a), nb = g::norm(b);
        return na < 1e-9 || nb < 1e-9 ? 0.0 : std::acos(std::clamp(g::dot(a, b) / (na * nb), -1.0, 1.0));
    };
    const double am = g::norm(acc_m);
    static const bool pt_debug = std::getenv("WT_PT_DEBUG") != nullptr;
    if (pt_debug) {
        double gmax = 0.0;
        for (const HypFrame* f : {&F0, &F1, &F2}) {
            if (const ImuIn* im = imu_at(slot, f->t)) {
                gmax = std::max(gmax, ang(g::mat_vec(f->r, g::mat_vec(dfa(slot, im), im->f_aim)), GV));
            }
        }
        std::fprintf(stderr, "pt %llu slot %zu |acc_m| %.2f grav_max %.2f |acc1-accm| %.2f | v1 %.2f ang(v1,pred) %.2f rel %.2f ang(acc) %.2f ang(vis,v1) %.2f\n",
                     static_cast<unsigned long long>(frame_no_), slot, am, gmax, g::norm(g::sub(acc_1, acc_m)), g::norm(v1),
                     ang(v1, v1_pred), g::norm(v1) > 1e-6 ? g::norm(g::sub(v1, v1_pred)) / g::norm(v1) : -1.0,
                     ang(acc_1, acc_m), ang(vis_v, v1));
    }
    if (am >= G - 1.0 && am <= G + 1.0) {
        bool ok = g::norm(g::sub(acc_1, acc_m)) < 5.0;
        for (const HypFrame* f : {&F0, &F1, &F2}) {
            const ImuIn* im = imu_at(slot, f->t);
            if (im == nullptr || ang(g::mat_vec(f->r, g::mat_vec(dfa(slot, im), im->f_aim)), GV) > 0.3) {
                ok = false;
            }
        }
        if (ok) {
            return true;
        }
    }
    // PiBridge: in motion too the accelerometer may not point more than 0.6 rad off the hypothesis' up (the hand's own
    // acceleration rarely tilts it further): live 11:36 a right-hand hypothesis 61 deg off passed Pimax's moving test
    // and was shown 40 deg wrong for 20 s (WT_PT_GRAV_RAD, 0 = Pimax's test alone)
    if (cfg.pt_grav_rad > 0.0) {
        for (const HypFrame* f : {&F0, &F1, &F2}) {
            const ImuIn* im = imu_at(slot, f->t);
            if (im == nullptr || ang(g::mat_vec(f->r, g::mat_vec(dfa(slot, im), im->f_aim)), GV) > cfg.pt_grav_rad) {
                return false;
            }
        }
    }
    const double nv1 = g::norm(v1);
    return nv1 > 1e-6 && ang(v1, v1_pred) < 0.1 && g::norm(g::sub(v1, v1_pred)) / nv1 < 0.25 && ang(acc_1, acc_m) < 0.3 &&
           ang(vis_v, v1) < 0.3;
}

double WinTracker::hyp_err(std::size_t slot, const Hyp& h, bool& still) const {
    still = false;
    const auto& d = imu_[slot];
    const std::size_t n = h.f.size();
    if (n < 3 || d.empty()) {
        return -1.0;
    }
    const g::Vec3 up = h_[slot].up_w;
    double sum = 0.0;
    std::size_t k_n = 0;
    double tilt_max = 0.0;
    bool all_up = true;
    const std::size_t from = n > 6 ? n - 6 : 0;
    for (std::size_t k = from; k + 2 < n; k++) {
        const HypFrame& f0 = h.f[k];
        const HypFrame& f1 = h.f[k + 1];
        const HypFrame& f2 = h.f[k + 2];
        const double dt0 = static_cast<double>(f1.t - f0.t) * 1e-9;
        const double dt1 = static_cast<double>(f2.t - f1.t) * 1e-9;
        if (dt0 <= 1e-3 || dt1 <= 1e-3) {
            continue;
        }
        const g::Vec3 va = g::scale(g::sub(f1.p, f0.p), 1.0 / dt0);
        const g::Vec3 vb = g::scale(g::sub(f2.p, f1.p), 1.0 / dt1);
        const std::uint64_t ta = f0.t + (f1.t - f0.t) / 2;
        const std::uint64_t tb = f1.t + (f2.t - f1.t) / 2;
        g::Vec3 dv{0.0, 0.0, 0.0};
        double covered = 0.0;
        std::uint64_t prev = 0;
        // from the last sample at or before ta (the deque is sorted)
        auto it = std::lower_bound(d.begin(), d.end(), ta, [](const ImuIn& e, std::uint64_t x) { return e.t < x; });
        if (it != d.begin()) {
            --it;
        }
        for (; it != d.end(); ++it) {
            const ImuIn& s = *it;
            if (s.t <= ta) {
                prev = s.t;
                continue;
            }
            if (prev == 0) {
                prev = s.t;
                continue;
            }
            const std::uint64_t a = std::max(prev, ta);
            const std::uint64_t b = std::min(s.t, tb);
            prev = s.t;
            if (b > a) {
                const double dt = static_cast<double>(b - a) * 1e-9;
                const g::Mat3 da = g::mat_mul(g::transpose(f1.qg), s.qg);
                const g::Mat3 D = dfa(slot, &s);
                const g::Mat3 r = g::mat_mul(f1.r, g::mat_mul(g::mat_mul(D, da), g::transpose(D)));
                const g::Vec3 fw = g::mat_vec(r, g::mat_vec(D, s.f_aim));
                dv = g::add(dv, g::scale(g::sub(fw, g::scale(up, G)), dt));
                covered += dt;
            }
            if (s.t >= tb) {
                break;
            }
        }
        const double span = static_cast<double>(tb - ta) * 1e-9;
        if (covered < 0.8 * span) {
            continue;
        }
        sum += g::norm(g::sub(g::sub(vb, va), dv));
        k_n += 1;
    }
    for (std::size_t k = from; k < n; k++) {
        const ImuIn* im = imu_at(slot, h.f[k].t);
        if (im == nullptr || !im->up_ok || im->still_s < 0.05) {
            all_up = false;
            continue;
        }
        const g::Vec3 u = g::mat_vec(g::mat_mul(h.f[k].r, dfa(slot, im)), im->up_aim);
        tilt_max = std::max(tilt_max, g::angle_deg(u, up));
    }
    if (k_n == 0) {
        return -1.0;
    }
    double e = sum / static_cast<double>(k_n);
    if (all_up) {
        still = true;
        e = std::max(e, tilt_max / 20.0 * 0.5);
    }
    return e;
}

std::optional<std::pair<WinTracker::HypFrame, g::Vec3>> WinTracker::hyp_step(std::size_t slot, std::uint64_t frame_ns,
                                                                            const std::vector<HypFrame>& cands) {
    constexpr double thr = 0.5;
    constexpr std::uint32_t hyp_miss = 4;
    auto& hs = hyps_[slot];
    std::erase_if(hs, [&](const Hyp& h) { return h.f.empty() || h.f.back().t + 500'000'000ull < frame_ns; });
    const ImuIn* im = imu_at(slot, frame_ns);
    if (im == nullptr) {
        return std::nullopt;
    }
    std::vector<bool> taken(cands.size(), false);
    for (Hyp& h : hs) {
        const HypFrame& l = h.f.back();
        if (l.t >= frame_ns) {
            continue;
        }
        const g::Mat3 da = g::mat_mul(g::transpose(l.qg), im->qg);
        const g::Mat3 D = dfa(slot, im);
        const g::Mat3 rp = g::mat_mul(l.r, g::mat_mul(g::mat_mul(D, da), g::transpose(D)));
        const double dt = static_cast<double>(frame_ns - l.t) * 1e-9;
        std::optional<std::size_t> best;
        double be = 1e9;
        double dbg_e = 1e9, dbg_d = 1e9;
        for (std::size_t k = 0; k < cands.size(); k++) {
            const double e = rf::to_radians(angle_deg(rp, cands[k].r));
            const double dd = g::norm(g::sub(cands[k].p, l.p));
            if (e < dbg_e) {
                dbg_e = e;
                dbg_d = dd;
            }
            const double gyro_rad = cands[k].j.total() >= 8 ? cfg.hyp_gyro_rad : cfg.hyp_gyro_rad_few;
            if (e < gyro_rad && dd < 0.15 + 4.0 * dt && e < be) {
                be = e;
                best = k;
            }
        }
        if (wt_debug() && !cands.empty()) {
            std::fprintf(stderr, "wt %llu slot %zu hypchain len %zu misses %u dt %.2f nearest e %.1f deg d %.3f%s\n",
                         static_cast<unsigned long long>(frame_no_), slot, h.f.size(), h.misses, dt,
                         rf::to_degrees(dbg_e), dbg_d, best ? " EXT" : "");
        }
        if (best) {
            h.f.push_back(cands[*best]);
            if (h.f.size() > 12) {
                h.f.erase(h.f.begin());
            }
            h.misses = 0;
            taken[*best] = true;
        } else if (++h.misses >= hyp_miss) {
            h.f.clear();
            counts.hyp_gyro_drops += 1;
        }
    }
    std::erase_if(hs, [](const Hyp& h) { return h.f.empty(); });
    for (std::size_t k = 0; k < cands.size(); k++) {
        if (!taken[k] && hs.size() < 16) {
            hs.push_back(Hyp{{cands[k]}, 0});
            counts.hyp_started += 1;
        }
    }
    struct Score {
        std::size_t i;
        double e;
        bool still;
    };
    std::vector<Score> sc;
    for (std::size_t i = 0; i < hs.size(); i++) {
        if (hs[i].f.back().t != frame_ns || hs[i].f.size() < 3) {
            continue;
        }
        bool still = false;
        const double e = hyp_err(slot, hs[i], still);
        if (cfg.pimax_test && !pimax_test(slot, hs[i])) {
            continue;
        }
        if (cfg.pimax_test && !cfg.pimax_test_and) {
            // Pimax accepts on the test alone: the score only orders the passing hypotheses
            sc.push_back({i, e >= 0.0 ? std::min(e, 0.49) : 0.0, still});
        } else if (e >= 0.0) {
            sc.push_back({i, e, still});
        }
    }
    std::sort(sc.begin(), sc.end(), [](const Score& a, const Score& b) { return a.e < b.e; });
    if (wt_debug()) {
        std::size_t with3 = 0;
        for (const Hyp& h : hs) {
            with3 += h.f.size() >= 3 && h.f.back().t == frame_ns ? 1 : 0;
        }
        std::fprintf(stderr, "wt %llu slot %zu hyp cands %zu hyps %zu current3 %zu scored %zu best e %.2f%s\n",
                     static_cast<unsigned long long>(frame_no_), slot, cands.size(), hs.size(), with3, sc.size(),
                     sc.empty() ? -1.0 : sc.front().e, sc.empty() ? "" : sc.front().still ? " still" : "");
    }
    if (sc.empty()) {
        return std::nullopt;
    }
    Hand& hd = h_[slot];
    bool carry = cfg.acq_carry_deg > 0.0 && hd.acq_r.has_value();
    // a cold acquisition turned against the gyro-carried orientation of the last update: on win6 the ring's near
    // symmetries (turned 120-145 deg about the world vertical, not the ring's own twin) passed the three-frame test
    const auto is_twin = [&](const g::Mat3& r) { return angle_deg(r, *hd.acq_r) > cfg.acq_carry_deg; };
    std::size_t bi = 0;
    if (carry) {
        while (bi < sc.size() && sc[bi].e <= thr && is_twin(hs[sc[bi].i].f.back().r)) {
            bi += 1;
        }
        if (bi > 0 && (bi == sc.size() || sc[bi].e > thr)) {
            counts.hyp_carry_refused += 1;
            if (wt_debug()) {
                std::fprintf(stderr, "wt %llu slot %zu hyp CARRY refused e %.2f turned %.1f deg (%u)\n",
                             static_cast<unsigned long long>(frame_no_), slot, sc.front().e,
                             angle_deg(hs[sc.front().i].f.back().r, *hd.acq_r), hd.acq_refused + 1);
            }
            if (hd.acq_refused++ == 0) {
                hd.acq_refused_t = frame_ns;
            }
            if (static_cast<double>(frame_ns - hd.acq_refused_t) * 1e-9 < cfg.acq_carry_patience_s) {
                return std::nullopt;
            }
            // refused for longer than the true pose took to show on win6 (0.6-0.8 s): the carry is the wrong one (a
            // fit of the other controller refused on win5 left both hands without a fix for minutes) -- drop it
            hd.acq_r.reset();
            counts.acq_carry_dropped += 1;
            carry = false;
            bi = 0;
        }
    }
    if (bi >= sc.size()) {
        bi = 0;
    }
    const Score& b = sc[bi];
    if (b.e > thr) {
        counts.hyp_motion_fail += 1;
        return std::nullopt;
    }
    const HypFrame& bf = hs[b.i].f.back();
    for (std::size_t k = 0; k < sc.size(); k++) {
        if (k == bi || (carry && is_twin(hs[sc[k].i].f.back().r))) {
            continue; // the carry already tells the twin apart
        }
        const HypFrame& of = hs[sc[k].i].f.back();
        if (g::norm(g::sub(of.p, bf.p)) < 0.08 && sc[k].e < 1.6 * b.e + 0.05 && hs[b.i].f.size() < 12) {
            if (wt_debug()) {
                std::fprintf(stderr, "wt %llu slot %zu hyp WAIT twin e %.2f vs %.2f frames %zu\n",
                             static_cast<unsigned long long>(frame_no_), slot, sc[k].e, b.e, hs[b.i].f.size());
            }
            return std::nullopt; // the twin explains the IMU as well: wait for more motion
        }
    }
    const Hyp& h = hs[b.i];
    if (imu_live(1 - slot, frame_ns)) {
        double own = 0.0, oth = 0.0;
        std::size_t n = 0;
        for (std::size_t k = 0; k + 1 < h.f.size(); k++) {
            const ImuIn* a = imu_at(1 - slot, h.f[k].t);
            const ImuIn* b2 = imu_at(1 - slot, h.f[k + 1].t);
            if (a == nullptr || b2 == nullptr) {
                continue;
            }
            const double opt = g::norm(rotvec(g::mat_mul(g::transpose(h.f[k].r), h.f[k + 1].r)));
            const double go = g::norm(rotvec(g::mat_mul(g::transpose(h.f[k].qg), h.f[k + 1].qg)));
            const double gt = g::norm(rotvec(g::mat_mul(g::transpose(a->qg), b2->qg)));
            own += std::abs(opt - go);
            oth += std::abs(opt - gt);
            n += 1;
        }
        if (n > 0 && own / static_cast<double>(n) > 0.03 && oth < 0.6 * own) {
            counts.hyp_other_hand += 1;
            if (wt_debug()) {
                std::fprintf(stderr, "wt %llu slot %zu hyp OTHER HAND own %.3f oth %.3f\n",
                             static_cast<unsigned long long>(frame_no_), slot, own / n, oth / n);
            }
            return std::nullopt;
        }
    }
    const HypFrame& f1 = h.f[h.f.size() - 2];
    const double dt = static_cast<double>(bf.t - f1.t) * 1e-9;
    const g::Vec3 v = dt > 1e-3 ? g::scale(g::sub(bf.p, f1.p), 1.0 / dt) : g::Vec3{0.0, 0.0, 0.0};
    std::pair<HypFrame, g::Vec3> out{bf, v};
    counts.hyp_accepted += 1;
    hs.clear();
    return out;
}

// ---------------------------------------------------------------- tentative relocks

namespace {
template <class PerCam>
std::size_t cams_seen(const PerCam& per_cam) {
    std::size_t n = 0;
    for (const auto& m : per_cam) {
        n += m.empty() ? 0 : 1;
    }
    return n;
}
} // namespace

void WinTracker::tent_save(Hand& hd, const Window& win_before) {
    hd.tentative = true;
    hd.tent_win = win_before;
    hd.tent_mode = hd.mode;
    hd.tent_lost_t = hd.lost_t;
    hd.tent_lost_count = hd.lost_count;
    hd.tent_lost_threshold = hd.lost_threshold;
    hd.tent_last_update = hd.last_update;
    hd.tent_good_p = hd.good_p;
    hd.tent_last_valid = hd.last_valid;
    hd.tent_frames_tracked = hd.frames_tracked;
    counts.relocks_tentative += 1;
}

void WinTracker::tent_revert(Hand& hd) {
    hd.win = *hd.tent_win;
    hd.mode = hd.tent_mode;
    hd.lost_t = hd.tent_lost_t;
    hd.lost_count = hd.tent_lost_count + 1; // the relock frame counts as lost
    hd.lost_threshold = hd.tent_lost_threshold;
    hd.last_update = hd.tent_last_update;
    hd.good_p = hd.tent_good_p;
    hd.last_valid = hd.tent_last_valid;
    hd.frames_tracked = hd.tent_frames_tracked;
    hd.tentative = false;
    hd.tent_win.reset();
    counts.relocks_reverted += 1;
}

// ---------------------------------------------------------------- the frame

std::vector<Fix> WinTracker::step(const Rig& rig_in, const LedFrame& lf, std::uint64_t frame_ns) {
    const auto t_step = std::chrono::steady_clock::now();
    const Rig& rig = imu_rig(rig_in); // the LED models at the IMU point (cfg.lever_arm); fixes go out via to_device
    struct StepTimer {
        Counts& c;
        std::chrono::steady_clock::time_point t0;
        ~StepTimer() {
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            c.step_ms += ms;
            c.step_max_ms = std::max(c.step_max_ms, ms);
        }
    } step_timer{counts, t_step};
    frame_no_ += 1;
    if (!twin_found_) {
        twin_found_ = true;
        for (std::size_t m = 0; m < 2 && m < rig.models.size(); m++) {
            twin_[m] = model_twin(rig.models[m]);
        }
    }
    fallback_.device_from_aim = device_from_aim;
    if ((!imu_live(0, frame_ns) && !imu_live(1, frame_ns)) || sat_sub(frame_ns, head_seen_) > 1'000'000'000) {
        counts.fallback_frames += 1;
        fallback_.wanted = wanted;
        return fallback_.step(rig_in, lf, frame_ns);
    }
    Stats& st = fallback_.stats;
    st.led_frames += 1;
    static const bool dbg = std::getenv("WT_DEBUG") != nullptr;

    std::vector<CamObs> obs;
    for (std::size_t ci = 0; ci < rig.cams.size(); ci++) { // one per rig camera (empty when the frame has fewer)
        obs.push_back(CamObs::make(rig.cams[ci], ci < lf.px.size() ? lf.px[ci] : std::vector<std::pair<double, double>>{}));
    }
    std::vector<std::vector<bool>> used;
    for (const CamObs& o : obs) {
        used.emplace_back(o.px.size(), false);
    }
    track_labels(obs);
    std::vector<Fix> out;
    std::vector<Found> pre;
    const auto head_at = [&](std::size_t s) {
        const ImuIn* im = imu_at(s, frame_ns);
        return im != nullptr ? im->world_from_head : g::Pose{};
    };

    // 1. the controllers with a window: Pimax's matcher from the IMU prediction, both before either claims blobs
    struct Pending {
        std::size_t s;
        WinState pred;
        g::Pose bfw;
        std::vector<ImuStep> steps;
        bool gap;
        std::optional<Match> m;
    };
    std::vector<Pending> pend;
    for (std::size_t s = 0; s < 2; s++) {
        Hand& hd = h_[s];
        if (!wanted[s] || hd.win.empty() || (hd.mode != Mode::Tracking && hd.mode != Mode::Lost) ||
            !imu_live(s, frame_ns)) {
            continue;
        }
        st.tries += 1;
        Pending p;
        p.s = s;
        p.bfw = head_at(s).inverse();
        p.steps = steps(s, hd.win.newest().t, frame_ns, &p.gap);
        p.pred = lost_pred(s, hd, p.steps, frame_ns);
        const auto t0 = std::chrono::steady_clock::now();
        p.m = match(rig, s, p.pred, p.bfw, obs, used);
        counts.match_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (p.gap) {
            counts.imu_gaps += 1;
        }
        pend.push_back(std::move(p));
    }
    // contested blobs: to the controller whose LED lands nearer (Pimax: the nearer controller)
    if (pend.size() == 2 && pend[0].m && pend[1].m) {
        for (std::size_t ci = 0; ci < obs.size(); ci++) {
            auto& ma = pend[0].m->per_cam[ci];
            auto& mb = pend[1].m->per_cam[ci];
            for (auto ia = ma.begin(); ia != ma.end();) {
                auto ib = std::find_if(mb.begin(), mb.end(), [&](const auto& q) { return q.second == ia->second; });
                if (ib == mb.end()) {
                    ++ia;
                    continue;
                }
                counts.contested += 1;
                // distances of the blob to each controller's projected LED
                const auto dist = [&](const Pending& p, std::size_t led) {
                    const g::Pose cfm = rig.cams[ci].cam_from_body.compose(p.m->body_pose);
                    const auto uv = rig.cams[ci].intr.project(cfm.apply(rig.models[p.s].leds[led].p));
                    return uv ? std::hypot(uv->first - obs[ci].px[ia->second].first, uv->second - obs[ci].px[ia->second].second) : 1e9;
                };
                if (dist(pend[0], ia->first) <= dist(pend[1], ib->first)) {
                    mb.erase(ib);
                    pend[1].m->count -= 1;
                    ++ia;
                } else {
                    ia = ma.erase(ia);
                    pend[0].m->count -= 1;
                }
            }
        }
        for (Pending& p : pend) {
            if (p.m && p.m->count < cfg.min_leds) {
                p.m.reset();
            }
        }
    }
    for (Pending& p : pend) {
        Hand& hd = h_[p.s];
        const std::size_t s = p.s;
        const LedModel& model = rig.models[s];
        if (p.m && hd.mode == Mode::Lost) {
            // a relock needs min_leds_relock inliers; beyond relock_frames also the box rule: the match leaves at most
            // relock_box_frac of the free blobs where the controller would be unexplained
            const bool late = hd.lost_count >= cfg.relock_frames;
            const bool box_ok = cfg.relock_box_frac > 0.0 && p.m->box_blobs > 0 &&
                                static_cast<double>(p.m->box_blobs - std::min(p.m->box_blobs, p.m->count)) <=
                                    cfg.relock_box_frac * static_cast<double>(p.m->box_blobs);
            if (p.m->count < cfg.min_leds_relock || (late && !box_ok)) {
                counts.relock_short += 1;
                if (dbg) {
                    std::fprintf(stderr, "wt %llu slot %zu MISS relock short (n %zu lost %u box %zu expected %zu)\n",
                                 static_cast<unsigned long long>(frame_no_), s, p.m->count, hd.lost_count, p.m->box_blobs,
                                 p.m->expected);
                }
                p.m.reset();
            } else if (late) {
                counts.relock_late += 1;
            }
        }
        if (hd.tentative && p.m && p.m->count < cfg.tentative_min_leds) {
            p.m.reset(); // a weaker update does not confirm a tentative relock
        }
        if (!p.m && hd.tentative) {
            // the tentative relock did not hold: back to the lost state it came from, the search goes on
            if (dbg) {
                std::fprintf(stderr, "wt %llu slot %zu TENTATIVE reverted t %llu (lost %u before the relock)\n",
                             static_cast<unsigned long long>(frame_no_), s, static_cast<unsigned long long>(frame_ns),
                             hd.tent_lost_count);
            }
            tent_revert(hd);
            counts.misses += 1;
            continue;
        }
        const bool was_lost = hd.mode == Mode::Lost;
        if (!p.m) {
            counts.misses += 1;
            if (dbg) {
                std::fprintf(stderr, "wt %llu slot %zu miss t %llu mode %d lost %u pred (%.3f %.3f %.3f) |v| %.2f steps %zu%s\n",
                             static_cast<unsigned long long>(frame_no_), s, static_cast<unsigned long long>(frame_ns),
                             static_cast<int>(hd.mode), hd.lost_count, p.pred.p[0], p.pred.p[1], p.pred.p[2],
                             g::norm(p.pred.v), p.steps.size(), p.gap ? " GAP" : "");
            }
            if (hd.mode == Mode::Tracking) {
                hd.mode = Mode::Lost;
                hd.lost_t = frame_ns;
                hd.lost_count = 0;
            }
            continue;
        }
        // IMU stats, fast-stop (Pimax)
        const WinState& nw = hd.win.newest();
        const ImuStats is = imu_stats(s, frame_ns, nw.bg, nw.ba);
        bool strict = false, loose = false;
        if (is.ok) {
            const bool motion = is.mean_g > 1.0 || is.max_g > 1.5 || is.std_g > 0.35 || std::abs(is.mean_a - G) > 1.5 ||
                                is.std_a > 0.9 || is.max_dev > 3.0;
            loose = is.mean_g < 0.5 && is.std_g < 0.25 && std::abs(is.mean_a - G) < 0.8 && is.std_a < 0.65 &&
                    is.max_g < 1.0 && is.max_dev < 2.5;
            strict = is.mean_g < 0.15 && is.std_g < 0.08 && std::abs(is.mean_a - G) < 0.35 && is.std_a < 0.3 &&
                     is.max_g < 0.35 && is.max_dev < 1.0;
            const double speed = g::norm(p.pred.v);
            double rate = 0.0;
            if (hd.win.frames() >= 2) {
                const auto& fr = hd.win.frames_debug();
                const auto& a = fr[fr.size() - 2].x;
                const auto& b = fr[fr.size() - 1].x;
                const double dt = static_cast<double>(b.t - a.t) * 1e-9;
                rate = dt > 1e-3 ? g::norm(rotvec(g::mat_mul(g::transpose(a.r), b.r))) / dt : 0.0;
            }
            if (motion) {
                hd.fast_stop = false;
                hd.motion_cooldown = 12;
                hd.quiet_frames = 0;
                hd.slow_frames = 0;
            } else {
                hd.quiet_frames += loose ? 1 : 0;
                hd.slow_frames = speed < 0.12 && rate < 0.5 ? hd.slow_frames + 1 : 0;
                if (!hd.fast_stop && hd.motion_cooldown >= 1 && hd.quiet_frames >= 2 && hd.slow_frames >= 3) {
                    hd.fast_stop = true;
                }
                if (hd.fast_stop && (speed > 0.18 || rate > 0.8 || !loose)) {
                    hd.fast_stop = false;
                }
            }
            hd.motion_cooldown = std::max(0, hd.motion_cooldown - 1);
            if (is.mean_a > cfg.fast_a) {
                hd.fast = true;
                hd.slow_a_frames = 0;
            } else if (++hd.slow_a_frames > 10) {
                hd.fast = false;
            }
        }
        const bool still_strict = hd.fast_stop && strict;
        const bool still_loose = hd.fast_stop && loose;
        counts.still_strict += still_strict ? 1 : 0;
        counts.still_loose += still_loose ? 1 : 0;
        counts.fast_stop_frames += hd.fast_stop ? 1 : 0;
        // the window update
        std::vector<VisObs> vo;
        for (std::size_t ci = 0; ci < p.m->per_cam.size(); ci++) {
            for (const auto& [l, b] : p.m->per_cam[ci]) {
                vo.push_back(VisObs{&rig.cams[ci], model.leds[l].p, obs[ci].px[b].first, obs[ci].px[b].second});
            }
        }
        const auto t1 = std::chrono::steady_clock::now();
        const Window backup = hd.win;
        hd.win.push(frame_ns, p.bfw, std::move(vo), p.steps, still_strict, still_loose, hd.fast);
        counts.push_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
        if (cfg.revert_rms_px > 0.0 && p.m->count >= 4 && hd.win.last_vis_rms_px > cfg.revert_rms_px) {
            if (dbg) {
                const WinState& nx = hd.win.newest();
                std::fprintf(stderr, "wt %llu slot %zu REVERTED t %llu n %zu (pred %zu err %.1f) kind %d dt %.3f dr %.1f rms %.2f cost %.1f v (%.2f %.2f %.2f) ba (%.2f %.2f %.2f) steps %zu%s\n",
                             static_cast<unsigned long long>(frame_no_), s, static_cast<unsigned long long>(frame_ns), p.m->count,
                             p.m->pred_count, p.m->pred_err, p.m->kind, p.m->dt, rf::to_degrees(p.m->dr), hd.win.last_vis_rms_px,
                             hd.win.last_cost, nx.v[0], nx.v[1], nx.v[2], nx.ba[0], nx.ba[1], nx.ba[2], p.steps.size(),
                             p.gap ? " GAP" : "");
            }
            hd.win = backup;
            counts.reverted += 1;
            counts.misses += 1;
            if (hd.mode == Mode::Tracking) {
                hd.mode = Mode::Lost;
                hd.lost_t = frame_ns;
                hd.lost_count = 0;
            }
            continue;
        }
        counts.updates += 1;
        counts.iter_sum += static_cast<double>(hd.win.last_iterations);
        counts.vis_rms_sum += hd.win.last_vis_rms_px;
        counts.vis_rms_n += 1;
        counts.inliers_sum += p.m->count;
        bool hold_fix = false;
        if (hd.tentative && hd.win.last_vis_rms_px > cfg.tentative_rms_px) {
            // the update holds the relock only loosely: back to the lost state
            if (dbg) {
                std::fprintf(stderr, "wt %llu slot %zu TENTATIVE reverted t %llu (rms %.2f with n %zu)\n",
                             static_cast<unsigned long long>(frame_no_), s, static_cast<unsigned long long>(frame_ns),
                             hd.win.last_vis_rms_px, p.m->count);
            }
            tent_revert(hd);
            counts.misses += 1;
            continue;
        }
        if (hd.tentative) {
            // held by this update: the relock stands
            hd.tentative = false;
            hd.tent_win.reset();
            counts.relocks_confirmed += 1;
            if (dbg) {
                std::fprintf(stderr, "wt %llu slot %zu TENTATIVE confirmed n %zu\n", static_cast<unsigned long long>(frame_no_), s, p.m->count);
            }
        } else if (was_lost && cfg.tentative_below > 0 &&
                   (p.m->count < cfg.tentative_below || (cfg.tentative_one_cam && cams_seen(p.m->per_cam) < 2))) {
            // the matcher's relock from few LEDs: held back until the next frame holds it
            tent_save(hd, backup);
            hold_fix = true;
            if (dbg) {
                std::fprintf(stderr, "wt %llu slot %zu TENTATIVE relock (matcher) n %zu lost %u\n",
                             static_cast<unsigned long long>(frame_no_), s, p.m->count, hd.lost_count);
            }
        }
        hd.last_update = frame_ns;
        hd.frames_tracked += 1;
        hd.turned_strong = 0;
        hd.search_empty = 0;
        hd.last_valid = p.m->count;
        hd.mode = Mode::Tracking;
        if (p.m->count >= 5) {
            hd.good_p = hd.win.newest().p;
            if (!hold_fix && hd.frames_tracked >= cfg.acq_carry_min_frames) {
                hd.acq_r = hd.win.newest().r;
                hd.acq_t = hd.acq_since = frame_ns;
                hd.acq_refused = 0;
            }
        }
        twin_watch(s, hd, frame_ns);
        // the lost threshold for the next loss
        hd.lost_threshold = cfg.lost_default;
        if (p.m->count < 4) {
            hd.lost_threshold = cfg.lost_weak;
        }
        if (hd.frames_tracked <= cfg.first_frames) {
            hd.lost_threshold = std::min(hd.lost_threshold, cfg.lost_acquired);
        }
        // the state in the body frame: the fix
        const WinState& x = hd.win.newest();
        const g::Pose body{g::mat_mul(p.bfw.r, x.r), p.bfw.apply(x.p)};
        {
            // an LED within 5 cm of camera 0 or 1: Pimax's threshold 0; the controllers close in an image: 15
            for (std::size_t ci = 0; ci < 2 && ci < rig.cams.size(); ci++) {
                const g::Pose cfm = rig.cams[ci].cam_from_body.compose(body);
                for (const Led& led : model.leds) {
                    if (g::norm(cfm.apply(led.p)) < 0.05) {
                        hd.lost_threshold = 0;
                    }
                }
            }
        }
        // the learnt up for the acquisition tilt test (the controller's accelerometer in the world)
        if (const ImuIn* im = imu_at(s, frame_ns); im != nullptr && im->up_ok && p.m->count >= 8) {
            const g::Vec3 u = g::mat_vec(g::mat_mul(x.r, dfa(s, im)), im->up_aim);
            const double k = std::max(0.02, 1.0 / static_cast<double>(hd.up_n + 1));
            hd.up_w = g::normalize(g::add(g::scale(hd.up_w, 1.0 - k), g::scale(u, k)));
            hd.up_n += 1;
        }
        JointSolve j{body, p.m->per_cam, hd.win.last_vis_rms_px};
        {
            // WT_RESID_DEBUG=lo-hi: the fit's residual per matched LED on frames lo..hi (close-hands analysis)
            static const char* rd = std::getenv("WT_RESID_DEBUG");
            static unsigned long long rlo = 0, rhi = 0;
            static bool rparsed = false;
            if (rd != nullptr && !rparsed) {
                std::sscanf(rd, "%llu-%llu", &rlo, &rhi);
                rparsed = true;
            }
            if (rd != nullptr && frame_no_ >= rlo && frame_no_ <= rhi) {
                std::fprintf(stderr, "wt %llu slot %zu resid n %zu rms %.2f:", static_cast<unsigned long long>(frame_no_), s,
                             p.m->count, hd.win.last_vis_rms_px);
                for (std::size_t ci = 0; ci < obs.size() && ci < rig.cams.size(); ci++) {
                    const g::Pose cfm = rig.cams[ci].cam_from_body.compose(body);
                    for (const auto& [l, b] : p.m->per_cam[ci]) {
                        const auto uv = rig.cams[ci].intr.project(cfm.apply(model.leds[l].p));
                        const double d = uv ? std::hypot(uv->first - obs[ci].px[b].first, uv->second - obs[ci].px[b].second) : -1.0;
                        std::fprintf(stderr, " c%zu l%zu b%zu(%.0f,%.0f) %.1f", ci, l, b, obs[ci].px[b].first, obs[ci].px[b].second, d);
                    }
                }
                std::fprintf(stderr, "\n");
            }
        }
        claim(used, j);
        Found f{s, j, std::nullopt, 0.0, 0};
        pre.push_back(f);
        if (!hold_fix) {
            Fix fx{s, f, p.m->count < 5, body, g::mat_vec(p.bfw.r, x.v)};
            to_device(s, fx, frame_ns);
            st.hand[s] += 1;
            if (fx.few) {
                st.few[s] += 1;
            }
            last_fix_ns_ = frame_ns;
            out.push_back(std::move(fx));
        }
        if (dbg) {
            std::fprintf(stderr, "wt %llu slot %zu upd t %llu n %zu (pred %zu err %.1f) kind %d dt %.3f dr %.1f rms %.2f cost %.1f v (%.2f %.2f %.2f) ba (%.2f %.2f %.2f) bg (%.3f %.3f %.3f) steps %zu%s\n",
                         static_cast<unsigned long long>(frame_no_), s, static_cast<unsigned long long>(frame_ns), p.m->count, p.m->pred_count, p.m->pred_err, p.m->kind,
                         p.m->dt, rf::to_degrees(p.m->dr), hd.win.last_vis_rms_px, hd.win.last_cost, x.v[0], x.v[1], x.v[2],
                         x.ba[0], x.ba[1], x.ba[2], x.bg[0], x.bg[1], x.bg[2], p.steps.size(), hd.fast_stop ? " still" : "");
        }
    }
    // the two controllers close in an image: the weak threshold for both
    if (pend.size() == 2 && pend[0].m && pend[1].m) {
        for (std::size_t ci = 0; ci < rig.cams.size(); ci++) {
            const auto ca = rig.cams[ci].intr.project(rig.cams[ci].cam_from_body.apply(pend[0].m->body_pose.t));
            const auto cb = rig.cams[ci].intr.project(rig.cams[ci].cam_from_body.apply(pend[1].m->body_pose.t));
            if (ca && cb && std::hypot(ca->first - cb->first, ca->second - cb->second) < cfg.close_px) {
                h_[0].lost_threshold = std::min(h_[0].lost_threshold, cfg.lost_weak);
                h_[1].lost_threshold = std::min(h_[1].lost_threshold, cfg.lost_weak);
            }
        }
    }

    // 2. lost and initing controllers
    std::array<bool, 2> need{false, false};
    std::array<bool, 2> cold{false, false};
    bool hyps_any = false;
    for (std::size_t s = 0; s < 2; s++) {
        Hand& hd = h_[s];
        if (hd.acq_r && hd.acq_t < frame_ns) {
            // carry the last update's orientation on by the gyro (cfg.acq_carry_deg)
            bool gap = !imu_live(s, frame_ns);
            const std::vector<ImuStep> st = gap ? std::vector<ImuStep>{} : steps(s, hd.acq_t, frame_ns, &gap);
            if (gap || static_cast<double>(frame_ns - hd.acq_since) * 1e-9 > cfg.acq_carry_max_s) {
                hd.acq_r.reset();
            } else {
                const g::Vec3 bg = hd.win.empty() ? g::Vec3{0.0, 0.0, 0.0} : hd.win.newest().bg;
                for (const ImuStep& k : st) {
                    hd.acq_r = g::mat_mul(*hd.acq_r, g::rodrigues(g::sub(k.dtheta, g::scale(bg, k.dt))));
                }
                hd.acq_t = frame_ns;
            }
        }
        if (!wanted[s] || !imu_live(s, frame_ns) || hd.last_update == frame_ns) {
            continue;
        }
        if (hd.mode == Mode::None) {
            hd.mode = Mode::Initing;
        }
        if (hd.mode == Mode::Lost) {
            counts.lost_frames += 1;
            const WinState pr = cfg.far_from_last ? hd.win.newest()
                                                  : hd.win.predict(steps(s, hd.win.newest().t, frame_ns, nullptr), frame_ns);
            const g::Vec3 head_p = head_at(s).t;
            const double budget_s = std::min(cfg.lost_max_s, hd.lost_threshold * 0.0333);
            const double since = static_cast<double>(sat_sub(frame_ns, hd.lost_t)) * 1e-9;
            if (g::norm(g::sub(pr.p, head_p)) > cfg.far_m) {
                hd.mode = Mode::Initing;
                counts.far_resets += 1;
                if (dbg) {
                    std::fprintf(stderr, "wt %llu slot %zu FAR reset t %llu dist %.2f |v| %.2f lost %u since %.2f\n",
                                 static_cast<unsigned long long>(frame_no_), s, static_cast<unsigned long long>(frame_ns),
                                 g::norm(g::sub(pr.p, head_p)), g::norm(pr.v), hd.lost_count, since);
                }
            } else if (since > budget_s || hd.lost_count >= hd.lost_threshold) {
                hd.mode = Mode::Initing;
                counts.budget_resets += 1;
                if (dbg) {
                    std::fprintf(stderr, "wt %llu slot %zu BUDGET reset t %llu lost %u thr %u since %.2f\n",
                                 static_cast<unsigned long long>(frame_no_), s, static_cast<unsigned long long>(frame_ns),
                                 hd.lost_count, hd.lost_threshold, since);
                }
            } else {
                hd.lost_count += 1;
                if (cfg.publish_lost) {
                    const WinState x = cfg.far_from_last
                                           ? hd.win.predict(steps(s, hd.win.newest().t, frame_ns, nullptr), frame_ns)
                                           : pr;
                    const g::Pose bfw = head_at(s).inverse();
                    const g::Pose body{g::mat_mul(bfw.r, x.r), bfw.apply(x.p)};
                    Found f{s, JointSolve{body, {}, 0.0}, std::nullopt, 0.0, 0};
                    Fix fx{s, f, false, body, g::mat_vec(bfw.r, x.v)};
                    fx.predicted = true;
                    to_device(s, fx, frame_ns);
                    out.push_back(std::move(fx));
                }
            }
        }
        if (hd.mode == Mode::Initing) {
            counts.initing_frames += 1;
        }
        const ImuIn* im = imu_at(s, frame_ns);
        // a hand with acquisition hypotheses is searched on every frame: they live 0.5 s and need three frames, so
        // the idle cadence (every 3rd x every 5th frame = 0.6 s) never let one complete -- a still controller with
        // nothing else tracked was never acquired (win5 after a perturbation: both hands without a fix for 13 min)
        const bool hyps_live = !hyps_[s].empty();
        need[s] = im != nullptr && (hd.mode == Mode::Lost || hd.mode == Mode::Initing) &&
                  (cfg.search_every || im->still_s < 5.0 || frame_no_ % 5 == 0 || hyps_live);
        hyps_any = hyps_any || (need[s] && hyps_live);
        cold[s] = hd.mode == Mode::Initing;
    }
    const bool idle = out.empty() && sat_sub(frame_ns, last_fix_ns_) > 2'000'000'000;
    if ((need[0] || need[1]) && (cfg.search_every || !idle || frame_no_ % 3 == 0 || hyps_any)) {
        std::array<std::optional<OrientPrior>, 2> orient{};
        std::array<std::optional<WinState>, 2> pred{};
        for (std::size_t s = 0; s < 2; s++) {
            Hand& hd = h_[s];
            const ImuIn* im = imu_at(s, frame_ns);
            if (!need[s] || im == nullptr) {
                continue;
            }
            const g::Mat3 hw_r = g::transpose(im->world_from_head.r);
            OrientPrior op;
            op.tilt_deg = 20.0;
            op.rot_deg = 30.0;
            if (im->up_ok) {
                const bool learnt = hd.up_n >= 20;
                op.up = std::pair{g::mat_vec(dfa(s, im), im->up_aim),
                                  g::mat_vec(hw_r, learnt ? hd.up_w : g::Vec3{0.0, 1.0, 0.0})};
                op.tilt_deg = learnt ? cfg.acq_tilt_deg : 75.0;
            }
            // warm: the gyro-carried orientation is known (imutrack's known()): updated within warm_s, and the last
            // update's place within the far rule of the head (the IMU-only prediction may have run off since; a
            // controller updated far away is searched for from scratch). Lost or Initing alike.
            const bool warm = !hd.win.empty() && hd.last_update != 0 &&
                              static_cast<double>(sat_sub(frame_ns, hd.last_update)) * 1e-9 < cfg.warm_s &&
                              g::norm(g::sub(hd.good_p.value_or(hd.win.newest().p), im->world_from_head.t)) <= cfg.far_m;
            if (warm) {
                // the gyro-carried orientation (good for seconds) and the predicted position constrain the search
                const std::vector<ImuStep> ist = steps(s, hd.win.newest().t, frame_ns, nullptr);
                pred[s] = lost_pred(s, hd, ist, frame_ns);
                op.r = g::mat_mul(hw_r, pred[s]->r);
                if (twin_[s]) {
                    op.r_twin = g::mat_mul(hw_r, g::mat_mul(pred[s]->r, g::transpose(twin_[s]->first.r)));
                }
                if (cfg.prior_override_frames > 0 && hd.search_empty >= cfg.prior_override_after) {
                    // a second of warm searches found nothing: let turned fits through, the warm branch counts them
                    op.r.reset();
                    op.r_twin.reset();
                }
                cold[s] = false;
            } else {
                cold[s] = true; // lost too long ago for the gyro to vouch: a cold acquisition
            }
            if (op.up || op.r) {
                orient[s] = op;
            }
        }
        const auto t2 = std::chrono::steady_clock::now();
        Params sprm = rig.prm;
        if (cfg.warm_min_leds < 5 && ((need[0] && !cold[0]) || (need[1] && !cold[1]))) {
            // a warm hand may relock from 4 LEDs (cfg.warm_min_leds): the solver returns such fits; the cold hand's
            // are refused below as before
            sprm.min_total = cfg.warm_min_leds;
            sprm.min_inliers = std::min(sprm.min_inliers, cfg.warm_min_leds);
        }
        acq_truth_frame(frame_ns); // the offline truth check of the search (CT_QUAD_TRUTH)
        const std::vector<Found> got =
            solve_frame(lf, rig.cams, rig.models, rig.triples, sprm, nullptr, pre, true, &orient, &need);
        counts.search_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t2).count();
        st.searches += 1;
        std::array<std::vector<HypFrame>, 2> cold_c;
        for (std::size_t s = 0; s < 2; s++) {
            if (!need[s]) {
                continue;
            }
            Hand& hd = h_[s];
            const ImuIn* im = imu_at(s, frame_ns);
            const g::Pose wh = im->world_from_head;
            const g::Pose bfw = wh.inverse();
            std::optional<JointSolve> best;
            double best_d = 1e9;
            bool best_strong = false;
            for (const Found& gf : got) {
                const std::optional<JointSolve> j = gf.model == s ? std::optional<JointSolve>(gf.joint) : gf.alt;
                const std::size_t need_leds = cold[s] ? 5 : std::min<std::size_t>(5, cfg.warm_min_leds);
                if (!j || j->total() < need_leds || j->rms_px > rig.prm.tol_px) {
                    continue;
                }
                // not on the other controller
                bool overlap = false;
                for (const Found& p : pre) {
                    overlap = overlap || (p.model != s && g::norm(g::sub(p.joint.body_from_model.t, j->body_from_model.t)) < 0.08);
                }
                if (overlap) {
                    continue;
                }
                if (cold[s]) {
                    const auto add = [&](const JointSolve& js) {
                        const g::Mat3 r = g::mat_mul(wh.r, js.body_from_model.r);
                        const g::Vec3 p = wh.apply(js.body_from_model.t);
                        for (const HypFrame& o : cold_c[s]) {
                            if (g::norm(g::sub(o.p, p)) < 0.03 && angle_deg(o.r, r) < 10.0) {
                                return;
                            }
                        }
                        cold_c[s].push_back(HypFrame{frame_ns, r, p, im->qg, js});
                    };
                    add(*j);
                    // the twin, refit
                    if (twin_[s]) {
                        const LedModel& model = rig.models[s];
                        const g::Mat3 rti = g::transpose(twin_[s]->first.r);
                        g::Pose p{g::mat_mul(j->body_from_model.r, rti),
                                  g::sub(j->body_from_model.t, g::mat_vec(g::mat_mul(j->body_from_model.r, rti), twin_[s]->first.t))};
                        const double cos_face = std::cos(rf::to_radians(rig.prm.facing_deg));
                        std::vector<Matches> m = match_all(p, rig, model, obs, used, cos_face, rig.prm.tol_px * 4.0);
                        if (count(m) >= 5) {
                            p = refine(p, obs_list(rig, model, obs, m), true, 20).first;
                            std::vector<Matches> m2 = match_all(p, rig, model, obs, used, cos_face, rig.prm.tol_px * 2.0);
                            const auto [p3, rms3] = refine(p, obs_list(rig, model, obs, m2), true, 20);
                            if (count(m2) >= 5 && rms3 <= rig.prm.tol_px) {
                                add(JointSolve{p3, std::move(m2), rms3});
                            }
                        }
                    }
                    continue;
                }
                // warm: the fit must agree with the gyro-carried orientation, and lie near the prediction unless it
                // is strong (relock_strong LEDs) and clear of the other controller
                std::optional<JointSolve> jj = j;
                const g::Mat3 rw = g::mat_mul(wh.r, j->body_from_model.r);
                double e = angle_deg(rw, pred[s]->r);
                const double age = static_cast<double>(sat_sub(frame_ns, hd.last_update)) * 1e-9;
                const char* why = nullptr;
                if (e > 30.0 && cfg.refit_turned) {
                    // the fit's orientation disagrees with the gyro's: the LED assignment turned half a turn onto the
                    // ring's twin, or a few-LED fit of a far controller (they scatter 20-40 deg on the live dumps).
                    // Refit from the gyro's orientation at the fit's place (12 / 5 / 2.5 px windows, as the tracker's
                    // prior path); the LEDs decide whether that holds, and the result must agree with the gyro.
                    const bool twin = twin_[s] && angle_deg(rw, g::mat_mul(pred[s]->r, g::transpose(twin_[s]->first.r))) < e;
                    g::Pose start{g::mat_mul(g::transpose(wh.r), pred[s]->r), j->body_from_model.t};
                    std::optional<JointSolve> r;
                    for (const double tol : {rig.prm.prior_tol_px, rig.prm.tol_px * 2.0, rig.prm.tol_px}) {
                        r = joint_from_prior(start, rig.models[s], rig.cams, obs, used, tol, rig.prm.facing_deg);
                        if (!r) {
                            break;
                        }
                        start = r->body_from_model;
                    }
                    if (r && r->total() >= 5 && r->rms_px <= rig.prm.tol_px &&
                        angle_deg(g::mat_mul(wh.r, r->body_from_model.r), pred[s]->r) <= 30.0) {
                        jj = *r;
                        e = angle_deg(g::mat_mul(wh.r, jj->body_from_model.r), pred[s]->r);
                        counts.relocks_twin += twin ? 1 : 0;
                        counts.relocks_refit += 1;
                    } else {
                        why = twin ? "twin refit" : "turned";
                    }
                } else if (e > 30.0) {
                    why = "turned";
                }
                if (why != nullptr && cfg.prior_override_frames > 0 && gf.model == s && j->total() >= cfg.prior_override_leds &&
                    j->cams() >= 2 && j->rms_px <= cfg.prior_override_rms_px) {
                    // a strong fit the prior refuses: count the consecutive search frames such fits agree with each
                    // other; enough of them and the prior, not the fit, is the wrong one
                    const bool follows = hd.turned_strong > 0 && frame_no_ - hd.turned_frame <= 2 && angle_deg(rw, hd.turned_r) < 10.0;
                    hd.turned_strong = follows ? hd.turned_strong + 1 : 1;
                    hd.turned_frame = frame_no_;
                    hd.turned_r = rw;
                    if (hd.turned_strong >= cfg.prior_override_frames) {
                        if (dbg) {
                            std::fprintf(stderr, "wt %llu slot %zu PRIOR OVERRIDE n %zu rms %.2f e %.1f deg after %u frames\n",
                                         static_cast<unsigned long long>(frame_no_), s, j->total(), j->rms_px, e, hd.turned_strong);
                        }
                        jj = j;
                        e = 0.0;
                        why = nullptr;
                        hd.turned_strong = 0;
                        counts.prior_overrides += 1;
                    }
                }
                const g::Vec3 pw = why == nullptr ? wh.apply(jj->body_from_model.t) : g::Vec3{0.0, 0.0, 0.0};
                const double d = why == nullptr ? g::norm(g::sub(pw, pred[s]->p)) : 0.0;
                if (why == nullptr && im->up_ok && hd.up_n >= 20) {
                    const g::Vec3 u = g::mat_vec(g::mat_mul(g::mat_mul(wh.r, jj->body_from_model.r), dfa(s, im)), im->up_aim);
                    if (g::angle_deg(u, hd.up_w) > 20.0) {
                        why = "tilt";
                    }
                }
                // the other controller: its predicted place (tracked or lost, updated within 0.5 s)
                double d_other = 1e9;
                if (const Hand& oh = h_[1 - s];
                    why == nullptr && !oh.win.empty() && (oh.mode == Mode::Tracking || oh.mode == Mode::Lost) &&
                    sat_sub(frame_ns, oh.last_update) < 500'000'000ull) {
                    const WinState op = oh.win.predict(steps(1 - s, oh.win.newest().t, frame_ns, nullptr), frame_ns);
                    d_other = g::norm(g::sub(pw, op.p));
                    if (d_other < 0.08) {
                        why = "on the other controller";
                    }
                }
                // the position gate holds while the prediction is credible: fresh, and not run off past the far rule
                // (on the live dumps the IMU-only prediction stood 5-80 m away after 1-5 s: the window's accelerometer
                // bias of several m/s^2 integrated). A strong fit, or any fit of this hand's own model while the
                // prediction is not credible, passes on the orientation and the other-controller clearance alone.
                // (Letting any own-model fit through while the prediction is not credible was tried on win2: 5-LED
                // fits 0.8-1.1 m above the head were accepted, hand 1 lost 32 -> 43 s and 6 more >15 cm episodes.)
                const bool strong = why == nullptr && gf.model == s && d_other > 0.15 && jj->total() >= cfg.relock_strong;
                if (why == nullptr && jj->cams() < 2 &&
                    e > std::min(30.0, cfg.warm_rot_deg + cfg.warm_rot_deg_per_s * age)) {
                    why = "turned for the age (one camera)"; // the gyro carries the orientation to degrees per second
                }
                // a long loss (cfg.warm_pos_free_s): the position prediction is metres off, the head's reach stands in
                const bool pos_free = cfg.warm_pos_free_s > 0.0 && age > cfg.warm_pos_free_s && gf.model == s &&
                                      jj->total() >= 5 && g::norm(g::sub(pw, wh.t)) <= cfg.far_m && pw[1] - wh.t[1] < 0.5;
                if (why == nullptr && d > 0.15 + 1.0 * age && !strong && !pos_free) {
                    why = "far from the prediction";
                }
                if (why == nullptr && jj->total() < 5) {
                    // a 4-LED fit must explain the blobs where it puts the controller (Constellation's 25 % rule)
                    const double unexplained = box_unexplained(rig, rig.models[s], jj->body_from_model, obs, used, jj->total(),
                                                               std::cos(rf::to_radians(cfg.visible_deg)));
                    if (unexplained > cfg.warm_box_frac) {
                        why = "4 LEDs with blobs unexplained";
                        counts.relock_four_refused += 1;
                    }
                }
                if (dbg) {
                    std::fprintf(stderr, "wt %llu slot %zu warmfit n %zu rms %.2f e %.1f deg d %.3f age %.2f other %.2f%s%s\n",
                                 static_cast<unsigned long long>(frame_no_), s, jj ? jj->total() : j->total(),
                                 jj ? jj->rms_px : j->rms_px, e, d, age, d_other, why != nullptr ? " REFUSED " : "",
                                 why != nullptr ? why : "");
                }
                if (why != nullptr) {
                    counts.relock_refused += 1;
                    continue;
                }
                // the best: the most LEDs, then the nearest to the prediction
                if (!best || jj->total() > best->total() || (jj->total() == best->total() && d < best_d)) {
                    best_d = d;
                    best = *jj;
                    best_strong = strong && d > 0.15 + 1.0 * age;
                }
            }
            if (dbg) {
                std::fprintf(stderr, "wt %llu slot %zu search t %llu %s found %zu cands %zu best %s hyps %zu\n",
                             static_cast<unsigned long long>(frame_no_), s, static_cast<unsigned long long>(frame_ns),
                             cold[s] ? "cold" : "warm", got.size(), cold_c[s].size(), best ? "yes" : "no", hyps_[s].size());
            }
            if (!cold[s]) {
                hd.search_empty = best ? 0 : hd.search_empty + 1;
            }
            std::optional<WinState> start;
            std::optional<JointSolve> start_j;
            if (cold[s]) {
                const auto t3 = std::chrono::steady_clock::now();
                const auto acc = hyp_step(s, frame_ns, cold_c[s]);
                counts.hyp_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t3).count();
                if (acc) {
                    WinState x;
                    x.t = frame_ns;
                    x.r = acc->first.r;
                    x.p = acc->first.p;
                    x.v = acc->second;
                    if (!hd.win.empty()) {
                        x.bg = hd.win.newest().bg;
                        x.ba = hd.win.newest().ba;
                        if (const double nb = g::norm(x.ba); nb > 1.0) {
                            x.ba = g::scale(x.ba, 1.0 / nb); // within what a bias can be (see the relock below)
                        }
                    }
                    start = x;
                    start_j = acc->first.j;
                    counts.acquisitions += 1;
                    if (hd.up_n < 20 && im->up_ok) {
                        hd.up_w = g::normalize(g::mat_vec(g::mat_mul(x.r, dfa(s, im)), im->up_aim));
                    }
                }
            } else if (best) {
                WinState x;
                x.t = frame_ns;
                x.r = g::mat_mul(wh.r, best->body_from_model.r);
                x.p = wh.apply(best->body_from_model.t);
                // the prediction's velocity only while fresh and plausible: after 2-3 LED updates the window's
                // velocity ran to 5-40 m/s on the live dumps, and carried into the restart it threw the prediction
                // past the far rule within a frame (relock, far reset, relock, ...). The first frame's velocity prior
                // (init_v) lets the window find the true one from the next fits.
                const double age = static_cast<double>(sat_sub(frame_ns, hd.last_update)) * 1e-9;
                x.v = age <= 0.2 && g::norm(pred[s]->v) < 6.0 ? pred[s]->v : g::Vec3{0.0, 0.0, 0.0};
                x.bg = hd.win.newest().bg;
                // the accelerometer bias within what a bias can be (the window's ran to 8-9 m/s^2 in fast motion)
                x.ba = hd.win.newest().ba;
                if (const double nb = g::norm(x.ba); nb > 1.0) {
                    x.ba = g::scale(x.ba, 1.0 / nb);
                }
                start = x;
                start_j = *best;
                counts.relocks += 1;
                counts.relocks_four += best->total() < 5 ? 1 : 0;
                counts.relocks_initing += hd.mode == Mode::Initing ? 1 : 0;
                counts.relocks_strong += best_strong ? 1 : 0;
            }
            if (start) {
                // a warm relock from few LEDs is tentative: the next frame's matcher update must hold it
                const bool tentative = !cold[s] && cfg.tentative_below > 0 &&
                                       (start_j->total() < cfg.tentative_below ||
                                        (cfg.tentative_one_cam && start_j->cams() < 2));
                if (tentative) {
                    tent_save(hd, hd.win);
                }
                hd.win.reset(*start, cold[s] ? 1.0 : cfg.relock_init_scale);
                hd.mode = Mode::Tracking;
                hd.last_update = frame_ns;
                hd.good_p = start->p;
                hd.frames_tracked = 0;
                hd.last_valid = start_j->total();
                hd.lost_threshold = cfg.lost_acquired;
                hd.fast_stop = false;
                claim(used, *start_j);
                Found f{s, *start_j, std::nullopt, 0.0, 0};
                pre.push_back(f);
                if (!tentative) {
                    Fix fx{s, f, false, start_j->body_from_model, g::mat_vec(bfw.r, start->v)};
                    to_device(s, fx, frame_ns);
                    st.hand[s] += 1;
                    last_fix_ns_ = frame_ns;
                    out.push_back(std::move(fx));
                }
                if (dbg) {
                    std::fprintf(stderr, "wt %llu slot %zu %s leds %zu at (%.3f %.3f %.3f)%s\n",
                                 static_cast<unsigned long long>(frame_no_), s, cold[s] ? "ACQUIRED" : "relocked",
                                 start_j->total(), start->p[0], start->p[1], start->p[2], tentative ? " TENTATIVE" : "");
                }
            }
        }
    }
    relabel(obs, pre);
    return out;
}

void WinTracker::track_labels(const std::vector<CamObs>& obs) {
    cur_labels_.assign(obs.size(), {});
    for (std::size_t ci = 0; ci < obs.size(); ci++) {
        cur_labels_[ci].assign(obs[ci].px.size(), std::nullopt);
    }
    if (!cfg.labels) {
        labels_.clear();
        return;
    }
    if (labels_.size() != obs.size()) {
        labels_.assign(obs.size(), {});
    }
    for (std::size_t ci = 0; ci < obs.size(); ci++) {
        auto& L = labels_[ci];
        struct C {
            double d;
            std::size_t li, b;
        };
        std::vector<C> cand;
        for (std::size_t li = 0; li < L.size(); li++) {
            const double pu = L[li].u + L[li].du, pv = L[li].v + L[li].dv;
            for (std::size_t b = 0; b < obs[ci].px.size(); b++) {
                const double d = std::hypot(pu - obs[ci].px[b].first, pv - obs[ci].px[b].second);
                if (d <= cfg.label_gate_px) {
                    cand.push_back({d, li, b});
                }
            }
        }
        std::sort(cand.begin(), cand.end(), [](const C& a, const C& b) { return a.d < b.d; });
        std::vector<bool> taken(obs[ci].px.size(), false), ltaken(L.size(), false);
        std::vector<BlobLabel> kept;
        for (const C& c : cand) {
            if (taken[c.b] || ltaken[c.li]) {
                continue;
            }
            taken[c.b] = true;
            ltaken[c.li] = true;
            BlobLabel n = L[c.li];
            const auto& [u, v] = obs[ci].px[c.b];
            n.du = u - n.u;
            n.dv = v - n.v;
            n.u = u;
            n.v = v;
            n.age += 1;
            if (n.age <= cfg.label_max_age) {
                cur_labels_[ci][c.b] = std::pair{n.slot, n.led};
                kept.push_back(n);
                counts.label_tracks += 1;
            }
        }
        L = std::move(kept);
    }
}

void WinTracker::relabel(const std::vector<CamObs>& obs, const std::vector<Found>& pre) {
    if (!cfg.labels) {
        return;
    }
    if (labels_.size() != obs.size()) {
        labels_.assign(obs.size(), {});
    }
    for (const Found& f : pre) {
        const std::size_t s = f.model;
        for (std::size_t ci = 0; ci < f.joint.matches.size() && ci < obs.size(); ci++) {
            auto& L = labels_[ci];
            std::vector<BlobLabel> prev;
            for (const BlobLabel& l : L) {
                if (l.slot == s) {
                    prev.push_back(l);
                }
            }
            std::erase_if(L, [&](const BlobLabel& l) { return l.slot == s; });
            for (const auto& [led, b] : f.joint.matches[ci]) {
                if (b >= obs[ci].px.size()) {
                    continue;
                }
                const auto& [u, v] = obs[ci].px[b];
                BlobLabel n{s, led, u, v, 0.0, 0.0, 0};
                for (const BlobLabel& p : prev) {
                    if (p.led == led) {
                        n.du = u - p.u;
                        n.dv = v - p.v;
                    }
                }
                // the blob is this hand's now, whatever it was labelled before
                std::erase_if(L, [&](const BlobLabel& l) { return std::abs(l.u - u) < 0.5 && std::abs(l.v - v) < 0.5; });
                L.push_back(n);
            }
        }
    }
}

std::string WinTracker::describe_slots() const {
    std::string o;
    static const char* names[] = {"none", "initing", "tracking", "lost"};
    for (std::size_t s = 0; s < 2; s++) {
        const Hand& h = h_[s];
        o += std::format("{}{} {} frames {} window {} thr {}{}", s == 0 ? "" : "; ", s == 0 ? "left" : "right",
                         names[static_cast<int>(h.mode)], h.frames_tracked, h.win.frames(), h.lost_threshold,
                         h.fast_stop ? " still" : "");
    }
    return o;
}

} // namespace pibridge::ctrl::track
