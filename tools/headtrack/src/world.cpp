// SPDX-License-Identifier: MIT
#include "world.h"

#include <filesystem>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <algorithm>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace pibridge::headtrack {

namespace slam = cam::slam;
namespace geom = cam::geom;

namespace {

constexpr std::uint32_t MAGIC = 0x434E4150u;
constexpr std::size_t SLOTS = 128, HDR = 16, SLOT = 40, SIZE = HDR + SLOTS * SLOT;
constexpr double SLEW_M_S = 0.05, SLEW_DEG_S = 2.0;

// The anchor files of the backend pibridge-headtrack tracks for (libpibridge-anchor backend.h: PIBRIDGE_BACKEND, set by
// the app's session; "steamvr" unless it says "monado"): <runtime>/pibridge/<backend>/<leaf>, the explicit
// PIMAX_ANCHOR_* file first. pibridge-roommap and pibridge-roomsetup read the same backend's files (--backend).
std::string path_of(const char* env, const char* leaf) {
    if (const char* e = std::getenv(env); e != nullptr && *e != '\0') {
        return e;
    }
    const char* d = std::getenv("XDG_RUNTIME_DIR");
    const char* b = std::getenv("PIBRIDGE_BACKEND");
    const std::string backend = b != nullptr && std::string_view(b) == "monado" ? "monado" : "steamvr";
    const std::string dir = std::string(d != nullptr && *d != '\0' ? d : "/tmp") + "/pibridge/" + backend;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    return dir + "/" + leaf;
}

bool pid_alive(std::uint32_t pid) {
    return pid != 0 && pid <= static_cast<std::uint32_t>(INT32_MAX) &&
           (::kill(static_cast<pid_t>(pid), 0) == 0 || errno == EPERM);
}

std::int64_t monotonic_ns() {
    timespec ts{};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return std::int64_t{ts.tv_sec} * 1'000'000'000 + ts.tv_nsec;
}

/// Another live process keeping the ring at `path` fresh (newest sample at most 10 s old), else 0.
std::uint32_t live_owner(const std::string& path) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return 0;
    }
    std::uint8_t buf[SIZE];
    const ssize_t n = ::pread(fd, buf, sizeof buf, 0);
    ::close(fd);
    if (n != static_cast<ssize_t>(sizeof buf)) {
        return 0;
    }
    std::uint32_t hdr[4];
    std::memcpy(hdr, buf, sizeof hdr);
    if (hdr[0] != MAGIC || hdr[1] != 1 || hdr[3] == static_cast<std::uint32_t>(::getpid()) || !pid_alive(hdr[3])) {
        return 0;
    }
    std::uint64_t newest = 0;
    for (std::size_t i = 0; i < SLOTS; i++) {
        std::uint64_t ts;
        std::memcpy(&ts, buf + HDR + i * SLOT, 8);
        newest = std::max(newest, ts);
    }
    return newest == 0 || monotonic_ns() - static_cast<std::int64_t>(newest) > 10'000'000'000 ? 0 : hdr[3];
}

double quat_angle(const Quat& a, const Quat& b) {
    const double d = std::fabs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
    return 2.0 * std::acos(std::min(d, 1.0));
}

Quat slerp(const Quat& a, Quat b, double t) {
    double d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if (d < 0) {
        d = -d;
        for (double& c : b) {
            c = -c;
        }
    }
    if (d > 0.9995) {
        return slam::qnorm({a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]),
                            a[3] + t * (b[3] - a[3])});
    }
    const double th = std::acos(d), s = std::sin(th);
    const double wa = std::sin((1 - t) * th) / s, wb = std::sin(t * th) / s;
    return slam::qnorm({wa * a[0] + wb * b[0], wa * a[1] + wb * b[1], wa * a[2] + wb * b[2], wa * a[3] + wb * b[3]});
}

} // namespace

RigidPose compose(const RigidPose& a, const RigidPose& b) {
    return {geom::add(slam::qrot(a.q, b.p), a.p), slam::qnorm(slam::qmul(a.q, b.q))};
}

double yaw_of(const Quat& q) {
    const Vec3 fwd = slam::qrot(q, Vec3{0, 0, -1});
    return std::atan2(-fwd[0], -fwd[2]);
}

namespace {
double wrap_rad(double a) {
    while (a > M_PI) {
        a -= 2 * M_PI;
    }
    while (a < -M_PI) {
        a += 2 * M_PI;
    }
    return a;
}
} // namespace

std::pair<double, double> drift_step(RigidPose& applied, const RigidPose& target, const RigidPose& raw,
                                     const HeadMotion& m, double dt, const DriftLaw& law) {
    // docs/research/head-yaw-correction.md D. Nothing while the output layer holds the head still or frozen: the
    // gyro hold (ddf42c9) and this never act together, and a scene that moves under a static head is seen.
    if (m.still || dt <= 0.0) {
        return {0.0, 0.0};
    }
    double dyaw_deg = 0.0, dpos_m = 0.0;
    // yaw about the head: the remaining yaw error, a step of gain x the head's own yaw rate (a rotation gain of
    // 1 +- 0.05, four times inside the 20 % detection threshold of Steinicke et al. 2010), capped, only while the
    // head turns faster than yaw_min_dps and the error is beyond the relocaliser's own noise (yaw_dead_deg)
    const double e = wrap_rad(yaw_of(target.q) - yaw_of(applied.q));
    if (std::fabs(e) > law.yaw_dead_deg * M_PI / 180.0 && m.yaw_dps >= law.yaw_min_dps) {
        const double rate = std::min(law.yaw_gain * m.yaw_dps, law.yaw_cap_dps) * M_PI / 180.0;
        const double d = std::copysign(std::min(std::fabs(e), rate * dt), e);
        // turn the offset about the head's current world position h: applied.q <- yaw(d) * applied.q and
        // applied.p <- h - R(applied.q) raw.p, so compose(applied, raw).p stays h. (The old glide turned about
        // the world origin: 3 cm of head motion per degree at 1.8 m.)
        const Vec3 h = compose(applied, raw).p;
        const Quat dq{0, std::sin(d / 2), 0, std::cos(d / 2)};
        applied.q = slam::qnorm(slam::qmul(dq, applied.q));
        applied.p = geom::sub(h, slam::qrot(applied.q, raw.p));
        dyaw_deg = d * 180.0 / M_PI;
    }
    // horizontal translation: the head's position error under the target against the applied offset, a step of
    // gain x the head's own speed (translation gain 1 +- 0.10, inside the 14 % threshold), capped, only while the
    // head moves faster than pos_min_m_s and the error is beyond pos_dead_m
    const Vec3 ht = compose(target, raw).p, ha = compose(applied, raw).p;
    const double ex = ht[0] - ha[0], ez = ht[2] - ha[2];
    const double err = std::hypot(ex, ez);
    if (err > law.pos_dead_m && m.speed >= law.pos_min_m_s) {
        const double step = std::min(err, std::min(law.pos_gain * m.speed, law.pos_cap_m_s) * dt);
        applied.p[0] += ex / err * step;
        applied.p[2] += ez / err * step;
        dpos_m = step;
    }
    return {dyaw_deg, dpos_m};
}

World::World() : ring_path_(path_of("PIMAX_ANCHOR_HEAD_FILE", "anchor.head")),
                 offset_path_(path_of("PIMAX_ANCHOR_FILE", "anchor.offset")) {
    // When the floor is carried by the anchor (apply_vertical_), hold it: placed at once, NO glide (step() snaps y),
    // changed only when a new offset is written (setup / the long-press recenter), never chased live so crouching
    // cannot move it. Default OFF: today the chaperone's universe carries the floor (its standing translation y), so
    // applying it here too would double it (the old "2 m above the floor" bug). Moving the floor onto this held anchor
    // needs the chaperone written floor-neutral in the same change -- see the plan. PIMAX_ANCHOR_VERTICAL=1 to try it.
    // The Monado backend (PIBRIDGE_BACKEND=monado, since 2026-12-05): no chaperone, so the anchor carries the floor: a
    // room offset's vertical is applied (small: Monado's STAGE already lies the eye height below the start head, the
    // pose-shm builder's PIBRIDGE_LOCAL_ABOVE_STAGE_M; the room map corrects the rest).
    const char* bk = std::getenv("PIBRIDGE_BACKEND");
    apply_vertical_ = bk != nullptr && std::string_view(bk) == "monado";
    if (const char* e = std::getenv("PIMAX_ANCHOR_VERTICAL"); e != nullptr && (e[0] == '1' || e[0] == '0')) {
        apply_vertical_ = e[0] == '1';
    }
    // How high this tracker's origin (the start head) lies above Monado's STAGE floor (the pose-shm builder's
    // PIBRIDGE_LOCAL_ABOVE_STAGE_M): written next to the ring for pibridge-roommap (floor.cpp origin_height), which
    // cannot rely on /proc/<pid>/environ (unreadable for a process with capabilities).
    if (const char* las = std::getenv("PIBRIDGE_LOCAL_ABOVE_STAGE_M"); las != nullptr && *las != '\0') {
        const std::string p = path_of("PIBRIDGE_ORIGIN_HEIGHT_FILE", "origin-height");
        const std::string tmp = p + "." + std::to_string(::getpid()) + ".tmp";
        if (FILE* f = std::fopen(tmp.c_str(), "w"); f != nullptr) {
            std::fprintf(f, "%s\n", las);
            std::fclose(f);
            if (::rename(tmp.c_str(), p.c_str()) != 0) {
                ::unlink(tmp.c_str());
            }
        }
    }
    if (live_owner(ring_path_) != 0) {
        return; // another live tracker owns the room anchor: its ring and offset stay (room anchor off here)
    }
    ::unlink(offset_path_.c_str()); // the tracker world is new: an old offset would be wrong
    create_ring();
}

World::~World() {
    if (ring_ != nullptr) {
        ::munmap(ring_, SIZE);
    }
}

void World::create_ring() {
    const std::string tmp = ring_path_ + "." + std::to_string(::getpid()) + ".tmp";
    const int fd = ::open(tmp.c_str(), O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    if (fd < 0 || ::ftruncate(fd, SIZE) != 0) {
        if (fd >= 0) {
            ::close(fd);
            ::unlink(tmp.c_str());
        }
        return;
    }
    struct stat st{};
    void* p = ::fstat(fd, &st) == 0 ? ::mmap(nullptr, SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0) : MAP_FAILED;
    ::close(fd);
    if (p == MAP_FAILED) {
        ::unlink(tmp.c_str());
        return;
    }
    const std::uint32_t hdr[4] = {MAGIC, 1, 0, static_cast<std::uint32_t>(::getpid())};
    std::memcpy(p, hdr, sizeof hdr);
    if (::rename(tmp.c_str(), ring_path_.c_str()) != 0) {
        ::munmap(p, SIZE);
        ::unlink(tmp.c_str());
        return;
    }
    if (ring_ != nullptr) {
        ::munmap(ring_, SIZE);
    }
    ring_ = static_cast<std::uint8_t*>(p);
    ring_dev_ = st.st_dev;
    ring_ino_ = st.st_ino;
    next_ = 0;
    last_ring_ns_ = 0;
}

void World::keep_ring(std::int64_t now_ns) {
    // once a second: the path is still our ring; take it back when it was replaced or removed and nobody keeps it
    if (now_ns - last_ring_check_ns_ < 1'000'000'000) {
        return;
    }
    last_ring_check_ns_ = now_ns;
    struct stat st{};
    if (::stat(ring_path_.c_str(), &st) == 0 && st.st_dev == ring_dev_ && st.st_ino == ring_ino_) {
        return;
    }
    if (live_owner(ring_path_) == 0) {
        create_ring();
    }
}

void World::record(std::int64_t ts_ns, const RigidPose& raw, bool position_valid) {
    const std::int64_t d = ts_ns - last_ring_ns_;
    if (ring_ == nullptr || ts_ns <= 0 || (d < 3'000'000 && d > -3'000'000)) {
        return;
    }
    last_ring_ns_ = ts_ns;
    std::uint8_t* slot = ring_ + HDR + static_cast<std::size_t>(next_++ % SLOTS) * SLOT;
    auto* seq = reinterpret_cast<std::atomic<std::uint32_t>*>(ring_ + 8);
    const std::uint32_t q0 = seq->load(std::memory_order_relaxed);
    seq->store(q0 + 1, std::memory_order_release);
    const auto ts = static_cast<std::uint64_t>(ts_ns);
    const float f[7] = {static_cast<float>(raw.p[0]), static_cast<float>(raw.p[1]), static_cast<float>(raw.p[2]),
                        static_cast<float>(raw.q[0]), static_cast<float>(raw.q[1]), static_cast<float>(raw.q[2]),
                        static_cast<float>(raw.q[3])};
    const std::uint32_t flags = position_valid ? 1u : 0u;
    std::memcpy(slot, &ts, 8);
    std::memcpy(slot + 8, f, 28);
    std::memcpy(slot + 36, &flags, 4);
    seq->store(q0 + 2, std::memory_order_release);
}

void World::refresh_offset(std::int64_t now_ns) {
    if (now_ns - last_check_ns_ < 250'000'000) {
        return;
    }
    last_check_ns_ = now_ns;
    auto cleared = [this] {
        const bool had = have_offset_;
        have_offset_ = false;
        have_applied_ = false;
        if (placed_) {
            // cleared (Room page): the raw tracker world now; a later offset glides from there
            applied_ = RigidPose{};
            have_applied_ = true;
        }
        if (had) {
            say("floor/anchor: offset cleared -> raw tracker world (no vertical/yaw shift)");
        }
    };
    struct stat st{};
    if (::stat(offset_path_.c_str(), &st) != 0) {
        mtime_s_ = 0;
        cleared();
        return;
    }
    if (have_offset_ && st.st_mtim.tv_sec == mtime_s_ && st.st_mtim.tv_nsec == mtime_ns_) {
        return;
    }
    mtime_s_ = st.st_mtim.tv_sec;
    mtime_ns_ = st.st_mtim.tv_nsec;
    std::ifstream f(offset_path_);
    std::string l1, l2, l3, l4;
    unsigned pid = 0;
    double v[7];
    const bool ok = std::getline(f, l1) && l1.rfind("pimax-anchor-offset 1", 0) == 0 && std::getline(f, l2) &&
                    std::sscanf(l2.c_str(), "pid %u", &pid) == 1 && std::getline(f, l3) &&
                    std::sscanf(l3.c_str(), "pose %lf %lf %lf %lf %lf %lf %lf", &v[0], &v[1], &v[2], &v[3], &v[4],
                                &v[5], &v[6]) == 7;
    if (!ok || pid != static_cast<unsigned>(::getpid())) {
        cleared();
        return;
    }
    offset_ = RigidPose{{v[0], v[1], v[2]}, slam::qnorm({v[3], v[4], v[5], v[6]})};
    drift_ = std::getline(f, l4) && l4.rfind("drift 1", 0) == 0;
    std::string l5;
    snap_ = drift_ && std::getline(f, l5) && l5.rfind("snap 1", 0) == 0;
    if (drift_) {
        drift_yaw_deg_ = 0.0; // the counters of the correction being applied start over (the totals stay)
        drift_m_ = 0.0;
    }
    if (!apply_vertical_ && !drift_) {
        offset_.p[1] = 0.0; // the chaperone carries the floor: a room offset's vertical is not ours
    }
    have_offset_ = true;
    if (!drift_) {
        generation_++; // a new room (recognised, set up): replaces the recenter; a drift correction does not
    }
    if (log_ && drift_) {
        const double e = have_applied_ ? wrap_rad(yaw_of(offset_.q) - yaw_of(applied_.q)) * 180.0 / M_PI : 0.0;
        const Vec3 dp = have_applied_ ? geom::sub(offset_.p, applied_.p) : offset_.p;
        char b[260];
        std::snprintf(b, sizeof b,
                      "floor/anchor: drift correction from the room map: p(%.3f %.3f %.3f) m, yaw %.2f deg; from the "
                      "applied offset %+.2f deg, (%+.3f %+.3f %+.3f) m%s",
                      offset_.p[0], offset_.p[1], offset_.p[2], yaw_of(offset_.q) * 180.0 / M_PI, e, dp[0], dp[1], dp[2],
                      snap_ ? " (snap: glides in at once)" : " (applied while the head moves)");
        say(b);
    } else if (log_) {
        const Vec3 fwd = slam::qrot(offset_.q, Vec3{0, 0, -1});
        const double yaw = std::atan2(-fwd[0], -fwd[2]) * 180.0 / M_PI;
        char b[260];
        std::snprintf(b, sizeof b,
                      "floor/anchor: new offset from %s: p(%.3f %.3f %.3f) m, yaw %.1f deg (gen %u) -- vertical y=%+.3f m %s",
                      offset_path_.c_str(), offset_.p[0], offset_.p[1], offset_.p[2], yaw, generation_, offset_.p[1],
                      apply_vertical_ ? "(applied)" : "(IGNORED: floor from chaperone)");
        say(b);
    }
}

namespace {
enum class DriftGlide { Law, Old, Hidden };
// PIBRIDGE_DRIFT_GLIDE: how a drift correction is applied. Default (2026-12-05) the gain law (drift_step); `old` the
// room-offset glide (0.05 m/s, 2 deg/s boosted by the head rate, about the world origin: 2026-12-05 04:52 the user saw
// the picture ride along with a 44 deg/s head turn); `hidden` the 2026-11-20 variant (3 mm/s + 0.6 mm/s per deg/s,
// 0.05 deg/s + 0.01 deg/s per deg/s, also about the origin).
DriftGlide drift_glide_mode() {
    static const DriftGlide m = [] {
        const char* e = std::getenv("PIBRIDGE_DRIFT_GLIDE");
        const std::string_view v = e != nullptr ? std::string_view(e) : std::string_view();
        return v == "old" ? DriftGlide::Old : v == "hidden" ? DriftGlide::Hidden : DriftGlide::Law;
    }();
    return m;
}
} // namespace

void World::step(std::int64_t now_ns, const RigidPose& raw, const HeadMotion& m) {
    double dt = last_step_ns_ > 0 ? static_cast<double>(now_ns - last_step_ns_) * 1e-9 : 0.0;
    last_step_ns_ = now_ns;
    dt = std::clamp(dt, 0.0, 0.1);
    if (!have_applied_) {
        applied_ = offset_; // the first offset of the session: placed at once
        have_applied_ = true;
        placed_ = true;
        say("floor/anchor: offset placed at once (y=" + std::to_string(applied_.p[1]) + " m, no glide)");
        return;
    }
    if (drift_ && !snap_ && drift_glide_mode() == DriftGlide::Law) {
        step_drift(now_ns, dt, raw, m);
        return;
    }
    const double head_dps = m.dps;
    // faster while the head turns: 1x up to 20 deg/s, 3x from 60 deg/s
    const double boost = 1.0 + 2.0 * std::clamp((head_dps - 20.0) / 40.0, 0.0, 1.0);
    const bool hidden = drift_ && !snap_ && drift_glide_mode() == DriftGlide::Hidden;
    const double slew_m = hidden ? 0.003 + 0.0006 * head_dps : SLEW_M_S * boost;
    const double slew_deg = hidden ? 0.05 + 0.01 * head_dps : SLEW_DEG_S * boost;
    const Vec3 dp = geom::sub(offset_.p, applied_.p);
    const double dist = geom::norm(dp);
    const double max_d = slew_m * dt;
    applied_.p = dist <= max_d ? offset_.p : geom::add(applied_.p, geom::scale(dp, max_d / dist));
    const double ang = quat_angle(applied_.q, offset_.q);
    const double max_a = slew_deg * M_PI / 180.0 * dt;
    applied_.q = ang <= max_a || ang < 1e-6 ? offset_.q : slerp(applied_.q, offset_.q, max_a / ang);
    if (apply_vertical_) {
        applied_.p[1] = offset_.p[1]; // the floor (y) is held: snap to target, never glide; only x/z glide
    }
    // diagnostics: a glide is the floor visibly moving. Log it rate-limited while it runs, once when it settles.
    const double gap = geom::norm(geom::sub(offset_.p, applied_.p));
    if (gap > 1e-4 || quat_angle(applied_.q, offset_.q) > 1e-4) {
        gliding_ = true;
        if (log_ && now_ns - last_glide_log_ns_ > (hidden ? 10'000'000'000 : 500'000'000)) {
            last_glide_log_ns_ = now_ns;
            char b[220];
            std::snprintf(b, sizeof b,
                          "floor/anchor: gliding -- applied y=%.3f -> target y=%.3f (gap %.3f m, %.1fx, head %.0f deg/s)",
                          applied_.p[1], offset_.p[1], gap, boost, head_dps);
            say(b);
        }
    } else if (gliding_) {
        gliding_ = false;
        say("floor/anchor: glide settled at y=" + std::to_string(applied_.p[1]) + " m");
    }
}

void World::step_drift(std::int64_t now_ns, double dt, const RigidPose& raw, const HeadMotion& m) {
    // the gain law (drift_step): yaw about the head and horizontal translation at a fraction of the head's own
    // motion, nothing while still. The vertical keeps the earlier behaviour: a drift correction's y glides at the
    // room-offset slew (the estimator writes y = 0: the chaperone carries the floor), and with the anchor floor on
    // (PIMAX_ANCHOR_VERTICAL=1) it snaps.
    const auto [dyaw, dpos] = drift_step(applied_, offset_, raw, m, dt, law_);
    drift_yaw_deg_ += std::fabs(dyaw);
    drift_m_ += dpos;
    drift_yaw_total_deg_ += std::fabs(dyaw);
    drift_m_total_ += dpos;
    const double dy = offset_.p[1] - applied_.p[1];
    const double max_dy = SLEW_M_S * dt;
    applied_.p[1] = apply_vertical_ || std::fabs(dy) <= max_dy ? offset_.p[1] : applied_.p[1] + std::copysign(max_dy, dy);
    // diagnostics: the remaining error (yaw, the head's horizontal position error), what has been applied; one line
    // per second while a step is taken, one when the correction is within its deadbands
    const double e_deg = wrap_rad(yaw_of(offset_.q) - yaw_of(applied_.q)) * 180.0 / M_PI;
    const Vec3 ht = compose(offset_, raw).p, ha = compose(applied_, raw).p;
    const double e_m = std::hypot(ht[0] - ha[0], ht[2] - ha[2]);
    const bool active = dyaw != 0.0 || dpos != 0.0;
    if (active) {
        drift_log_ = true;
        if (log_ && now_ns - last_drift_log_ns_ > 1'000'000'000) {
            last_drift_log_ns_ = now_ns;
            char b[300];
            std::snprintf(b, sizeof b,
                          "floor/anchor: drift step -- remaining yaw %+.2f deg, head %.3f m; applied %.2f deg, %.3f m "
                          "(session %.2f deg, %.3f m); head yaw %.0f deg/s, %.2f m/s%s",
                          e_deg, e_m, drift_yaw_deg_, drift_m_, drift_yaw_total_deg_, drift_m_total_, m.yaw_dps, m.speed,
                          m.still ? " STILL" : "");
            say(b);
        }
    } else if (drift_log_ && std::fabs(e_deg) <= law_.yaw_dead_deg && e_m <= law_.pos_dead_m) {
        drift_log_ = false;
        char b[220];
        std::snprintf(b, sizeof b,
                      "floor/anchor: drift correction within its deadbands -- remaining yaw %+.2f deg, head %.3f m; "
                      "applied %.2f deg, %.3f m",
                      e_deg, e_m, drift_yaw_deg_, drift_m_);
        say(b);
    }
}

RigidPose World::update(std::int64_t ts_ns, const RigidPose& raw, bool position_valid, const HeadMotion& m,
                        std::int64_t now_ns) {
    keep_ring(now_ns);
    record(ts_ns, raw, position_valid);
    refresh_offset(now_ns);
    if (have_offset_) {
        step(now_ns, raw, m);
    }
    const RigidPose off = have_applied_ ? applied_ : RigidPose{};
    // a new room offset (recognised or set up) replaces an earlier recenter: it would shift the room
    if (generation_ != seen_generation_) {
        seen_generation_ = generation_;
        const bool had = recenter_.p[0] != 0 || recenter_.p[1] != 0 || recenter_.p[2] != 0;
        recenter_ = RigidPose{};
        if (had) {
            say("floor/anchor: recenter cleared by a new room offset");
        }
    }
    if (recenter_wanted_.exchange(false)) {
        // the head now: its forward (-Z) onto -Z, its position over the origin, the floor kept
        const RigidPose w = compose(recenter_, compose(off, raw));
        const Vec3 fwd = slam::qrot(w.q, Vec3{0, 0, -1});
        const double yaw = std::atan2(-fwd[0], -fwd[2]);
        RigidPose t;
        t.q = {0, std::sin(-yaw / 2), 0, std::cos(-yaw / 2)};
        t.p = slam::qrot(t.q, Vec3{-w.p[0], 0, -w.p[2]});
        recenter_ = compose(t, recenter_);
        char b[200];
        std::snprintf(b, sizeof b, "floor/anchor: recenter applied -- yaw %.1f deg, origin over head, floor kept",
                      yaw * 180.0 / M_PI);
        say(b);
    }
    RigidPose out = compose(recenter_, off);
    // without apply_vertical_ a room offset's y is 0 (refresh_offset): the chaperone sets the floor; what is left in y
    // is a drift correction's vertical (gliding like the rest)
    // floor diagnostic (~1 Hz): the raw head height (SLAM), the stored offset vertical, what we apply, and the final
    // head y we hand out. Shows whether the start drift is the raw SLAM y settling, and whether applying the anchor
    // floor would double with the chaperone's own standing height.
    if (log_ && now_ns - last_floor_log_ns_ > 1'000'000'000) {
        last_floor_log_ns_ = now_ns;
        char b[240];
        std::snprintf(b, sizeof b,
                      "floor diag: raw_y=%+.3f offset_y=%+.3f applied_y=%+.3f out_head_y=%+.3f have_offset=%d apply_vert=%d",
                      raw.p[1], offset_.p[1], applied_.p[1], raw.p[1] + out.p[1], have_offset_ ? 1 : 0,
                      apply_vertical_ ? 1 : 0);
        say(b);
    }
    return out;
}

} // namespace pibridge::headtrack
