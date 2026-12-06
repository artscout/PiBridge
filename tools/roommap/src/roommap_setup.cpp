// SPDX-License-Identifier: MIT
// Ported from omarchyvr omarchyvr-roommap/src/setupcmd.rs (MIT OR Apache-2.0): `pibridge-roommap setup fast|full|show`
// and `pibridge-roommap auto`. The Rust tool talks to the user in the headset through omarchyvr-hud (an OpenXR overlay
// panel); PiBridge's in-headset UI lives in tools/roomsetup and the app (another part), so this port runs the same steps
// without a panel: every prompt is printed (for the app's output) and the head comes from Monado's head ring (forward
// by holding still works; triggers and the traced boundary need a panel's input, i.e. setup full needs the app).
#include "roommap_cli.h"
#include "drift_estimator.h"

#include "pibridge/anchor/backend.h"
#include "pibridge/anchor/stage.h"
#include "pibridge/anchor/rustx.h"
#include "pibridge/cam/io.h"
#include "pibridge/cam/rustfmt.h"
#include "pibridge/roommap/align.h"
#include "pibridge/roommap/floor.h"
#include "pibridge/roommap/guide_ipc.h"
#include "pibridge/roommap/light.h"
#include "pibridge/roommap/live.h"
#include "pibridge/roommap/pipeline.h"
#include "pibridge/roommap/setup.h"

#include <algorithm>
#include <cerrno>
#include <deque>
#include <initializer_list>
#include <chrono>
#include <cmath>
#include <numeric>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

namespace pibridge::roommap::cli {

namespace g = cam::geom;
namespace rf = cam::rfmt;
namespace rs = anchor::rs;
using session::Alignment;
using Clock = std::chrono::steady_clock;

namespace {

const char* SETUP_HELP =
    "pibridge-roommap setup fast|full [--name NAME] [--label TEXT] [--no-hud] [--map-seconds S]\n"
    "    guided room setup (docs/ROOM-SETUP.md): fast = look around in the middle (~30 s), automatic floor\n"
    "    and play area, forward by trigger or holding still; full = map walk (60 s), floor touch, traced boundary, forward.\n"
    "    Saves NAME/room-setup.toml and puts the room in place (needs Monado with 6DoF and the anchor hook).\n"
    "pibridge-roommap setup show [--name NAME]\n"
    "pibridge-roommap auto [--name NAME] [--wait S] [--status FILE] [--confirm S] [--follow S]\n"
    "    at a session start: wait for Monado's head ring, recognise the room (retries for --wait s, default 120),\n"
    "    apply floor + centre + forward; state in $XDG_RUNTIME_DIR/omarchyvr-room.status";

double secs(Clock::time_point a) {
    return std::chrono::duration<double>(Clock::now() - a).count();
}

std::string runtime_file(const char* name) {
    const std::string d = cam::env_os("XDG_RUNTIME_DIR").value_or("/tmp");
    return cam::path_join(d, name);
}

std::string status_path() {
    return runtime_file("omarchyvr-room.status");
}

std::string stage_bounds_path() {
    if (auto v = cam::env_os("PIMAX_STAGE_BOUNDS_FILE"); v && !v->empty()) {
        return *v;
    }
    return runtime_file("pimax-stage-bounds");
}

void write_status(const std::string& path, const std::string& state, const std::string& room, std::uint32_t pid,
                  const std::string& text) {
    std::string clean = text;
    for (auto& c : clean) {
        if (c == '"' || c == '\n') {
            c = ' ';
        }
    }
    const std::string t = "# omarchyvr-roommap auto / setup (docs/ROOM-SETUP.md)\nstate = \"" + state + "\"\nroom = \"" +
                          room + "\"\npid = " + std::to_string(pid) + "\ntext = \"" + clean + "\"\nwhen = " +
                          std::to_string(unix_now()) + "\n";
    const std::string tmp = rs::with_extension(path, "tmp");
    if (!cam::write_file(tmp, t) || std::rename(tmp.c_str(), path.c_str()) != 0) {
        std::fprintf(stderr, "cannot write %s\n", path.c_str());
    }
    std::printf("room: %s\n", text.c_str());
}

bool tag_holds(std::uint32_t pid) {
    const auto l = anchor::read_lease(anchor::lease_path());
    const auto o = anchor::read_offset(anchor::offset_path());
    return l && l->kind == "anchor" && l->session == pid && o && o->first == pid;
}

bool alive(std::uint32_t pid) {
    return pid != 0 && cam::path_exists("/proc/" + std::to_string(pid));
}

std::optional<std::uint32_t> ring_pid() {
    return anchor::feed_now().live_pid();
}

std::optional<std::uint32_t> ring_owner() {
    if (auto r = anchor::HeadRing::read(anchor::ring_path())) {
        return r->pid;
    }
    return std::nullopt;
}

R<void> feed_ok(std::uint32_t pid) {
    const auto f = anchor::feed_now();
    if (const auto p = f.live_pid(); p && *p == pid) {
        return {};
    }
    return std::unexpected(f.plain() + "; nothing saved");
}

/// The guide without an in-headset panel: prompts printed (each new one; a running counter at most once a second),
/// the head from Monado's head ring in the room frame of this session's fix.
class RingGuide : public setup::Guide {
public:
    RingGuide(std::string dir, std::uint32_t pid) : dir_(std::move(dir)), pid_(pid), t0_(Clock::now()), last_t_(Clock::now()) {}

    void say(const std::string& title, const std::string& text, std::optional<float>) override {
        const std::string key = title + ": " + text;
        if (key != last_ && (secs(last_t_) >= 1.0 || !last_.starts_with(title))) {
            std::printf("room setup: %s\n", key.c_str());
            last_ = key;
            last_t_ = Clock::now();
        }
    }

    setup::Sample sample() override {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (!conv_ || secs(conv_t_) >= 0.5) {
            conv_t_ = Clock::now();
            conv_.reset();
            if (auto r = store::RelocResult::load(cam::path_join(dir_, "last-reloc.toml")); r && r->pid == pid_ && pid_ != 0) {
                conv_ = r->align.pose();
            }
        }
        setup::Sample s;
        s.t = secs(t0_);
        if (!conv_) {
            return s;
        }
        if (auto r = anchor::HeadRing::read(anchor::ring_path()); r && r->pid == pid_) {
            for (auto it = r->samples.rbegin(); it != r->samples.rend(); ++it) {
                if (it->valid) {
                    const g::Pose room = conv_->compose(it->pose);
                    const g::Vec3 f = g::mat_vec(room.r, {0.0, 0.0, -1.0});
                    s.head = std::pair{room.t, setup::heading(f[0], f[2])};
                    head_ys_.push_back(room.t[1]);
                    break;
                }
            }
        }
        return s;
    }

    /// The head height standing upright, from every head sample of this setup so far (the room frame): the 90th
    /// percentile, so a glance down at the controller or at the FINISH button (live 2026-12-05: the floor came out 11
    /// cm too low, the player 11 cm too tall) does not become the floor, nor does a hop. nullopt before 20 samples.
    std::optional<double> upright_head_y() const {
        if (head_ys_.size() < 20) {
            return std::nullopt;
        }
        std::vector<double> v = head_ys_;
        std::sort(v.begin(), v.end());
        return v[static_cast<std::size_t>(0.9 * static_cast<double>(v.size() - 1))];
    }

    template <class F>
    auto during(const std::string& title, const std::string& text, F f) {
        say(title, text, 0.0f);
        std::printf("room setup: %s: %s\n", title.c_str(), text.c_str());
        return f();
    }

    void restart_clock() { t0_ = Clock::now(); }
    std::uint32_t pid() const { return pid_; }

private:
    std::string dir_;
    std::uint32_t pid_;
    Clock::time_point t0_;
    Clock::time_point last_t_;
    std::string last_;
    std::optional<g::Pose> conv_;
    Clock::time_point conv_t_{};
    std::vector<double> head_ys_; // every head sample's room-frame y (upright_head_y)
};

/// The vertical of the interim room offset written after a mapping walk (before the floor of this setup is saved).
/// SteamVR: 0, its chaperone owns the floor. Monado (2026-12-06): the offset carries the floor, so the vertical in
/// place stays (live 2026-12-05 13:15:54: y = 0 written for 4 s dropped the floor by the raw tracker's height, 4.8 m
/// that day); without one in place, the fix's own.
// The vertical of an interim offset written while the room setup runs: SteamVR owns the floor there (y = 0); on the
// Monado backend the offset is the whole room_from_slam (the stage file carries the floor).
double interim_vertical(const Alignment& fix) {
    if (anchor::backend_from_env() != anchor::Backend::Monado) {
        return 0.0;
    }
    return fix.t[1];
}

R<bool> wait_for_wear(RingGuide& gd, double seconds) {
    const auto t0 = Clock::now();
    std::vector<std::pair<Clock::time_point, g::Pose>> poses;
    bool said = false;
    auto checked = Clock::now();
    std::optional<Clock::time_point> bad_since;
    while (secs(t0) < seconds) {
        if (secs(checked) >= 0.5) {
            checked = Clock::now();
            if (auto ok = feed_ok(gd.pid()); ok) {
                bad_since.reset();
            } else {
                if (!bad_since) {
                    bad_since = Clock::now();
                }
                if (secs(*bad_since) > 2.0) {
                    return std::unexpected(ok.error());
                }
            }
        }
        if (auto r = anchor::HeadRing::read(anchor::ring_path()); r && r->pid == gd.pid()) {
            for (auto it = r->samples.rbegin(); it != r->samples.rend(); ++it) {
                if (it->valid) {
                    poses.emplace_back(Clock::now(), it->pose);
                    break;
                }
            }
        }
        std::erase_if(poses, [](const auto& x) { return secs(x.first) >= 3.0; });
        std::vector<g::Pose> ps;
        for (const auto& x : poses) {
            ps.push_back(x.second);
        }
        if (light::moved(ps, 8.0, 0.15)) {
            return true;
        }
        if (!said) {
            gd.say("Room setup", "Put the headset on and look around: the room setup starts when you move your head.",
                   std::nullopt);
            said = true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::printf("room setup: no head movement in %s s: starting anyway\n", rf::fixed(seconds, 0).c_str());
    return false;
}

std::optional<light::Advice> check_light(RingGuide& gd, const std::string& title, double seconds) {
    auto c = cam::DeviceCalib::load_default(std::nullopt);
    if (!c) {
        std::printf("light check skipped: %s\n", c.error().text().c_str());
        return std::nullopt;
    }
    const std::size_t ids[2] = {0, 1};
    auto rg = stereo::Rig::from_calib(c->first, ids);
    if (!rg) {
        std::printf("light check skipped: %s\n", rg.error().c_str());
        return std::nullopt;
    }
    const std::size_t need = pipeline::build_params(0.2, 15.0).kf_min_points;
    light::MeasureOpts o;
    o.every = 4;
    const auto t0 = Clock::now();
    for (;;) {
        auto qs = light::measure_source("broker", 2.0, o, *rg, orb::OrbParams{});
        if (!qs) {
            std::printf("light check skipped: %s\n", qs.error().c_str());
            return std::nullopt;
        }
        if (qs->empty()) {
            return std::nullopt;
        }
        const auto r = light::summarise(*qs, need);
        light::FrameQuality q;
        q.mean = r.mean;
        q.stereo = r.stereo;
        const auto a = light::advice(q, need);
        std::printf("light check: brightness %s/255 (exposure %u gain %u), %zu stereo points per view (a view needs %zu): %s\n",
                    rf::fixed(r.mean, 0).c_str(), r.exposure, r.gain, r.stereo, need, light::advice_debug(a));
        if (a != light::Advice::TooDark || secs(t0) >= seconds) {
            return a;
        }
        gd.say(title,
               std::string(light::advice_text(a)) + " (" + std::to_string(r.stereo) + " points in view, brightness " +
                   rf::fixed(r.mean, 0) + " of 255.)",
               std::nullopt);
    }
}

R<void> map_with_feedback(RingGuide& gd, const std::string& title, const std::string& text, Args args, bool append,
                          const std::function<void(const light::MapProgress&)>& also = {},
                          const std::function<bool()>* stop_early = nullptr,
                          const std::function<void(const std::vector<guide::P3f>&)>* scan = nullptr) {
    if (append) {
        args.push_back("--append");
    } else {
        // --cover-target 0.8: the walk continues until at least ~10 of the 12 head-yaw sectors have been faced (the
        // room is actually looked at all around), not a fixed timer; the hard cap stays --seconds + --extend
        // (room-setup rework Phase 1, premature-exit fix).
        for (const auto& x : s({"--min-keyframes", "8", "--extend", "30", "--cover-target", "0.8"})) {
            args.push_back(x);
        }
    }
    auto last = Clock::now() - std::chrono::seconds(5);
    const std::function<void(const light::MapProgress&)> cb = [&](const light::MapProgress& p) {
        if (also) {
            also(p);
        }
        if (secs(last) < 0.7) {
            return;
        }
        last = Clock::now();
        std::printf("room setup: %s: %s\n", title.c_str(), light::progress_text(p).c_str());
    };
    return gd.during(title, text, [&] { return cmd_build_with(args, &cb, stop_early, scan); });
}

void backup_map(const std::string& dir) {
    const std::string m = cam::path_join(dir, "map.bin");
    if (cam::path_exists(m)) {
        if (auto b = cam::read_file(m)) {
            (void)cam::write_file(cam::path_join(dir, "map.bin.prev"), *b);
        }
    }
}

R<store::RelocResult> save_fix_from_current(const std::string& dir, std::uint32_t pid, const std::string& what) {
    const Alignment at_mapping = live::current_offset(pid);
    const auto corr = store::last_correction(dir);
    if (corr) {
        std::printf("loop closure of the mapping walk: the tracker ended %s cm (%s cm vertically) and %s deg from the map "
                    "frame; included in the room fix\n",
                    rf::fixed(g::norm(corr->t) * 100.0, 1).c_str(), rf::fixed(std::fabs(corr->t[1]) * 100.0, 1).c_str(),
                    rf::fixed(std::fabs(rf::to_degrees(corr->yaw)), 2).c_str());
    }
    store::RelocResult r;
    r.map = dir;
    r.source = what;
    r.align = store::fix_after_mapping(at_mapping, corr);
    r.pid = pid;
    if (auto w = r.save(cam::path_join(dir, "last-reloc.toml")); !w) {
        return std::unexpected(w.error());
    }
    return r;
}

/// PiBridge: the fast setup is done standing, so a floor found in the points less than this below the head is a table
/// or a bed, not the floor (live 2026-10-19: a desk 0.76 m below the head was taken; the Rust tool's gate is 0.4 m).
inline constexpr double STANDING_MIN_BELOW_M = 1.0;

/// A points floor too close below the head for a standing user: set aside (floor.toml.rejected), then the map is
/// searched again for a layer at least STANDING_MIN_BELOW_M below the head; the controller touch follows when none.
void reject_table_floor(RingGuide& gd, const std::string& dir, const std::string& name) {
    auto f = floor::StoredFloor::load(dir);
    if (!f || f->source != floor::FloorSource::Points || f->head_above_m >= STANDING_MIN_BELOW_M) {
        return;
    }
    std::printf("floor at %s m is only %s m below the head: not the floor for a standing user (a table?)\n",
                rf::fixed(f->y, 3, true).c_str(), rf::fixed(f->head_above_m, 2).c_str());
    const std::string p = cam::path_join(dir, "floor.toml");
    std::rename(p.c_str(), (p + ".rejected").c_str());
    gd.say("Floor", "The lowest surface seen was only " + rf::fixed(f->head_above_m, 2) +
                        " m below your head (a table?). Looking for the real floor...",
           std::nullopt);
    (void)cmd_floor(s({"detect", "--save", "--name", name.c_str(), "--min-below", "1.0"}));
}

R<std::string> ensure_floor(RingGuide& gd, const std::string& dir, const std::string& name, bool confirm_touch,
                            bool standing) {
    if (!floor::StoredFloor::load(dir)) {
        (void)cmd_floor(s({"detect", "--save", "--name", name.c_str(),
                           "--min-below", standing ? "1.0" : "0.4"}));
    }
    if (standing) {
        reject_table_floor(gd, dir, name);
    }
    const bool have = floor::StoredFloor::load(dir).has_value();
    if (have && !confirm_touch) {
        return std::string("floor from the map");
    }
    const std::string why = have ? "Confirm the floor" : "Floor";
    const std::string text =
        "Lay the RIGHT controller flat on the floor in front of you and let go. Keep looking at it for 2 seconds.";
    const auto r = gd.during(why, text, [&] {
        return cmd_floor(s({"touch", "--hand", "right", "--save", "--seconds", "25", "--name", name.c_str()}));
    });
    if (r && floor::StoredFloor::load(dir)) {
        return std::string("floor from the controller on the floor");
    }
    if (have) {
        gd.say(why, "No controller seen on the floor: keeping the floor found in the map.", std::nullopt);
        std::this_thread::sleep_for(std::chrono::seconds(2));
        return std::string("floor from the map (the controller touch did not work)");
    }
    if (!r) {
        return std::unexpected("no floor: the map shows none and the controller touch failed (" + r.error() +
                               "). Look at the floor while mapping, or turn on controller tracking.");
    }
    return std::unexpected("no floor stored (the controller touch found no room fix)");
}

R<setup::RoomSetup> finish(RingGuide& gd, const std::string& dir, const std::string& name, setup::SetupMode mode,
                           const std::string& label, setup::P2 centre, double yaw, double head_y,
                           std::vector<setup::P2> boundary, const store::RelocResult& res, bool apply_offset = true,
                           bool seated = false) {
    const auto sf = floor::StoredFloor::load(dir);
    const double floor_y = sf ? sf->y : std::numeric_limits<double>::quiet_NaN();
    setup::RoomSetup st;
    st.label = label;
    st.mode = mode;
    st.seated = seated;
    st.centre = centre;
    st.yaw = yaw;
    st.boundary = std::move(boundary);
    // head_m is the HEAD-RELATIVE floor drop (how far the floor is below the face); the chaperone write uses it as
    // --eye-height. We use the floor's stored drop (head_above_m) directly so a raw room-frame floor y (which carries a
    // huge absolute SLAM offset) can never leak into the chaperone; fall back to head_y - floor_y only if unset.
    st.head_m = (sf && sf->head_above_m > 0.1) ? sf->head_above_m : (head_y - floor_y);
    st.when = unix_now();
    if (!setup::inside(st.boundary, st.centre)) {
        const double n = static_cast<double>(st.boundary.size());
        setup::P2 c{0.0, 0.0};
        for (const auto& p : st.boundary) {
            c = {c[0] + p[0] / n, c[1] + p[1] / n};
        }
        st.centre = c;
        gd.say("Centre", "You stood outside the traced area: the middle of the area is the centre.", std::nullopt);
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }
    st.play_area = setup::play_area(st.boundary_setup());
    if (st.play_area[0] < 0.3 || st.play_area[1] < 0.3) {
        return std::unexpected("the play area around the centre is too small (" + rf::fixed(st.play_area[0], 1) + " x " +
                               rf::fixed(st.play_area[1], 1) + " m): run the setup again");
    }
    if (auto w = st.save(dir); !w) {
        return std::unexpected(w.error());
    }
    std::printf("saved %s: %s\n", cam::path_join(dir, setup::FILE).c_str(), st.describe().c_str());
    // The commit is the backend's (anchor/backend.h; each keeps its own rooms):
    //   SteamVR: never the world offset. The floor/centre/forward go into SteamVR's chaperone (pibridge-roomsetup
    //            --vr-standing writes the standing zero pose and commits it live, from the saved floor plane).
    //   Monado:  the world offset is room_from_slam (applied live by pibridge-headtrack); the floor / centre / forward /
    //            play area go into the stage file the pose-shm driver applies as STAGE (write_offset's Monado branch,
    //            libpibridge-anchor stage.h) -- the chaperone of this backend.
    (void)apply_offset;
    if (anchor::backend_from_env() == anchor::Backend::Monado) {
        if (auto w = write_offset(dir, res, res.pid, false, false, anchor::Role::Setup); !w) {
            return std::unexpected("the room offset could not be written: " + w.error());
        }
        std::printf("monado: the setup is saved; the stage (floor, centre, forward, play area) and the room offset are "
                    "written\n");
    } else {
        std::printf("steamvr: the setup is saved; the floor/centre/forward go into SteamVR's chaperone, never a "
                    "world offset\n");
    }
    write_status(status_path(), "ok", name, res.pid, "Room \"" + name + "\" set up: " + st.describe());
    return st;
}

R<setup::RoomSetup> run_steps(RingGuide& gd, setup::SetupMode mode, const std::string& dir, const std::string& name,
                              const std::string& label, double map_s, const std::string& title) {
    const std::uint32_t pid = gd.pid();
    auto map_args = [&](double secs_) {
        return s({"--source", "broker", "--seconds", rf::fixed(secs_, 0).c_str(), "--name", name.c_str()});
    };
    bool have_fix = false;
    if (auto w = wait_for_wear(gd, 60.0); !w) {
        return std::unexpected(w.error());
    }
    (void)check_light(gd, title, 30.0);
    if (auto f = feed_ok(pid); !f) {
        return std::unexpected(f.error());
    }
    if (mode == setup::SetupMode::Fast && cam::path_exists(cam::path_join(dir, "map.bin"))) {
        const auto r = gd.during(
            title, "Stand in the middle of your play space. Look around slowly: left, right, behind you, and at the floor.",
            [&] { return cmd_relocalize(s({"--source", "broker", "--seconds", "25", "--name", name.c_str()})); });
        if (r) {
            have_fix = true;
            if (auto m = map_with_feedback(gd, title, "Room recognised. Keep looking around for a few seconds.", map_args(12.0),
                                           true);
                !m) {
                std::printf("map not updated: %s\n", m.error().c_str());
            }
        } else {
            if (auto f = feed_ok(pid); !f) {
                return std::unexpected(f.error());
            }
            std::printf("room not recognised (%s): mapping it anew\n", r.error().c_str());
            gd.say(title, "This room does not match the saved map: making a new one.", std::nullopt);
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
    }
    if (!have_fix) {
        const std::string text =
            mode == setup::SetupMode::Fast
                ? "Stand in the middle of your play space. Look around slowly: left, right, behind you, and at the floor."
                : "Walk slowly through the room. Look at every wall, the furniture and the floor around you. End where you "
                  "started.";
        backup_map(dir);
        if (auto m = map_with_feedback(gd, mode == setup::SetupMode::Fast ? title : "1/4 Map the room", text,
                                       map_args(map_s), false);
            !m) {
            return std::unexpected(m.error());
        }
        if (auto f = save_fix_from_current(dir, pid, "room setup (map built in this session)"); !f) {
            return std::unexpected(f.error());
        } else {
            // the live world becomes the corrected room frame now (see run_steps_headset): the chaperone written at
            // the end is then in the frame every later session relocalizes into
            Alignment al = f->align;
            al.t[1] = interim_vertical(f->align);
            if (auto w = store::write_offset(al, pid); !w) {
                std::fprintf(stderr, "room setup: the room offset could not be applied: %s\n", w.error().text().c_str());
            }
        }
    }
    auto res = store::RelocResult::load(cam::path_join(dir, "last-reloc.toml"));
    if (!res) {
        return std::unexpected(res.error());
    }
    if (res->pid != pid) {
        return std::unexpected("the room fix belongs to another Monado session");
    }
    gd.say(mode == setup::SetupMode::Fast ? title : "2/4 Floor", "Finding the floor...", std::nullopt);
    auto note = ensure_floor(gd, dir, name, mode == setup::SetupMode::Full, mode == setup::SetupMode::Fast);
    if (!note) {
        return std::unexpected(note.error());
    }
    std::printf("%s\n", note->c_str());
    auto fl = floor::StoredFloor::load(dir);
    if (!fl) {
        return std::unexpected("no floor: " + fl.error());
    }
    const double floor_y = fl->y;
    std::optional<std::vector<setup::P2>> boundary_room;
    if (mode == setup::SetupMode::Full) {
        gd.restart_clock();
        auto tr = setup::trace_boundary(gd, 240.0);
        if (!tr) {
            return std::unexpected(tr.error());
        }
        auto b = setup::clean_boundary(*tr, 0.05);
        if (!b) {
            return std::unexpected(b.error());
        }
        boundary_room = *b;
    }
    gd.restart_clock();
    auto cf = setup::confirm_forward(gd, 120.0);
    if (!cf) {
        return std::unexpected(cf.error());
    }
    const auto [centre, yaw, head_y] = *cf;
    std::vector<setup::P2> boundary;
    if (boundary_room) {
        boundary = *boundary_room;
    } else {
        auto m = map::RoomMap::load(dir);
        if (!m) {
            return std::unexpected(m.error());
        }
        const auto [pts, heads] = floor::map_points(*m, 4.5);
        (void)heads;
        std::vector<std::array<double, 3>> p3(pts.begin(), pts.end());
        const auto [obs, ext] = setup::obstacles_from_points(p3, floor_y, centre, yaw);
        for (const auto& p : setup::free_area(obs, ext, 2.5)) {
            boundary.push_back(setup::to_room(centre, yaw, p));
        }
    }
    return finish(gd, dir, name, mode, label, centre, yaw, head_y, std::move(boundary), *res);
}

/// PiBridge: the guide of the in-headset room setup (`setup fast --guide DIR`, docs/ROOM-SETUP.md "Map the room in the
/// headset"). The prompts and the mapping feedback go to DIR/state for `pibridge-roomsetup --map` (passthrough, floor
/// grid, boundary, controller); the user's answers come back in DIR/answer (pibridge/roommap/guide_ipc.h). The head
/// still comes from Monado's head ring (RingGuide).
class HeadsetGuide : public RingGuide {
public:
    HeadsetGuide(std::string dir, std::uint32_t pid, std::string guide_dir, pid_t tool, std::optional<double> eye)
        : RingGuide(std::move(dir), pid), guide_(std::move(guide_dir)), tool_(tool), eye_(eye) {}
    /// The user's eye height standing upright (--eye-height): the floor from the head is the first floor method.
    std::optional<double> eye() const { return eye_; }

    void say(const std::string& title, const std::string& text, std::optional<float> progress) override {
        RingGuide::say(title, text, progress);
        if (st_.title == title && st_.text == text && st_.progress == (progress ? std::optional<double>(*progress) : std::nullopt)) {
            return;
        }
        st_.title = title;
        st_.text = text;
        st_.progress = progress ? std::optional<double>(*progress) : std::nullopt;
        publish();
    }
    void step(const std::string& s) {
        st_.step = s;
        st_.progress.reset();
        publish();
    }
    void mapping(const light::MapProgress& p) {
        if (st_.keyframes == p.keyframes && st_.points == p.quality.stereo) {
            return;
        }
        st_.keyframes = p.keyframes;
        st_.points = p.quality.stereo;
        publish();
    }
    void conv(const Alignment& a) {
        st_.conv = guide::Conv{a.yaw, {a.t[0], a.t[1], a.t[2]}};
        publish();
    }
    void floor_y(std::optional<double> y) {
        st_.floor = y;
        publish();
    }
    void boundary(std::vector<setup::P2> b) {
        st_.boundary = std::move(b);
        publish();
    }
    /// The growing scan cloud for the headset overlay (room frame): a binary file of its own (not the text state),
    /// overwritten atomically; the headset polls it during the map step. Already throttled by the caller's tick.
    void scan(const std::vector<guide::P3f>& pts) {
        if (auto w = guide::write_atomic(guide_, guide::POINTS_FILE, guide::format_points(pts)); !w) {
            std::fprintf(stderr, "%s\n", w.error().c_str());
        }
        if (++scan_log_ % 5 == 0) {
            std::printf("room setup: scan cloud %zu points -> %s\n", pts.size(), guide::POINTS_FILE);
        }
    }

    /// The next answer of the headset for `step`: an error when the headset tool is gone, the head feed is lost, the
    /// user stopped the setup in the headset, or nothing came in `timeout_s`.
    R<guide::Answer> wait(const std::string& step, double timeout_s) {
        const auto t0 = Clock::now();
        auto checked = Clock::now();
        std::optional<Clock::time_point> bad_since;
        for (;;) {
            if (auto t = guide::read_file(guide_, guide::ANSWER_FILE)) {
                if (auto a = guide::parse_answer(*t); a && a->id > last_ && a->pid == static_cast<std::uint32_t>(tool_)) {
                    last_ = a->id;
                    if (a->kind == "cancel") {
                        return std::unexpected(std::string("stopped in the headset"));
                    }
                    if (a->step == step) {
                        return *a;
                    }
                }
            }
            if (tool_ > 1 && ::kill(tool_, 0) != 0 && errno != EPERM) {
                return std::unexpected(std::string("the headset view (pibridge-roomsetup) ended"));
            }
            if (secs(checked) >= 0.5) {
                checked = Clock::now();
                if (auto ok = feed_ok(pid()); ok) {
                    bad_since.reset();
                } else {
                    if (!bad_since) {
                        bad_since = Clock::now();
                    }
                    if (secs(*bad_since) > 2.0) {
                        return std::unexpected(ok.error());
                    }
                }
            }
            if (secs(t0) > timeout_s) {
                return std::unexpected("no answer in the headset in " + rf::fixed(timeout_s, 0) + " s: run the setup again");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    /// Whether the headset pressed Finish during the look-around (the map step's only chip); consumes the answer so
    /// the next wait() does not see it again. Used as cmd_build_with's stop_early hook (the mapping loop polls it).
    bool finish_requested() {
        if (auto t = guide::read_file(guide_, guide::ANSWER_FILE)) {
            if (auto a = guide::parse_answer(*t); a && a->id > last_ && a->pid == static_cast<std::uint32_t>(tool_) &&
                                                  a->step == "map" && a->kind == "next") {
                last_ = a->id;
                return true;
            }
        }
        return false;
    }

private:
    void publish() {
        st_.pid = static_cast<std::uint32_t>(::getpid());
        st_.seq++;
        if (auto w = guide::write_atomic(guide_, guide::STATE_FILE, guide::format_state(st_)); !w) {
            std::fprintf(stderr, "%s\n", w.error().c_str());
        }
    }

    std::string guide_;
    pid_t tool_;
    std::optional<double> eye_;
    guide::State st_;
    std::uint64_t last_ = 0;
    int scan_log_ = 0; // rate-limit the scan-cloud write log
};

/// The headset's next answer for `step` whose kind is one of `kinds`; any other kind (a stray repeat / back / next from
/// a chip the step does not have) is ignored and the wait goes on. This is the rule for EVERY menu-like step: an
/// unexpected answer must never advance the flow with a default value (the infinite-repeat / wrong-step bugs).
R<guide::Answer> wait_for(HeadsetGuide& gd, const std::string& step, std::initializer_list<const char*> kinds,
                          double timeout_s) {
    for (;;) {
        auto a = gd.wait(step, timeout_s);
        if (!a) {
            return a;
        }
        for (const char* k : kinds) {
            if (a->kind == k) {
                return a;
            }
        }
        std::printf("room setup: ignoring answer \"%s\" on step %s\n", a->kind.c_str(), step.c_str());
    }
}

/// The fast setup with the headset's answers: the same mapping as run_steps (relocalise a saved map or map anew, the
/// room fix of this session), then the floor shown as a grid on the real floor (trigger = yes, or a controller
/// touches the floor), the boundary (the free area found around you, or drawn on the floor with the controller), and
/// forward where you look when you pull the trigger. The files written are run_steps' (finish).
R<setup::RoomSetup> run_steps_headset(HeadsetGuide& gd, const std::string& dir, const std::string& name,
                                      const std::string& label, double map_s, const std::string& title,
                                      bool apply_offset = true, bool quick_direct = false) {
    const std::uint32_t pid = gd.pid();
    auto map_args = [&](double secs_) {
        return s({"--source", "broker", "--seconds", rf::fixed(secs_, 0).c_str(), "--name", name.c_str()});
    };
    const std::function<void(const light::MapProgress&)> fb = [&gd](const light::MapProgress& p) { gd.mapping(p); };
    const std::function<void(const std::vector<guide::P3f>&)> scanCb = [&gd](const std::vector<guide::P3f>& pts) {
        gd.scan(pts);
    };
    gd.step("wear");
    if (auto w = wait_for_wear(gd, 60.0); !w) {
        return std::unexpected(w.error());
    }
    gd.step("light");
    (void)check_light(gd, title, 30.0);
    if (auto f = feed_ok(pid); !f) {
        return std::unexpected(f.error());
    }
    const std::string look = "Stand in the middle of your play space. Look around slowly: left, right, behind you, and "
                             "at the floor.";
    // the Finish chip on the look-around step ends the walk early (the mapping loop polls this through stop_early)
    const std::function<bool()> stop_cb = [&gd] { return gd.finish_requested(); };

    // --- the mode menu (room-setup rework): the pointer picks Full mapping or Quick setup in the headset. QUICK ROOM
    // SETUP launches with --quick-direct, which skips this menu and goes straight to quick. ---
    bool full = false;
    if (!quick_direct) {
        gd.step("mode");
        gd.say("Room setup",
               "Point at a button and pull the trigger. FULL MAPPING: walk the room and trace the boundary. QUICK SETUP: "
               "look around where you stand and keep the free area found for you.",
               std::nullopt);
        auto a = wait_for(gd, "mode", {"mode"}, 600.0);
        if (!a) {
            return std::unexpected(a.error());
        }
        full = !a->nums.empty() && a->nums[0] >= 0.5;
    } else {
        std::printf("room setup: quick-direct, skipping the mode menu\n");
    }
    const setup::SetupMode smode = full ? setup::SetupMode::Full : setup::SetupMode::Fast;
    const double walk_s = full ? std::max(map_s, 60.0) : map_s;
    std::printf("room setup mode: %s (map walk %s s)\n", full ? "full" : "quick", rf::fixed(walk_s, 0).c_str());

    // Full setup asks the user's standing HEIGHT (рост) up front, in one step -- there is NO separate "floor" step. The
    // headset shows a stature taken from the head and the user fine-tunes it with the stick; the floor is derived from
    // it (the eye height) after the walk. (Quick uses the posture preset instead.)
    double full_eye = gd.eye().value_or(setup::FLOOR_DROP_STAND_M);
    // the head's RAW y at the moment the stature was measured (the headset sends it with the eye height): the floor is
    // that head, in the posture the height was taken, minus the eye height - not the head after the walk / at FINISH
    std::optional<double> full_head_raw_y;
    const auto take_eye = [&](const guide::Answer& a) {
        if (a.kind == "eye" && !a.nums.empty()) {
            full_eye = a.nums[0];
            full_head_raw_y.reset();
            if (a.nums.size() >= 2) {
                full_head_raw_y = a.nums[1];
            }
        }
    };
    if (full) {
        gd.step("height");
        gd.say("Your height",
               "Stand up straight and look ahead. Set your height with the thumbstick if it is off, then press NEXT.",
               std::nullopt);
        auto a = wait_for(gd, "height", {"eye", "next"}, 600.0);
        if (!a) {
            return std::unexpected(a.error());
        }
        take_eye(*a);
        std::printf("room setup: height -> eye height %s m%s\n", rf::fixed(full_eye, 2).c_str(),
                    full_head_raw_y ? (", head raw y " + rf::fixed(*full_head_raw_y, 3, true) + " m at the measure").c_str()
                                    : "");
    }

    // Quick setup asks the posture and the play-area size up front: the posture sets the floor drop below the head
    // (standing / seated) and the size sets the play-circle radius.
    setup::Posture posture = setup::Posture::Stand;
    double quick_radius = setup::ZONE_R_FALLBACK_M;
    if (!full) {
        gd.step("posture");
        gd.say("Posture", "Will you play STANDING or SEATED? Point at a button and pull the trigger.", std::nullopt);
        if (auto a = wait_for(gd, "posture", {"posture"}, 600.0)) {
            posture = setup::posture_parse(a->nums.empty() ? 0 : static_cast<int>(std::lround(a->nums[0])));
        } else {
            return std::unexpected(a.error());
        }
        gd.step("size");
        gd.say("Play area size", "How much space do you have? SMALL ~1 m, MEDIUM ~1.5 m, BIG ~2 m around you.",
               std::nullopt);
        if (auto a = wait_for(gd, "size", {"size"}, 600.0)) {
            quick_radius =
                setup::zone_radius(setup::zone_size_parse(a->nums.empty() ? 1 : static_cast<int>(std::lround(a->nums[0]))));
        } else {
            return std::unexpected(a.error());
        }
        std::printf("quick setup: %s, play circle %s m\n", posture == setup::Posture::Sit ? "seated" : "standing",
                    rf::fixed(quick_radius, 2).c_str());
    }
    const bool seated = !full && posture == setup::Posture::Sit;

    // Room binding: recognise this space against a saved map (relocalize); if recognised, skip the look-around so the
    // user does not have to look around again; otherwise (not recognised, or no saved map) do one look-around to start
    // tracking and save a map. Applies to both flows.
    // Full setup always maps the room AFRESH: never skip the look-around by recognising a saved map (the saved one is
    // then overwritten by this walk -- a fresh scan, as the user expects from "full"). Quick still relocalizes to skip
    // the walk when the room is recognised.
    const bool saved_room = cam::path_exists(cam::path_join(dir, "map.bin"));
    bool recognised = false;
    if (saved_room && !full) {
        gd.step("map");
        const auto r = gd.during(title, look, [&] {
            return cmd_relocalize(s({"--source", "broker", "--seconds", "20", "--name", name.c_str()}));
        });
        if (r) {
            recognised = true;
            std::printf("room recognised against the saved map: skipping the look-around\n");
        } else {
            if (auto f = feed_ok(pid); !f) {
                return std::unexpected(f.error());
            }
            std::printf("room not recognised (%s): a look-around is needed\n", r.error().c_str());
        }
    }
    if (!recognised) {
        gd.step("map");
        backup_map(dir);
        if (auto m = map_with_feedback(gd, title, look, map_args(walk_s), false, fb, &stop_cb, &scanCb); !m) {
            return std::unexpected(m.error());
        }
        if (auto f = save_fix_from_current(dir, pid, "room setup look-around"); !f) {
            return std::unexpected(f.error());
        } else {
            // Make the tracker's live world the CORRECTED room frame right away (room_from_slam with the walk's loop
            // closure, y = 0: SteamVR owns the floor). The chaperone committed at the end of this setup is then written
            // in exactly the frame every later session relocalizes into, so the play area restores where it was drawn.
            Alignment al = f->align;
            al.t[1] = interim_vertical(f->align);
            if (auto w = store::write_offset(al, pid); !w) {
                std::fprintf(stderr, "room setup: the room offset could not be applied: %s\n", w.error().text().c_str());
            }
        }
    }

    // the room fix of this session (its frame for the live head samples); both flows have one after binding
    auto res = store::RelocResult::load(cam::path_join(dir, "last-reloc.toml"));
    if (!res) {
        return std::unexpected(res.error());
    }
    if (res->pid != pid) {
        return std::unexpected("the room fix belongs to another Monado session");
    }
    gd.conv(res->align);

    // the live head in the room frame (centre x z, forward heading, head y); neutral when there is no sample yet
    const auto head_now = [&]() -> std::tuple<setup::P2, double, double> {
        if (const auto h = gd.sample().head) {
            return {setup::P2{h->first[0], h->first[2]}, h->second, h->first[1]};
        }
        return {setup::P2{0.0, 0.0}, 0.0, 1.6};
    };
    // PiBridge (2026-12-06): a floor measured with a controller on it (pibridge-roommap floor touch --save) is kept
    // while the map it is in is unchanged (floor.toml newer than map.bin): the floor from the height is the head
    // minus the eye height setting, and the head point the tracker reports need not sit at the eyes (live
    // 2026-12-06: "+20 cm to my height" on Monado every session, each room setup re-deriving it). As SteamVR and
    // Pimax Play do it: the floor is measured, not guessed.
    const auto touch_floor_kept = [&]() -> std::optional<floor::StoredFloor> {
        auto f = floor::StoredFloor::load(dir);
        struct stat mst {};
        if (!f || f->source != floor::FloorSource::Touch ||
            ::stat(cam::path_join(dir, "map.bin").c_str(), &mst) != 0 ||
            f->when < static_cast<std::uint64_t>(mst.st_mtime)) {
            return std::nullopt;
        }
        return *f;
    };
    // store the floor as a head-relative drop (the chaperone uses the drop, never a raw room-frame y)
    const auto save_floor = [&](double head_y, double drop) -> R<void> {
        if (const auto kept = touch_floor_kept()) {
            std::printf("floor: kept the floor measured with a controller (touch, y %s m; the height would give %s m)\n",
                        rf::fixed(kept->y, 4, true).c_str(), rf::fixed(head_y - drop, 4, true).c_str());
            gd.floor_y(kept->y);
            return {};
        }
        floor::StoredFloor f;
        f.y = head_y - drop;
        f.source = floor::FloorSource::Standing;
        f.head_above_m = drop;
        f.confidence = 0.9;
        f.sigma_m = 0.02;
        f.when = unix_now();
        if (auto w = f.save(dir); !w) {
            return std::unexpected("the floor could not be saved: " + w.error());
        }
        gd.floor_y(f.y);
        return {};
    };

    if (!full) {
        // --- QUICK: no floor step at all. The floor is the posture default silently (standing eye height / 1.60,
        // seated 1.30). One final confirm with a FINISH button, then everything is taken from the LIVE head: centre
        // under the head, forward where the head looks, play area the chosen S/M/L circle. Seated writes a seated-zero
        // chaperone with no perimeter (main.cpp). ---
        const double drop = setup::posture_floor_drop(posture, gd.eye());
        gd.step("confirm");
        gd.say("Ready to save", seated ? "Sit where you want the centre and press FINISH."
                                       : "Stand where you want the centre, look where forward should be, and press FINISH.",
               std::nullopt);
        if (const auto h = gd.sample().head) {
            gd.boundary(setup::circle({h->first[0], h->first[2]}, quick_radius, 32)); // preview the play circle
        }
        if (auto a = wait_for(gd, "confirm", {"next"}, 600.0); !a) {
            return std::unexpected(a.error());
        }
        const auto [centre, yaw, head_y] = head_now();
        // the floor hangs from the head standing upright (the setup's 90th percentile), not from the head at the press
        const double floor_head_y = gd.upright_head_y().value_or(head_y);
        std::printf("floor from height: %s m below the upright head (head y %s m in the room frame; now %s m)\n",
                    rf::fixed(drop, 2).c_str(), rf::fixed(floor_head_y, 3, true).c_str(), rf::fixed(head_y, 3, true).c_str());
        if (auto w = save_floor(floor_head_y, drop); !w) {
            return std::unexpected(w.error());
        }
        std::vector<setup::P2> boundary = setup::circle(centre, quick_radius, 32);
        gd.boundary(boundary);
        return finish(gd, dir, name, smode, label, centre, yaw, head_y, std::move(boundary), *res, apply_offset, seated);
    }

    // --- CUSTOM / FULL (always standing): a floor fine-tune step, then draw the border, then finish. ---
    std::vector<setup::P2> boundary;
    setup::P2 centre{};
    double fwd_yaw = 0, fwd_head_y = 0;
    std::string phase = "floor";
    while (phase != "finish") {
        if (phase == "floor") {
            // No separate floor step: the floor is the user's HEIGHT (full_eye, the eye height set on the HEIGHT step
            // before the walk) below the head now. Record it and go straight to the boundary. BACK on the boundary
            // re-asks the height.
            // The head the floor hangs from: the one at the stature measurement (raw y + the room fix's vertical = the
            // same room frame head_now() samples in), so the floor is exact for the posture the height was taken in.
            // Without it (an old headset build) the head now, standing after the walk.
            double head_y0 = 0;
            if (full_head_raw_y) {
                head_y0 = *full_head_raw_y + res->align.t[1];
            } else {
                const auto [c0, yaw0, hy0] = head_now();
                (void)c0;
                (void)yaw0;
                head_y0 = gd.upright_head_y().value_or(hy0); // standing upright, not the glance at the moment
            }
            if (auto w = save_floor(head_y0, full_eye); !w) {
                return std::unexpected(w.error());
            }
            std::printf("floor from height: %s m below the %s (head y %s m in the room frame)\n", rf::fixed(full_eye, 2).c_str(),
                        full_head_raw_y ? "head at the measure" : "head now", rf::fixed(head_y0, 3, true).c_str());
            phase = "boundary";
            continue;
        }
        // phase == "boundary"
        auto fl = floor::StoredFloor::load(dir);
        if (!fl) {
            return std::unexpected("no floor: " + fl.error());
        }
        gd.step("boundary");
        gd.say("Play area", "Hold the trigger and draw the edge of your space on the floor, then press SAVE.",
               std::nullopt);
        bool advanced = false;
        while (!advanced) {
            auto a = gd.wait("boundary", 600.0);
            if (!a) {
                return std::unexpected(a.error());
            }
            if (a->kind == "back") {
                // no floor step to go back to: re-ask the HEIGHT, then re-derive the floor from it
                gd.step("height");
                gd.say("Your height",
                       "Stand up straight and look ahead. Set your height with the thumbstick, then press NEXT.",
                       std::nullopt);
                auto ha = wait_for(gd, "height", {"eye", "next"}, 600.0);
                if (!ha) {
                    return std::unexpected(ha.error());
                }
                take_eye(*ha);
                phase = "floor"; // the floor block re-saves from the new height, then returns to the boundary
                break;
            }
            if (a->kind == "repeat") {
                gd.boundary({});
                gd.say("Play area", "Hold the trigger and draw the edge of your space on the floor, then press SAVE.",
                       std::nullopt);
                continue;
            }
            if (a->kind == "path") {
                std::vector<setup::P2> path;
                for (std::size_t i = 0; i + 1 < a->nums.size(); i += 2) {
                    path.push_back({a->nums[i], a->nums[i + 1]});
                }
                // tidy the stroke (clamp to <= 5 m from the centre, drop near-duplicate points, cap the count), then
                // accept it only if the convex hull encloses a usable play area (>= 1.5 m^2).
                const auto [c, yaw, head_y] = head_now();
                const auto prepared = setup::prepare_boundary(path, c);
                auto b = setup::clean_boundary(prepared, setup::MIN_POINT_SPACING_M);
                if (b && setup::zone_area_ok(*b)) {
                    boundary = *b;
                    gd.boundary(boundary);
                    centre = c;        // centre / forward from the live head, no separate forward step
                    fwd_yaw = yaw;
                    fwd_head_y = head_y;
                    phase = "finish";
                    advanced = true;
                    break;
                }
                const std::string why = !b ? b.error()
                                           : ("the area is too small, it needs at least " +
                                              rf::fixed(setup::MIN_ZONE_AREA_M2, 1) + " m^2");
                gd.say("Play area", why + ". Hold the trigger and draw a bigger loop, then press SAVE.", std::nullopt);
                continue;
            }
            gd.say("Play area", "Hold the trigger and draw the edge of your space on the floor, then press SAVE.",
                   std::nullopt);
        }
    }
    return finish(gd, dir, name, smode, label, centre, fwd_yaw, fwd_head_y, std::move(boundary), *res, apply_offset,
                  seated);
}

R<void> cmd_setup_run(setup::SetupMode mode, Args v) {
    auto dir_r = map_dir(v);
    if (!dir_r) {
        return std::unexpected(dir_r.error());
    }
    const std::string dir = *dir_r;
    std::string name = rf::utf8_lossy(rs::file_name(dir));
    if (name.empty()) {
        name = "home";
    }
    auto label_o = opt(v, "--label");
    if (!label_o) {
        return std::unexpected(label_o.error());
    }
    const std::string label = label_o->value_or(name);
    const bool no_hud = flag(v, "--no-hud");
    // SteamVR path: save the setup but do NOT write the Monado world offset (pibridge-roomsetup --vr-standing puts the
    // floor/centre/forward into SteamVR's chaperone instead). Also skips the ">20 m offset" guard of the offset write.
    const bool no_offset = flag(v, "--no-offset");
    // QUICK ROOM SETUP launches with --quick-direct: the headset flow skips the Full/Quick mode menu and goes to quick.
    const bool quick_direct = flag(v, "--quick-direct");
    auto guide_o = opt(v, "--guide");
    if (!guide_o) {
        return std::unexpected(guide_o.error());
    }
    auto eye_o = opt(v, "--eye-height");
    if (!eye_o) {
        return std::unexpected(eye_o.error());
    }
    std::optional<double> eye;
    if (*eye_o) {
        const auto e = rs::parse_f64(**eye_o);
        if (!e || !(*e >= 1.0 && *e <= 2.3)) {
            return std::unexpected(std::string("--eye-height is your eye height standing upright, 1.0-2.3 m"));
        }
        eye = *e;
    }
    if (*guide_o && mode != setup::SetupMode::Fast) {
        return std::unexpected(std::string("--guide works with setup fast"));
    }
    auto map_s = num_f64(v, "--map-seconds", mode == setup::SetupMode::Fast ? 30.0 : 60.0);
    if (!map_s) {
        return std::unexpected(map_s.error());
    }
    if (auto d = done(v); !d) {
        return d;
    }
    const auto feed = anchor::feed_now();
    const auto pid = feed.live_pid();
    if (!pid) {
        return std::unexpected("cannot start the room setup: " + feed.plain());
    }
    if (tag_holds(*pid)) {
        return std::unexpected("the AprilTag placed the world in this session: press Clear offset on the Room page first");
    }
    // The offset lease: the Monado backend's setup writes the world offset at the end (finish), so it must hold it (a
    // user action preempts a background writer). The SteamVR backend's setup never writes the offset during the
    // setup (finish commits the chaperone), so a holder there must not block it.
    if (auto l = take_lease(*pid, anchor::Role::Setup); !l) {
        if (anchor::backend_from_env() == anchor::Backend::Monado) {
            return std::unexpected("cannot start the room setup: " + l.error());
        }
        std::printf("note: could not take the room offset lease (%s); continuing anyway (the SteamVR setup commits the "
                    "chaperone, not the offset)\n",
                    l.error().c_str());
    }
    if (*guide_o) {
        // PiBridge: the in-headset room setup (pibridge-roomsetup --map) shows the steps and answers them
        const std::string gdir = **guide_o;
        std::error_code ec;
        std::filesystem::create_directories(gdir, ec);
        std::filesystem::remove(gdir + "/" + guide::ANSWER_FILE, ec);
        HeadsetGuide hg(dir, *pid, gdir, ::getppid(), eye);
        auto r = run_steps_headset(hg, dir, name, label, *map_s, "Room setup", !no_offset, quick_direct);
        if (r) {
            hg.step("done");
            hg.say("Room setup done",
                   "Play area " + rf::fixed(r->play_area[0], 1) + " x " + rf::fixed(r->play_area[1], 1) +
                       " m. The floor, the centre and forward are saved; they come back at every start.",
                   std::nullopt);
        } else {
            hg.step("failed");
            hg.say("Room setup stopped", r.error(), std::nullopt);
            write_status(status_path(), "failed", name, *pid, "Room setup stopped: " + r.error());
            return std::unexpected(r.error());
        }
        return {};
    }
    if (!no_hud) {
        std::printf("note: no in-headset panel (pibridge-roommap has none; the app's room setup shows the steps in the "
                    "headset): follow the steps here\n");
    }
    if (auto f = feed_ok(*pid); !f) {
        write_status(status_path(), "failed", name, *pid, "Room setup stopped: " + f.error());
        return std::unexpected(f.error());
    }
    RingGuide gd(dir, *pid);
    const std::string title = mode == setup::SetupMode::Fast ? "Fast room setup" : "Room setup";
    auto r = run_steps(gd, mode, dir, name, label, *map_s, title);
    if (r) {
        gd.say("Room setup done",
               "Play area " + rf::fixed(r->play_area[0], 1) + " x " + rf::fixed(r->play_area[1], 1) +
                   " m. The floor, the centre and forward are saved; they come back at every start.",
               std::nullopt);
    } else {
        gd.say("Room setup stopped", r.error(), std::nullopt);
        write_status(status_path(), "failed", name, *pid, "Room setup stopped: " + r.error());
    }
    std::this_thread::sleep_for(std::chrono::seconds(5));
    if (!r) {
        return std::unexpected(r.error());
    }
    return {};
}

R<void> cmd_setup_show(Args v) {
    auto dir = map_dir(v);
    if (!dir) {
        return std::unexpected(dir.error());
    }
    if (auto d = done(v); !d) {
        return d;
    }
    auto st = setup::RoomSetup::load(*dir);
    if (!st) {
        return std::unexpected(st.error());
    }
    std::printf("%s: \"%s\" %s\n", dir->c_str(), st->label.c_str(), st->describe().c_str());
    std::printf("centre (%s, %s) m, forward %s deg in the map, %zu boundary points, head %s m above the floor at setup\n",
                rf::fixed(st->centre[0], 2, true).c_str(), rf::fixed(st->centre[1], 2, true).c_str(),
                rf::fixed(rf::to_degrees(st->yaw), 1).c_str(), st->boundary.size(), rf::fixed(st->head_m, 2).c_str());
    return {};
}

using MapId = std::optional<std::tuple<std::uint64_t, std::int64_t, std::int64_t>>;

MapId map_identity(const std::string& dir) {
    struct stat st {};
    if (::stat(cam::path_join(dir, "map.bin").c_str(), &st) != 0) {
        return std::nullopt;
    }
    return std::tuple<std::uint64_t, std::int64_t, std::int64_t>{static_cast<std::uint64_t>(st.st_size),
                                                                st.st_mtim.tv_sec, st.st_mtim.tv_nsec};
}

std::optional<std::string> auto_must_stop(const std::string& offset, std::uint32_t pid, std::uint32_t me,
                                          const MapId& started, const MapId& now) {
    if (!anchor::holds_lease_as(offset, pid, me)) {
        const auto l = anchor::read_lease(anchor::lease_path_for(offset));
        const char* who = (l && l->role) ? anchor::role_title(*l->role) : "another writer";
        return std::string("Room placement left to ") + who + " in this session.";
    }
    if (started != now) {
        return std::string("The room map was made again in this session: the room setup places it.");
    }
    return std::nullopt;
}

} // namespace

R<std::string> write_stage_bounds(std::uint32_t pid, std::array<double, 2> play_area) {
    const std::string p = stage_bounds_path();
    const std::string tmp = rs::with_extension(p, "tmp");
    const std::string text = "pimax-stage-bounds 1\npid " + std::to_string(pid) + "\nsize " + rf::fixed(play_area[0], 3) +
                             " " + rf::fixed(play_area[1], 3) + "\n";
    if (auto w = cam::write_file(tmp, text); !w) {
        return std::unexpected(w.error().text());
    }
    if (std::rename(tmp.c_str(), p.c_str()) != 0) {
        return std::unexpected(cam::IoError::last_os().text());
    }
    return p;
}

R<std::string> write_stage_file(const std::string& dir, const setup::RoomSetup* room_setup) {
    const auto f = floor::StoredFloor::load(dir);
    const std::string path = anchor::stage_path();
    if (!f) {
        anchor::remove_stage(path); // an earlier room's stage would put this one on a wrong floor
        return std::string();
    }
    anchor::Stage st;
    st.room = rs::file_name(dir);
    st.floor_y = f->y;
    if (room_setup != nullptr) {
        st.centre = room_setup->centre;
        st.yaw = room_setup->yaw;
        if (room_setup->play_area[0] >= 0.3 && room_setup->play_area[1] >= 0.3) {
            st.size = room_setup->play_area;
        }
    }
    if (auto w = anchor::write_stage(path, st); !w) {
        return std::unexpected(w.error().text());
    }
    return path + ": floor y " + rf::fixed(st.floor_y, 3, true) + " m, centre (" + rf::fixed(st.centre[0], 2, true) + ", " +
           rf::fixed(st.centre[1], 2, true) + ") m, forward " + rf::fixed(rf::to_degrees(st.yaw), 1) + " deg" +
           (st.size ? ", play area " + rf::fixed((*st.size)[0], 2) + " x " + rf::fixed((*st.size)[1], 2) + " m"
                    : std::string(", no play area")) +
           (room_setup == nullptr ? " (no room setup: the map's origin and forward)" : "");
}

namespace {

// pibridge-roommap stage show|recenter: the Monado backend's stage file (the floor / centre / forward the pose-shm
// driver applies as STAGE). `recenter`: the live head (the ring, through the session's offset = the room frame) becomes
// the centre and forward, the floor stays; saved into the room's room-setup.toml too, so it holds across sessions
// (Pimax Play's recenter rewrites its chaperone the same way). pibridge-headtrack runs it for the Pimax button / the
// dashboards' Recenter when a stage is in place.
R<void> cmd_stage_show(Args v) {
    if (auto d = done(v); !d) {
        return d;
    }
    const std::string path = anchor::stage_path();
    const auto st = anchor::read_stage(path);
    if (!st) {
        std::printf("%s: no stage (no room placed with a stored floor in this session)\n", path.c_str());
        return {};
    }
    const auto p = anchor::stage_from_room(*st);
    std::printf("%s: room \"%s\": floor y %s m, centre (%s, %s) m, forward %s deg (room frame)%s\n", path.c_str(),
                st->room.c_str(), rf::fixed(st->floor_y, 3, true).c_str(), rf::fixed(st->centre[0], 3, true).c_str(),
                rf::fixed(st->centre[1], 3, true).c_str(), rf::fixed(rf::to_degrees(st->yaw), 1).c_str(),
                st->size ? (", play area " + rf::fixed((*st->size)[0], 2) + " x " + rf::fixed((*st->size)[1], 2) + " m").c_str()
                         : "");
    std::printf("stage_from_room: t (%s %s %s)\n", rf::fixed(p.t[0], 3, true).c_str(), rf::fixed(p.t[1], 3, true).c_str(),
                rf::fixed(p.t[2], 3, true).c_str());
    return {};
}

R<void> cmd_stage_recenter(Args v) {
    const bool dry = flag(v, "--dry-run");
    if (auto d = done(v); !d) {
        return d;
    }
    const std::string path = anchor::stage_path();
    auto st = anchor::read_stage(path);
    if (!st) {
        return std::unexpected("no stage in place (" + path + "): nothing to recenter -- pibridge-headtrack recenters its "
                               "own world until a room is placed");
    }
    const auto ring = anchor::HeadRing::read(anchor::ring_path());
    if (!ring) {
        return std::unexpected("no head ring at " + anchor::ring_path() + ": is pibridge-headtrack running?");
    }
    const auto off = anchor::read_offset(anchor::offset_path());
    if (!off || off->first != ring->pid) {
        return std::unexpected("no room offset for the running tracker (pid " + std::to_string(ring->pid) +
                               "): the stage applies to the room frame only");
    }
    std::optional<g::Pose> head;
    for (auto it = ring->samples.rbegin(); it != ring->samples.rend(); ++it) {
        if (it->valid) {
            head = off->second.compose(it->pose); // the room frame
            break;
        }
    }
    if (!head) {
        return std::unexpected("no valid head pose in the ring");
    }
    anchor::Stage nu = anchor::recentred(*st, *head);
    // the room's setup keeps it across sessions (the boundary stays where the walls are: room frame)
    const std::string dir = cam::path_join(store::base_dir(), nu.room);
    auto setup_saved = setup::RoomSetup::load(dir);
    // PiBridge (2026-12-06): the recenter also puts the floor a fixed height under the headset: 1.60 m standing
    // (Monado's nominal height), 1.30 m seated (the room setup's posture; PIBRIDGE_RECENTER_FLOOR_M /
    // PIBRIDGE_RECENTER_FLOOR_SEATED_M override). The floor from the room setup (the upright head minus the eye height
    // setting) came out about 20 cm low every session.
    const bool standing = !setup_saved || !setup_saved->seated;
    double drop = standing ? 1.60 : 1.30;
    if (const auto e = cam::env_os(standing ? "PIBRIDGE_RECENTER_FLOOR_M" : "PIBRIDGE_RECENTER_FLOOR_SEATED_M");
        e && !e->empty()) {
        const double x = std::atof(e->c_str());
        if (x >= 0.6 && x <= 2.3) {
            drop = x;
        }
    }
    const double old_floor = nu.floor_y;
    nu.floor_y = head->t[1] - drop;
    std::printf("recenter: head at (%s, %s) m facing %s deg in the room frame -> the stage's centre and forward; floor y "
                "%s m %s\n",
                rf::fixed(nu.centre[0], 3, true).c_str(), rf::fixed(nu.centre[1], 3, true).c_str(),
                rf::fixed(rf::to_degrees(nu.yaw), 1).c_str(), rf::fixed(nu.floor_y, 3, true).c_str(),
                ("(" + rf::fixed(drop, 2) + " m under the headset, " + (standing ? "standing" : "seated") + "; was " +
                 rf::fixed(old_floor, 3, true) + ")")
                    .c_str());
    anchor::Stage out = nu;
    if (setup_saved) {
        setup_saved->centre = nu.centre;
        setup_saved->yaw = nu.yaw;
        if (!setup_saved->boundary.empty()) {
            const auto pa = setup::play_area(setup_saved->boundary_setup());
            if (pa[0] >= 0.3 && pa[1] >= 0.3) {
                setup_saved->play_area = pa;
            }
        }
        setup_saved->when = unix_now();
        out.size = setup_saved->play_area[0] >= 0.3 && setup_saved->play_area[1] >= 0.3
                       ? std::optional<std::array<double, 2>>(setup_saved->play_area)
                       : std::nullopt;
    }
    if (dry) {
        std::printf("dry run: nothing written\n");
        return {};
    }
    if (auto w = anchor::write_stage(path, out); !w) {
        return std::unexpected("cannot write the stage: " + w.error().text());
    }
    std::printf("wrote %s\n", path.c_str());
    {
        // the floor for the next sessions too (the stage is rebuilt from floor.toml when the room is placed)
        floor::StoredFloor f;
        f.y = nu.floor_y;
        f.source = floor::FloorSource::Standing;
        f.head_above_m = drop;
        f.confidence = 0.9;
        f.sigma_m = 0.02;
        f.when = unix_now();
        if (auto w = f.save(dir); !w) {
            std::fprintf(stderr, "the floor could not be saved (%s): it holds for this session only\n", w.error().c_str());
        } else {
            std::printf("saved %s/floor.toml: floor y %s m\n", dir.c_str(), rf::fixed(f.y, 4, true).c_str());
        }
    }
    if (setup_saved) {
        if (auto w = setup_saved->save(dir); !w) {
            std::fprintf(stderr, "the room setup could not be saved (%s): the recenter holds for this session only\n",
                         w.error().c_str());
        } else {
            std::printf("saved %s/%s: %s\n", dir.c_str(), setup::FILE, setup_saved->describe().c_str());
        }
    } else {
        std::printf("room \"%s\" has no room setup: the recenter holds for this session\n", nu.room.c_str());
    }
    return {};
}

} // namespace

R<void> cmd_stage(Args v) {
    if (v.empty()) {
        return std::unexpected("pibridge-roommap stage show|recenter [--dry-run]");
    }
    const std::string sub = v[0];
    v.erase(v.begin());
    if (sub == "show") {
        return cmd_stage_show(v);
    }
    if (sub == "recenter") {
        return cmd_stage_recenter(v);
    }
    return std::unexpected("pibridge-roommap stage: unknown subcommand " + rf::debug_str(sub) + " (show, recenter)");
}

R<void> cmd_setup(Args v) {
    if (v.empty()) {
        return std::unexpected(std::string("setup needs fast, full or show:\n") + SETUP_HELP);
    }
    const std::string x = v[0];
    v.erase(v.begin());
    if (x == "fast") {
        return cmd_setup_run(setup::SetupMode::Fast, std::move(v));
    }
    if (x == "full") {
        return cmd_setup_run(setup::SetupMode::Full, std::move(v));
    }
    if (x == "show") {
        return cmd_setup_show(std::move(v));
    }
    return std::unexpected("unknown setup command " + rf::debug_str(x) + "\n" + SETUP_HELP);
}

// auto --follow S: after the room is in place, recognise it again every S seconds and correct the tracker's drift (an
// odometry without a map, Basalt): only the offset, marked `drift 1` (the tracker glides to it, keeps the user's recenter
// and applies its vertical); SteamVR's chaperone and the bounds stay as the start set them. A fix is taken when it is
// sure (sigma <= 1 cm / 0.5 deg, rms <= 1.5 deg); a jump (> 25 cm or 5 deg from the offset in use) only when the next
// fix agrees with it.
//
// auto --confirm S (PiBridge 2026-11-21, the app's default for Basalt in place of --follow): the same machinery once.
// The start fix is taken within seconds of the engine's start, when Basalt has not settled (live 21:12: the fix at
// 2.5 s stood 15 cm / 4.3 deg from the one 16 s later), so S seconds after the room is in place the room is recognised
// once more and the offset rewritten (as a drift correction: glides, keeps the user's recenter) when it differs by
// over 3 cm or 1 deg; then the tool is done. The periodic follow applied every fix's 1-3 cm / 0.3-1 deg scatter as a
// correction (19 glides in a 4 min session), which is what the user saw as the world moving.
R<void> follow_room(const std::string& dir, const std::string& name, std::uint32_t pid, double every_s, const MapId& map_id,
                    bool once) {
    const char* what = once ? "confirm" : "follow";
    if (const char* e = std::getenv("PIBRIDGE_ROOM_FOLLOW"); e != nullptr && std::string_view(e) == "0") {
        std::printf("%s: off (PIBRIDGE_ROOM_FOLLOW=0)\n", what);
        return {};
    }
    // (since 2026-12-06 the offset is room_from_slam on both backends -- the Monado backend's room setup lives in the
    // stage file -- so the follow writes the same thing on either)
    auto first = store::RelocResult::load(cam::path_join(dir, "last-reloc.toml"));
    if (!first) {
        std::printf("follow: no first fix to follow from (%s): off\n", first.error().c_str());
        return {};
    }
    // the SteamVR offset has y = 0 (the chaperone carries the floor): the drift is the change of y since this fix
    const double base_y = first->align.t[1];
    Alignment written = first->align;
    written.t[1] = 0.0;
    std::optional<Alignment> pending;
    const std::string tmp = cam::path_join(anchor::runtime_dir(), "pibridge-roommap-follow.toml");
    // PiBridge (2026-11-20): many short recognitions, filtered. One fix is good to about +-2 cm while the tracker drifts
    // about 0.5 mm/s, so each fix moves a filtered offset by 1 - exp(-dt / tau) of its difference and the filtered
    // offset is written in small steps (the session glides them in while the head moves).
    // PIBRIDGE_ROOM_FOLLOW_TAU=0: every fix written as it is, every_s apart (the earlier behaviour).
    const auto env_num = [](const char* n, double d) {
        const char* e = std::getenv(n);
        return e != nullptr && *e != 0 ? std::atof(e) : d;
    };
    // default 0 (2026-11-20 live: one fix moves with where the head stands by centimetres; following them every few
    // seconds dragged the world after the user's lean with a delay)
    const double tau = env_num("PIBRIDGE_ROOM_FOLLOW_TAU", 0.0);
    const double win_s = env_num("PIBRIDGE_ROOM_FOLLOW_WIN", tau > 0.0 ? 3.0 : 6.0);
    const double gap_s = tau > 0.0 ? env_num("PIBRIDGE_ROOM_FOLLOW_GAP", 1.0) : every_s;
    const std::string win_arg = rf::fixed(win_s, 1);
    Alignment filt = written;
    auto last_fix = std::chrono::steady_clock::now();
    if (once) {
        std::printf("confirm: recognising the room once more %s s after the start fix (%s s of frames); the offset is "
                    "rewritten when it differs by over 3 cm or 1 deg\n",
                    rf::fixed(gap_s, 0).c_str(), win_arg.c_str());
    } else {
        std::printf("follow: recognising the room every %s s (%s s of frames) to correct the tracker's drift%s\n",
                    rf::fixed(gap_s + win_s, 0).c_str(), win_arg.c_str(),
                    tau > 0.0 ? (", filtered (tau " + rf::fixed(tau, 0) + " s)").c_str() : "");
    }
    std::fflush(stdout);
    std::size_t applied = 0, unsure = 0, missed = 0, attempts = 0;
    for (;;) {
        if (once && attempts >= 4) {
            std::printf("confirm: no sure fix in %zu attempts: the start fix stays\n", attempts);
            return {};
        }
        attempts++;
        for (double w = 0; w < gap_s; w += 1.0) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            if (!alive(pid) || ring_owner() != pid) {
                std::printf("follow: the session ended (%zu corrections, %zu unsure, %zu not recognised)\n", applied,
                            unsure, missed);
                return {};
            }
        }
        if (const auto why = auto_must_stop(anchor::offset_path(), pid, rs::process_id(), map_id, map_identity(dir))) {
            std::printf("follow: stopped: %s\n", why->c_str());
            return {};
        }
        const auto r = cmd_relocalize(s({"--source", "broker", "--seconds", win_arg.c_str(), "--name", name.c_str(),
                                         "--result", tmp.c_str()}));
        if (!r) {
            missed++;
            continue;
        }
        auto res = store::RelocResult::load(tmp);
        if (!res) {
            missed++;
            continue;
        }
        if (res->pid != 0 && res->pid != pid) {
            std::printf("follow: the fix is for another session: stopped\n");
            return {};
        }
        if (res->sigma_m > 0.01 || res->sigma_deg > 0.5 || res->rms_deg > 1.5) {
            unsure++;
            std::printf("follow: fix not sure enough (sigma %s mm / %s deg, rms %s deg): skipped\n",
                        rf::fixed(res->sigma_m * 1e3, 1).c_str(), rf::fixed(res->sigma_deg, 2).c_str(),
                        rf::fixed(res->rms_deg, 2).c_str());
            continue;
        }
        Alignment al = res->align;
        al.t[1] -= base_y;
        const Alignment ref = tau > 0.0 ? filt : written;
        bool jump = false;
        if (!al.close(ref, 0.25, 5.0)) {
            if (!(pending && al.close(*pending, 0.05, 1.0))) {
                pending = al;
                std::printf("%s: a jump from the offset in use (%s): waiting for the next fix to agree\n", what,
                            fmt_align(al).c_str());
                continue;
            }
            jump = true; // confirmed: the tracker jumped, the filter starts over from here
        }
        pending.reset();
        const auto now = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now - last_fix).count();
        last_fix = now;
        if (tau > 0.0) {
            if (jump) {
                filt = al;
            } else {
                const double k = 1.0 - std::exp(-dt / tau);
                for (int i = 0; i < 3; i++) {
                    filt.t[i] += k * (al.t[i] - filt.t[i]);
                }
                filt.yaw = align::wrap(filt.yaw + k * align::wrap(al.yaw - filt.yaw));
            }
            al = filt;
        }
        if (once && al.close(written, 0.03, 1.0)) {
            std::printf("confirm: the start fix holds (%s mm / %s deg off): done\n",
                        rf::fixed(g::norm(g::sub(al.t, written.t)) * 1e3, 0).c_str(),
                        rf::fixed(rf::to_degrees(std::abs(align::wrap(al.yaw - written.yaw))), 2).c_str());
            return {};
        }
        if (!once && al.close(written, tau > 0.0 ? 0.001 : 0.003, tau > 0.0 ? 0.02 : 0.05)) {
            continue; // no drift worth a write
        }
        if (auto l = take_lease(pid, anchor::Role::Auto); !l) {
            std::printf("follow: stopped: %s\n", l.error().c_str());
            return {};
        }
        auto p = store::write_offset_drift(al, pid);
        if (!p) {
            std::printf("follow: cannot write the offset: %s\n", p.error().text().c_str());
            continue;
        }
        const double dm = g::norm(g::sub(al.t, written.t));
        const double dd = rf::to_degrees(std::abs(align::wrap(al.yaw - written.yaw)));
        applied++;
        std::printf("%s: %s by %s mm / %s deg (offset %s)\n", what, once ? "start fix corrected" : "drift corrected",
                    rf::fixed(dm * 1e3, 0).c_str(), rf::fixed(dd, 2).c_str(), fmt_align(al).c_str());
        std::fflush(stdout);
        written = al;
        if (once) {
            return {};
        }
    }
}

// PiBridge (2026-12-05) auto --track and the gated --confirm (docs/research/head-yaw-correction.md C, the estimator in
// drift_estimator.h): the room is observed continuously at ~6 Hz (every `every`-th tracking frame of the broker, ~0.3
// of a core), every ~5 s all frames of the last 4 s are fitted jointly (align::joint_fit; the 1-s first_fix of the
// retired follow scattered twice as much and 7.5 % of its fixes were over 2 deg off) and the fit goes through the
// estimator's gates; only a filtered, agreed change of the drift is written, as `drift 1` (+ `snap 1` for a confirmed
// jump), which pibridge-headtrack applies about the head while the user turns. `once` (--confirm S): wait S seconds,
// then run until the first accepted consensus (at most `once_max_s`) and stop. `dry`: decide and log, write nothing.
R<void> track_room(const std::string& dir, const std::string& name, std::uint32_t pid, const MapId& map_id, bool once,
                   double delay_s, bool dry, std::size_t every) {
    const char* what = once ? "confirm" : "track";
    if (const char* e = std::getenv("PIBRIDGE_ROOM_FOLLOW"); e != nullptr && std::string_view(e) == "0") {
        std::printf("%s: off (PIBRIDGE_ROOM_FOLLOW=0)\n", what);
        return {};
    }
    auto first = store::RelocResult::load(cam::path_join(dir, "last-reloc.toml"));
    if (!first) {
        std::printf("%s: no start fix to correct from (%s): off\n", what, first.error().c_str());
        return {};
    }
    // On both backends the offset is room_from_slam alone (the Monado backend's floor / centre / forward live in the
    // stage file since 2026-12-06): a correction is written as the corrected alignment itself, nothing composed. Only
    // check that the start fix is in place for this session, and keep its VERTICAL: the correction is yaw + horizontal
    // only. A room fix's y scatters by +-0.1-0.2 m with where the head stands, and nothing downstream owns the floor
    // except the start fix's own y (SteamVR: the chaperone; Monado: the stage) -- a confirm that rewrote y moved the
    // player up/down by that scatter mid-session (live 2026-12-06 03:59: the confirm dropped the floor 0.22 m, felt as
    // "the floor is too low"). So the vertical never changes after the start fix.
    double base_y = 0.0;
    if (pibridge::anchor::backend_from_env() == pibridge::anchor::Backend::Monado) {
        const auto written = anchor::read_offset(anchor::offset_path());
        if (!written || written->first != pid) {
            std::printf("%s: the start offset is not in place for pid %u: off\n", what, pid);
            return {};
        }
        base_y = written->second.t[1];
    }
    const Alignment app_from_room; // identity: kept as a name for what the correction is composed with
    Args rig_args;
    auto rr = rig(rig_args);
    if (!rr) {
        return std::unexpected(rr.error());
    }
    const stereo::Rig& rg = rr->second;
    auto mm = map::RoomMap::load(dir);
    if (!mm) {
        return std::unexpected(mm.error());
    }
    const map::RoomMap& m = *mm;
    const auto bfc = rg.body_from_cams();
    const align::JointParams jp;
    const align::ObserveParams op;
    const orb::OrbParams orb;
    const auto env_num = [](const char* n, double d) {
        const char* e = std::getenv(n);
        return e != nullptr && *e != 0 ? std::atof(e) : d;
    };
    const double window_s = env_num("PIBRIDGE_ROOM_TRACK_WINDOW", 4.0);
    const double fit_every_s = env_num("PIBRIDGE_ROOM_TRACK_EVERY", 5.0);
    const double once_max_s = env_num("PIBRIDGE_ROOM_CONFIRM_MAX", 45.0);
    const double still_m = 0.003, still_deg = 0.2, still_s = 0.5; // the gyro hold's regime: no ring motion over 0.5 s
    const double late_s = 0.3;                                   // a frame older than this is skipped (CPU starved)
    const std::int64_t t_start_ns = static_cast<std::int64_t>(rs::monotonic_ns());
    const auto secs_of = [&](std::int64_t ns) { return static_cast<double>(ns - t_start_ns) * 1e-9; };
    drift::Params ep;
    // the SteamVR backend's chaperone carries the floor (y = 0 written); the Monado backend's floor is the room map's
    ep.floor_from_chaperone = anchor::backend_from_env() != anchor::Backend::Monado;
    drift::Estimator est(rf::to_degrees(first->align.yaw), first->align.t, 0.0, ep);
    std::printf("%s: room \"%s\", start offset yaw %s deg t (%s %s %s) m; observing every %zu-th frame, a %s s fit every "
                "%s s; gates: >= %zu frames, >= %zu inliers, rms <= %s deg, spread <= %s deg / %s mm; consensus %zu of %zu "
                "within %s deg; plausible within %s deg + %s deg/min%s%s\n",
                what, name.c_str(), rf::fixed(rf::to_degrees(first->align.yaw), 2).c_str(), rf::fixed(first->align.t[0], 3).c_str(),
                rf::fixed(first->align.t[1], 3).c_str(), rf::fixed(first->align.t[2], 3).c_str(), every,
                rf::fixed(window_s, 0).c_str(), rf::fixed(fit_every_s, 0).c_str(), est.params().min_frames,
                est.params().min_inliers, rf::fixed(est.params().max_rms_deg, 1).c_str(),
                rf::fixed(est.params().max_spread_deg, 1).c_str(), rf::fixed(est.params().max_spread_m * 1e3, 0).c_str(),
                est.params().consensus_min, est.params().buffer, rf::fixed(est.params().agree_deg, 1).c_str(),
                rf::fixed(est.params().plaus_floor_deg, 1).c_str(), rf::fixed(est.params().plaus_rate_deg_min, 0).c_str(),
                once ? (", once (after " + rf::fixed(delay_s, 0) + " s, at most " + rf::fixed(once_max_s, 0) + " s)").c_str()
                     : "",
                dry ? "; DRY RUN: nothing is written" : "");
    std::fflush(stdout);
    const auto session_over = [&] { return !alive(pid) || ring_owner() != pid; };
    for (double w = 0; w < delay_s; w += 1.0) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        if (session_over()) {
            std::printf("%s: the session ended\n", what);
            return {};
        }
    }
    struct Sample {
        std::int64_t ts_ns;
        g::Pose pose;
    };
    std::deque<Sample> samples;          // the observed frames' ring poses (window + still_s)
    std::deque<align::FrameObs> obs;     // the frames that matched the map, within the window
    std::int64_t last_fit_ns = 0, last_check_ns = 0, last_obs_ns = 0, last_loss_ns = 0, last_still_ns = 0;
    std::size_t n = 0, observed = 0, matched = 0, skipped = 0, fits = 0, gated = 0, accepted = 0, written = 0;
    std::optional<std::string> stopped;
    bool ended = false, done = false;
    const std::string ring_path = anchor::ring_path();
    const auto cb = [&](live::LiveFrame& f) {
        const std::int64_t now_ns = static_cast<std::int64_t>(rs::monotonic_ns());
        if (now_ns - last_check_ns > 1'000'000'000) {
            last_check_ns = now_ns;
            if (session_over()) {
                ended = true;
                return false;
            }
            if (const auto why = auto_must_stop(anchor::offset_path(), pid, rs::process_id(), map_id, map_identity(dir))) {
                stopped = why;
                return false;
            }
            if (once && secs_of(now_ns) > delay_s + once_max_s) {
                return false;
            }
        }
        if (n++ % every != 0) {
            return true;
        }
        if (static_cast<double>(now_ns - f.ts_ns) * 1e-9 > late_s) {
            skipped++; // behind (the game has the cores): a late fit is harmless, a starved compositor is not
            return true;
        }
        // losses: a ring sample without a position (3DoF); the ring holds ~0.4 s, the observer comes every ~0.16 s
        if (const auto ring = anchor::HeadRing::read(ring_path)) {
            std::int64_t loss_ns = 0;
            for (const auto& smp : ring->samples) {
                if (!smp.valid && smp.ts_ns != 0) {
                    loss_ns = std::max(loss_ns, static_cast<std::int64_t>(smp.ts_ns));
                }
            }
            if (loss_ns > last_loss_ns) {
                if (last_loss_ns == 0 || loss_ns - last_loss_ns > 2'000'000'000) {
                    std::printf("%s: t=%s s tracker loss seen in the ring: buffer cleared, gate widened for %s s\n", what,
                                rf::fixed(secs_of(loss_ns), 1).c_str(), rf::fixed(est.params().post_loss_s, 0).c_str());
                }
                last_loss_ns = loss_ns;
                est.loss(secs_of(loss_ns));
                obs.clear();
            }
        }
        observed++;
        last_obs_ns = f.ts_ns;
        // still (the gyro hold's regime): no ring motion against the sample still_s earlier
        for (const Sample& s0 : samples) {
            if (f.ts_ns - s0.ts_ns >= rs::to_i64(still_s * 1e9) && f.ts_ns - s0.ts_ns < rs::to_i64(2 * still_s * 1e9)) {
                const auto [dm, dd] = anchor::pose_error(s0.pose, f.slam_from_body);
                if (dm < still_m && dd < still_deg) {
                    last_still_ns = f.ts_ns;
                }
                break;
            }
        }
        samples.push_back({f.ts_ns, f.slam_from_body});
        const std::int64_t keep_ns = rs::to_i64((window_s + 2 * still_s) * 1e9);
        while (!samples.empty() && f.ts_ns - samples.front().ts_ns > keep_ns) {
            samples.pop_front();
        }
        const auto feats = pipeline::frame_features(rg, f.imgs[0], f.imgs[1], orb);
        if (auto o = align::observe(m, rg, feats, f.ts_ns, f.slam_from_body, op)) {
            matched++;
            obs.push_back(std::move(*o));
        }
        const std::int64_t win_ns = rs::to_i64(window_s * 1e9);
        while (!obs.empty() && f.ts_ns - obs.front().ts_ns > win_ns) {
            obs.pop_front();
        }
        if (f.ts_ns - last_fit_ns < rs::to_i64(fit_every_s * 1e9) || samples.size() < 2 ||
            f.ts_ns - samples.front().ts_ns < win_ns) {
            return true;
        }
        last_fit_ns = f.ts_ns;
        fits++;
        const std::int64_t centre_ns = f.ts_ns - win_ns / 2, win_from_ns = f.ts_ns - win_ns;
        drift::Fit fit;
        fit.t_s = secs_of(centre_ns);
        fit.loss = last_loss_ns >= win_from_ns;
        fit.still = last_still_ns >= win_from_ns;
        const Sample* nearest = &samples.front();
        for (const Sample& s0 : samples) {
            if (std::llabs(s0.ts_ns - centre_ns) < std::llabs(nearest->ts_ns - centre_ns)) {
                nearest = &s0;
            }
        }
        fit.head = nearest->pose.t;
        std::vector<const align::FrameObs*> refs;
        for (const auto& o : obs) {
            refs.push_back(&o);
        }
        fit.frames = refs.size();
        std::optional<align::JointFit> jf;
        if (refs.size() >= est.params().min_frames) {
            jf = align::joint_fit(refs, bfc, jp);
        }
        if (jf) {
            fit.yaw_deg = rf::to_degrees(jf->align.yaw);
            fit.t = jf->align.t;
            fit.frames = jf->frames;
            fit.inliers = jf->inliers;
            fit.rms_deg = jf->rms_deg;
            fit.spread_deg = jf->hyp_rms_deg;
            fit.spread_m = jf->hyp_rms_m;
        }
        const drift::Decision d = est.fit(fit);
        // one line per fit, the window times as `relocalize --rec` prints its window fits, then the decision
        if (jf) {
            std::printf("%s: %s-%s s  %s  %3zu frames %5zu inl  rms %s deg  spread %s mm / %s deg | drift %+.2f deg, head %s "
                        "mm, dy %+.0f mm | %s%s\n",
                        what, rf::fixed(secs_of(win_from_ns), 1).c_str(), rf::fixed(secs_of(f.ts_ns), 1).c_str(),
                        fmt_align(jf->align).c_str(), jf->frames, jf->inliers, rf::fixed(jf->rms_deg, 2).c_str(),
                        rf::fixed(jf->hyp_rms_m * 1e3, 0).c_str(), rf::fixed(jf->hyp_rms_deg, 2).c_str(), d.resid_yaw_deg,
                        rf::fixed(d.head_err_m * 1e3, 0).c_str(), d.resid_y_m * 1e3,
                        d.verdict == drift::Verdict::Gated          ? "gated: "
                        : d.verdict == drift::Verdict::Buffered     ? "buffered: "
                        : d.verdict == drift::Verdict::NoConsensus  ? "no consensus: "
                        : d.verdict == drift::Verdict::Implausible  ? "implausible: "
                                                                    : "accepted: ",
                        d.why.c_str());
        } else {
            std::printf("%s: %s-%s s  %zu matching frames of %zu observed (need %zu): no fit%s\n", what,
                        rf::fixed(secs_of(win_from_ns), 1).c_str(), rf::fixed(secs_of(f.ts_ns), 1).c_str(), refs.size(),
                        observed, est.params().min_frames, fit.loss ? " (loss in the window)" : fit.still ? " (still)" : "");
        }
        std::fflush(stdout);
        if (d.verdict == drift::Verdict::Gated) {
            gated++;
        }
        if (d.verdict != drift::Verdict::Accepted && d.verdict != drift::Verdict::Jump) {
            return true;
        }
        accepted++;
        if (d.write) {
            Alignment al = store::compose(app_from_room, Alignment{rf::to_radians(d.offset_yaw_deg), d.offset_t});
            al.t[1] = base_y; // the start fix owns the vertical; the correction is yaw + horizontal only
            if (dry) {
                std::printf("%s: would write offset %s%s (dry run)\n", what, fmt_align(al).c_str(), d.snap ? " snap" : "");
            } else if (auto l = take_lease(pid, anchor::Role::Auto); !l) {
                stopped = l.error();
                return false;
            } else if (auto w = anchor::write_offset_drift(anchor::offset_path(), pid, al.pose(), d.snap); !w) {
                std::printf("%s: cannot write the offset: %s\n", what, w.error().text().c_str());
            } else {
                written++;
                std::printf("%s: offset written: %s (drift %+.2f deg, change %+.2f deg / %s mm%s)\n", what,
                            fmt_align(al).c_str(), est.target().yaw_deg, d.dyaw_deg, rf::fixed(d.dpos_m * 1e3, 0).c_str(),
                            d.snap ? ", snap: placed at once" : ", applied while the head moves");
            }
        } else if (once) {
            std::printf("confirm: the start fix holds (%s deg / %s mm off)\n", rf::fixed(std::fabs(d.dyaw_deg), 2).c_str(),
                        rf::fixed(d.dpos_m * 1e3, 0).c_str());
        }
        std::fflush(stdout);
        if (once) {
            done = true;
            return false;
        }
        return true;
    };
    for (;;) {
        const auto st = live::capture("broker", once ? once_max_s + 5.0 : 1e9, cb);
        const auto summary = [&] {
            std::printf("%s: %zu frames observed (%zu skipped as late), %zu matched, %zu fits (%zu gated), %zu accepted, "
                        "%zu offsets written, %zu confirmed jumps\n",
                        what, observed, skipped, matched, fits, gated, accepted, written, est.jumps());
        };
        if (!st) {
            if (session_over()) {
                summary();
                return {};
            }
            std::printf("%s: capture: %s; retrying\n", what, st.error().c_str());
            std::this_thread::sleep_for(std::chrono::seconds(2));
            continue;
        }
        if (st->frames > 0 && st->posed == 0) {
            std::printf("%s: %s\n", what, no_poses_text("nothing written").c_str());
        }
        if (stopped) {
            std::printf("%s: stopped: %s\n", what, stopped->c_str());
        } else if (ended) {
            std::printf("%s: the session ended\n", what);
        } else if (once && !done) {
            std::printf("confirm: no agreed correction within %s s: the start fix stays\n", rf::fixed(once_max_s, 0).c_str());
        }
        summary();
        return {};
    }
}

R<void> cmd_auto(Args v) {
    auto dir_r = map_dir(v);
    if (!dir_r) {
        return std::unexpected(dir_r.error());
    }
    const std::string dir = *dir_r;
    auto wait = num_f64(v, "--wait", 120.0);
    if (!wait) {
        return std::unexpected(wait.error());
    }
    auto st_o = opt(v, "--status");
    if (!st_o) {
        return std::unexpected(st_o.error());
    }
    const std::string status = st_o->value_or(status_path());
    auto follow = num_f64(v, "--follow", 0.0);
    if (!follow) {
        return std::unexpected(follow.error());
    }
    auto confirm = num_f64(v, "--confirm", 0.0);
    if (!confirm) {
        return std::unexpected(confirm.error());
    }
    // PiBridge (2026-12-05): --track = the continuous drift estimator (docs/pibridge-roommap.md), --dry-run its
    // decisions without a write, --track-every N observe every N-th tracking frame (default 4: ~6 Hz)
    const bool track = flag(v, "--track");
    const bool dry = flag(v, "--dry-run");
    auto track_every = num_usize(v, "--track-every", 4);
    if (!track_every) {
        return std::unexpected(track_every.error());
    }
    if (auto d = done(v); !d) {
        return d;
    }
    const std::string name = rf::utf8_lossy(rs::file_name(dir));
    if (!cam::path_exists(cam::path_join(dir, "map.bin"))) {
        write_status(status, "off", name, 0, "No room \"" + name + "\" saved yet: run Fast setup on the Room page.");
        return {};
    }
    const auto t0 = Clock::now();
    std::uint32_t pid = 0;
    for (;;) {
        if (const auto p = ring_pid()) {
            pid = *p;
            break;
        }
        if (secs(t0) > *wait) {
            write_status(status, "failed", name, 0, "Room not put in place: Monado runs without the room anchor hook or 6DoF.");
            return {};
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    if (tag_holds(pid)) {
        write_status(status, "skipped", name, pid, "The AprilTag placed the world in this session: the room map leaves it alone.");
        return {};
    }
    if (auto l = take_lease(pid, anchor::Role::Auto); !l) {
        write_status(status, "skipped", name, pid, "Room left as it is: " + l.error() + ".");
        return {};
    }
    const MapId map_id = map_identity(dir);
    write_status(status, "searching", name, pid, "Looking for the room \"" + name + "\": look around for a few seconds.");
    int tries = 0;
    for (;;) {
        if (!alive(pid) || ring_owner() != pid) {
            write_status(status, "off", name, pid, "The session ended before the room was recognised.");
            return {};
        }
        if (const auto why = auto_must_stop(anchor::offset_path(), pid, rs::process_id(), map_id, map_identity(dir))) {
            write_status(status, "skipped", name, pid, *why);
            return {};
        }
        tries++;
        const auto r = cmd_relocalize(s({"--source", "broker", "--seconds", "15", "--name", name.c_str(), "--apply"}));
        if (r) {
            std::string extra;
            if (auto st = setup::RoomSetup::load(dir)) {
                extra = " (floor, centre and forward; " + st->describe() + ")";
            } else {
                extra = " (floor only: no room setup yet, run Fast setup for the play area and forward)";
            }
            write_status(status, "ok", name, pid,
                         "Room \"" + name + "\" in place after " + rf::fixed(secs(t0), 0) + " s" + extra + ".");
            if (track) {
                return track_room(dir, name, pid, map_id, false, 0.0, dry, std::max<std::size_t>(*track_every, 1));
            }
            if (*follow > 0.0) {
                return follow_room(dir, name, pid, *follow, map_id, false);
            }
            if (*confirm > 0.0) {
                // PIBRIDGE_ROOM_CONFIRM=old: the single 1-s fix rewritten at once (what the app's --confirm 12 did
                // until 2026-12-05: 72 mm / 0.97 deg glided about the origin while the user turned at 44 deg/s)
                const char* e = std::getenv("PIBRIDGE_ROOM_CONFIRM");
                if (e != nullptr && std::string_view(e) == "old") {
                    return follow_room(dir, name, pid, *confirm, map_id, true);
                }
                return track_room(dir, name, pid, map_id, true, *confirm, dry, std::max<std::size_t>(*track_every, 1));
            }
            return {};
        }
        std::printf("try %d: %s\n", tries, r.error().c_str());
        if (secs(t0) > *wait) {
            write_status(status, "failed", name, pid,
                         "Room \"" + name +
                             "\" not recognised: the world starts where the headset is. Look around the room and press "
                             "Recognise room, or run Fast setup again (lights, furniture moved?).");
            return {};
        }
        write_status(status, "searching", name, pid,
                     "Still looking for the room \"" + name + "\" (try " + std::to_string(tries) + "): look around slowly.");
        std::this_thread::sleep_for(std::chrono::seconds(3));
    }
}

} // namespace pibridge::roommap::cli
