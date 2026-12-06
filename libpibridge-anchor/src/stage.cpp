// SPDX-License-Identifier: MIT
#include "pibridge/anchor/stage.h"

#include "pibridge/anchor/rustx.h"
#include "pibridge/anchor/world.h"
#include "pibridge/cam/rustfmt.h"
#include "pibridge/cam/slam.h"

#include <cmath>
#include <cstdio>

namespace pibridge::anchor {

namespace g = cam::geom;
namespace rf = cam::rfmt;
namespace sl = cam::slam;

std::string stage_path() {
    if (auto v = cam::env_os("PIBRIDGE_STAGE_FILE"); v && !v->empty()) {
        return *v;
    }
    if (const auto b = backend_from_env()) {
        return cam::path_join(backend_runtime_dir(*b), "stage");
    }
    return cam::path_join(runtime_dir(), "pibridge-stage");
}

std::string stage_text(const Stage& s) {
    std::string room = s.room;
    for (auto& c : room) {
        if (c == '\n' || c == '\r') {
            c = ' ';
        }
    }
    std::string t = "pibridge-stage 1\nroom " + room + "\nfloor " + rf::fixed(s.floor_y, 4) + "\ncentre " +
                    rf::fixed(s.centre[0], 4) + " " + rf::fixed(s.centre[1], 4) + "\nyaw " +
                    rf::fixed(rf::to_degrees(s.yaw), 3) + "\n";
    if (s.size) {
        t += "size " + rf::fixed((*s.size)[0], 3) + " " + rf::fixed((*s.size)[1], 3) + "\n";
    }
    return t;
}

std::optional<Stage> parse_stage(std::string_view text) {
    const auto l = rs::lines(text);
    if (l.empty() || rf::trim(l[0]) != "pibridge-stage 1") {
        return std::nullopt;
    }
    Stage s;
    bool floor = false, centre = false, yaw = false;
    auto nums = [](std::string_view v, std::size_t n, double* out) {
        std::size_t k = 0;
        for (auto w : rf::split_whitespace(v)) {
            double x = 0;
            if (k >= n || !rf::parse_f64(w, x) || !std::isfinite(x)) {
                return false;
            }
            out[k++] = x;
        }
        return k == n;
    };
    for (std::size_t i = 1; i < l.size(); i++) {
        const std::string_view line = rf::trim(l[i]);
        if (line.starts_with("room ")) {
            s.room = std::string(rf::trim(line.substr(5)));
        } else if (line.starts_with("floor ")) {
            floor = nums(line.substr(6), 1, &s.floor_y);
        } else if (line.starts_with("centre ")) {
            centre = nums(line.substr(7), 2, s.centre.data());
        } else if (line.starts_with("yaw ")) {
            double d = 0;
            yaw = nums(line.substr(4), 1, &d);
            s.yaw = rf::to_radians(d);
        } else if (line.starts_with("size ")) {
            std::array<double, 2> v{};
            if (nums(line.substr(5), 2, v.data()) && v[0] > 0 && v[1] > 0) {
                s.size = v;
            }
        }
    }
    if (!floor || !centre || !yaw) {
        return std::nullopt;
    }
    return s;
}

std::optional<Stage> read_stage(const std::string& path) {
    auto t = cam::read_to_string(path);
    if (!t) {
        return std::nullopt;
    }
    return parse_stage(*t);
}

cam::Result<void> write_stage(const std::string& path, const Stage& s) {
    const std::string tmp = path + ".tmp";
    if (auto w = cam::write_file(tmp, stage_text(s)); !w) {
        return w;
    }
    if (std::rename(tmp.c_str(), path.c_str()) != 0) {
        const auto e = cam::IoError::last_os();
        std::remove(tmp.c_str());
        return cam::fail(e);
    }
    return {};
}

void remove_stage(const std::string& path) {
    std::remove(path.c_str());
}

g::Pose stage_from_room(const Stage& s) {
    // room_from_stage: p_room = R_y(yaw) p_stage + (cx, floor, cz); this is its inverse
    const g::Mat3 r = sl::mat_of(sl::qyaw(-s.yaw));
    const g::Vec3 c{s.centre[0], s.floor_y, s.centre[1]};
    return g::Pose{r, g::mat_vec(r, g::Vec3{-c[0], -c[1], -c[2]})};
}

Stage recentred(const Stage& s, const g::Pose& head_room) {
    Stage o = s;
    o.centre = {head_room.t[0], head_room.t[2]};
    const g::Vec3 fwd = g::mat_vec(head_room.r, g::Vec3{0.0, 0.0, -1.0});
    o.yaw = std::atan2(-fwd[0], -fwd[2]); // setup::heading: the rotation about +y turning -Z into the direction
    return o;
}

} // namespace pibridge::anchor
