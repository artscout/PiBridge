// SPDX-License-Identifier: MIT
// The stage of the Monado backend with PiBridge's own tracking (pibridge-headtrack -> pose shm -> Monado's pose-shm
// driver): where the room's floor, centre and forward are, IN THE ROOM FRAME of the room map. The two layers of the
// SteamVR scheme, as Pimax Play keeps them on Windows (the SLAM map relocalises; pi_server's chaperone, in the map
// frame, holds floor / centre / forward / bounds):
//
//   1. the room offset (anchor.offset, world.h): room_from_slam, the whole alignment (y included) -- pibridge-headtrack's
//      output IS the room frame once the room is recognised; a drift correction (`auto --track`) rewrites the same
//      alignment, nothing composed on top;
//   2. this file (<runtime>/pibridge/monado/stage): the room setup's floor y, centre (x, z) and forward yaw in the room
//      frame, plus the play area. Monado's pose-shm driver applies stage_from_room to the head and the controllers,
//      so STAGE's origin is the centre on the floor and -Z the forward; the ipc server answers the STAGE bounds from
//      `size`. Re-read when it changes; a recenter rewrites centre / yaw (`pibridge-roommap stage recenter`), the
//      floor stays.
//
// The file (text):
//     pibridge-stage 1
//     room <name>
//     floor <y m>
//     centre <x m> <z m>
//     yaw <deg>
//     size <width m> <depth m>        (optional: the play area, the STAGE bounds)
//
// Written by pibridge-roommap (auto / apply / setup / stage recenter) right before the offset; deleted by the driver at
// its start (the room frame is new each session until the room is recognised) and by roommap when a room without a
// stored floor is placed. The driver applies it only while an offset is in place (anchor.offset exists): without one
// the tracker world is raw and the stage would be nonsense.
#pragma once

#include "pibridge/cam/geom.h"
#include "pibridge/cam/io.h"

#include <array>
#include <optional>
#include <string>
#include <string_view>

namespace pibridge::anchor {

struct Stage {
    std::string room;
    double floor_y = 0;             // room frame
    std::array<double, 2> centre{}; // room frame x, z
    double yaw = 0;                 // rad: the heading of the setup's forward in the room frame (setup::heading)
    std::optional<std::array<double, 2>> size; // play area width (x) and depth (z), metres

    bool operator==(const Stage&) const = default;
};

/// PIBRIDGE_STAGE_FILE (when not empty), else <runtime>/pibridge/<PIBRIDGE_BACKEND>/stage, else <runtime>/pibridge-stage.
std::string stage_path();
std::string stage_text(const Stage& s);
std::optional<Stage> parse_stage(std::string_view text);
std::optional<Stage> read_stage(const std::string& path);
/// Atomic (tmp + rename).
cam::Result<void> write_stage(const std::string& path, const Stage& s);
/// Delete the file (no error when it does not exist).
void remove_stage(const std::string& path);
/// stage_from_room: the rigid transform the driver applies (p_stage = R_y(-yaw) (p_room - (cx, floor, cz))).
cam::geom::Pose stage_from_room(const Stage& s);
/// The stage with the centre and forward of a head pose in the room frame (its position's x, z; its -Z heading), the
/// floor and the rest kept: the recenter.
Stage recentred(const Stage& s, const cam::geom::Pose& head_room);

} // namespace pibridge::anchor
