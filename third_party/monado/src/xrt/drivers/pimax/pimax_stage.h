// Copyright 2025, PiBridge contributors.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  PiBridge: the room stage of the pose-shm driver (the second layer of the room on the Monado backend).
 *
 * pibridge-headtrack hands out poses in the ROOM frame once the room map has recognised the room (its anchor offset is
 * room_from_slam, y included; libpibridge-anchor stage.h describes the scheme). The room setup's floor, centre and
 * forward live in <runtime>/pibridge/<PIBRIDGE_BACKEND>/stage (PIBRIDGE_STAGE_FILE overrides), in the room frame:
 *
 *     pibridge-stage 1
 *     room <name>
 *     floor <y>
 *     centre <x> <z>
 *     yaw <deg>
 *     size <w> <d>          (optional, the STAGE bounds; read by the ipc server)
 *
 * This header applies stage_from_room = R_y(-yaw) * T(-centre, -floor) to the head and the controllers: STAGE's origin
 * is the centre on the floor, -Z the forward, as SteamVR's chaperone does it for pi_server's driver-provided file.
 * It is re-read when it changes (at most 4 times a second) and applied only while the offset file next to it exists
 * (anchor.offset: without an offset the tracker world is raw and the stage would be nonsense). Without a stage the
 * tracker origin is lifted by PIBRIDGE_LOCAL_ABOVE_STAGE_M (the eye height) as before, so STAGE's floor lies that far
 * below the start head until the room is recognised. The file is deleted at the driver's start: the room frame is
 * new each session.
 *
 * @ingroup drv_pimax
 */
#pragma once

#include "util/u_recenter.h"
#include "math/m_api.h"
#include "os/os_time.h"
#include "util/u_logging.h"
#include "xrt/xrt_defines.h"

#include <math.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

struct pimax_stage_state
{
	pthread_mutex_t lock;
	bool inited;
	char path[512];
	char offset_path[512];
	float lift_m;      // PIBRIDGE_LOCAL_ABOVE_STAGE_M: the origin above STAGE's floor without a stage
	int64_t checked_ns;
	struct timespec mtime;
	bool have;         // a stage parsed
	bool offset_seen;  // anchor.offset exists (checked with the stage)
	struct xrt_pose stage_from_room;
	float size[2];
	char room[64];
};

static struct pimax_stage_state g_pimax_stage = {.lock = PTHREAD_MUTEX_INITIALIZER};

//! <runtime>/pibridge/<backend>/<leaf>, else <runtime>/pibridge-<leaf> (no backend); PIBRIDGE_STAGE_FILE for the stage.
static inline void
pimax_stage_paths(struct pimax_stage_state *s)
{
	const char *d = getenv("XDG_RUNTIME_DIR");
	const char *rt = (d != NULL && d[0] != '\0') ? d : "/tmp";
	const char *b = getenv("PIBRIDGE_BACKEND");
	const bool known = b != NULL && (strcmp(b, "monado") == 0 || strcmp(b, "steamvr") == 0);
	const char *e = getenv("PIBRIDGE_STAGE_FILE");
	if (e != NULL && e[0] != '\0') {
		snprintf(s->path, sizeof(s->path), "%s", e);
	} else if (known) {
		snprintf(s->path, sizeof(s->path), "%s/pibridge/%s/stage", rt, b);
	} else {
		snprintf(s->path, sizeof(s->path), "%s/pibridge-stage", rt);
	}
	const char *o = getenv("PIMAX_ANCHOR_FILE");
	if (o != NULL && o[0] != '\0') {
		snprintf(s->offset_path, sizeof(s->offset_path), "%s", o);
	} else if (known) {
		snprintf(s->offset_path, sizeof(s->offset_path), "%s/pibridge/%s/anchor.offset", rt, b);
	} else {
		snprintf(s->offset_path, sizeof(s->offset_path), "%s/pimax-anchor.offset", rt);
	}
}

//! Call once at the driver's start: resolves the paths, deletes a stage of an earlier session, takes the lift.
static inline void
pimax_stage_init(float lift_m)
{
	struct pimax_stage_state *s = &g_pimax_stage;
	pthread_mutex_lock(&s->lock);
	pimax_stage_paths(s);
	s->lift_m = lift_m;
	s->have = false;
	s->checked_ns = 0;
	memset(&s->mtime, 0, sizeof(s->mtime));
	unlink(s->path);
	s->inited = true;
	U_LOG_I("PiBridge stage: %s (applied while %s exists); without one the origin is %.2f m above STAGE's floor",
	        s->path, s->offset_path, lift_m);
	pthread_mutex_unlock(&s->lock);
}

//! Parse the file into `s` (lock held). false: not a stage file.
static inline bool
pimax_stage_parse_locked(struct pimax_stage_state *s, FILE *f)
{
	char line[256];
	bool magic = false, floor = false, centre = false, yaw = false;
	float fy = 0.0f, cx = 0.0f, cz = 0.0f, yaw_deg = 0.0f, w = 0.0f, d = 0.0f;
	char room[64] = {0};
	while (fgets(line, sizeof(line), f) != NULL) {
		if (strncmp(line, "pibridge-stage 1", 16) == 0) {
			magic = true;
		} else if (strncmp(line, "room ", 5) == 0) {
			snprintf(room, sizeof(room), "%s", line + 5);
			room[strcspn(room, "\r\n")] = '\0';
		} else if (sscanf(line, "floor %f", &fy) == 1) {
			floor = true;
		} else if (sscanf(line, "centre %f %f", &cx, &cz) == 2) {
			centre = true;
		} else if (sscanf(line, "yaw %f", &yaw_deg) == 1) {
			yaw = true;
		} else if (sscanf(line, "size %f %f", &w, &d) == 2) {
			// kept for the record; the ipc server reads the bounds itself
		}
	}
	if (!magic || !floor || !centre || !yaw || !isfinite(fy) || !isfinite(cx) || !isfinite(cz) || !isfinite(yaw_deg)) {
		return false;
	}
	// stage_from_room = R_y(-yaw) * T(-(cx, fy, cz)): q about +y by -yaw, p = q * (-c)
	const float half = -yaw_deg * (float)M_PI / 180.0f / 2.0f;
	struct xrt_pose p;
	p.orientation = (struct xrt_quat){0.0f, sinf(half), 0.0f, cosf(half)};
	const struct xrt_vec3 nc = {-cx, -fy, -cz};
	math_quat_rotate_vec3(&p.orientation, &nc, &p.position);
	s->stage_from_room = p;
	s->size[0] = (w > 0.0f && d > 0.0f) ? w : 0.0f;
	s->size[1] = (w > 0.0f && d > 0.0f) ? d : 0.0f;
	snprintf(s->room, sizeof(s->room), "%s", room);
	return true;
}

//! Re-read the file when it changed, and whether the offset exists; at most every 250 ms (lock held).
static inline void
pimax_stage_refresh_locked(struct pimax_stage_state *s)
{
	const int64_t now = (int64_t)os_monotonic_get_ns();
	if (s->checked_ns != 0 && now - s->checked_ns < 250LL * 1000 * 1000) {
		return;
	}
	s->checked_ns = now;
	struct stat ost;
	s->offset_seen = stat(s->offset_path, &ost) == 0;
	struct stat st;
	if (stat(s->path, &st) != 0) {
		if (s->have) {
			U_LOG_I("PiBridge stage: %s gone: the room frame as it is (origin lifted %.2f m)", s->path, s->lift_m);
		}
		s->have = false;
		memset(&s->mtime, 0, sizeof(s->mtime));
		return;
	}
	if (s->have && st.st_mtim.tv_sec == s->mtime.tv_sec && st.st_mtim.tv_nsec == s->mtime.tv_nsec) {
		return;
	}
	FILE *f = fopen(s->path, "r");
	if (f == NULL) {
		return;
	}
	const bool ok = pimax_stage_parse_locked(s, f);
	fclose(f);
	s->mtime = st.st_mtim;
	if (!ok) {
		if (s->have) {
			U_LOG_W("PiBridge stage: %s is not a stage file any more: ignored", s->path);
		}
		s->have = false;
		return;
	}
	s->have = true;
	// PiBridge (2026-12-06): a new stage (pibridge-roommap stage recenter, or a room placed) moves every pose; the LOCAL
	// spaces the apps were started in must follow, as after the driver's own recenter (pimax_hmd.c): without it the
	// recenter turned the whole room but not an app's LOCAL space, and the app (PiBridge Home, Beat Saber) faced
	// wherever the head had pointed before the press. The overseer moves them onto the head at its next locate, which
	// already sees this stage.
	u_recenter_announce();
	const struct xrt_pose *p = &s->stage_from_room;
	U_LOG_I("PiBridge stage: room \"%s\": stage_from_room p(%.3f %.3f %.3f) q(%.4f %.4f %.4f %.4f)%s", s->room,
	        p->position.x, p->position.y, p->position.z, p->orientation.x, p->orientation.y, p->orientation.z,
	        p->orientation.w, s->offset_seen ? "" : " (waits for the room offset)");
}

/*!
 * The world transform of the pose-shm driver, applied to a relation of the head or a controller: the stage
 * (stage_from_room) while a stage and the offset exist, else the lift of the tracker origin above STAGE's floor.
 */
static inline void
pimax_stage_apply(struct xrt_space_relation *rel)
{
	struct pimax_stage_state *s = &g_pimax_stage;
	pthread_mutex_lock(&s->lock);
	if (!s->inited) {
		pimax_stage_paths(s);
		s->inited = true;
	}
	pimax_stage_refresh_locked(s);
	const bool stage = s->have && s->offset_seen;
	const struct xrt_pose t = s->stage_from_room;
	const float lift = s->lift_m;
	pthread_mutex_unlock(&s->lock);
	if (stage) {
		math_pose_transform(&t, &rel->pose, &rel->pose);
		math_quat_rotate_vec3(&t.orientation, &rel->linear_velocity, &rel->linear_velocity);
		math_quat_rotate_vec3(&t.orientation, &rel->angular_velocity, &rel->angular_velocity);
	} else {
		rel->pose.position.y += lift;
	}
}

//! Whether a stage is in effect (for logs and tests), its transform and the room's name.
static inline bool
pimax_stage_get(struct xrt_pose *out, char *room, size_t room_len)
{
	struct pimax_stage_state *s = &g_pimax_stage;
	pthread_mutex_lock(&s->lock);
	const bool on = s->have && s->offset_seen;
	if (out != NULL) {
		*out = s->stage_from_room;
	}
	if (room != NULL && room_len > 0) {
		snprintf(room, room_len, "%s", s->room);
	}
	pthread_mutex_unlock(&s->lock);
	return on;
}
