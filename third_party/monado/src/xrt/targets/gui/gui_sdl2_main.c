// Copyright 2019, Collabora, Ltd.
// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Main entrypoint for the Monado GUI program.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup gui
 */

#include "util/u_var.h"
#include "util/u_git_tag.h"
#include "util/u_trace_marker.h"

#include "gui/gui_common.h"
#include "gui/gui_sdl2.h"

#include <stdio.h>
#include <string.h>

U_TRACE_TARGET_SETUP(U_TRACE_WHICH_SERVICE)

static void
on_frame_end(struct gui_program *p, void *userdata)
{
	(void)userdata;
	gui_prober_update(p);
}

int
main(int argc, char **argv)
{
	struct gui_program p = {0};
	struct gui_sdl2 sdl2 = {0};
	int ret;

	// Need to do this as early as possible.
	u_var_force_on();

	u_trace_marker_init();

	char title[1024];
	snprintf(title, sizeof(title), "Monado! ☺ (%s)", u_git_tag);

	struct gui_sdl2_config cfg = {
	    .window_title = title,
	    .width = 1920,
	    .height = 1080,
	    .gl_major = 3,
	    .gl_minor = 3,
	    .init_sdl = true,
	    .quit_sdl = true,
	};

	ret = gui_sdl2_init(&sdl2, &p, &cfg);
	if (ret != 0) {
		gui_sdl2_close(&sdl2);
		return ret;
	}

	// To manage the scenes.
	gui_scene_manager_init(&p);

	// Start all of the devices.
	gui_prober_init(&p);

	// First scene to start with.
	if (argc >= 2 && strcmp("debug", argv[1]) == 0) {
		/*
		 * We have created a prober select devices now, only create
		 * devices if we have a instance and no system devices.
		 */
		if (p.instance != NULL && p.xsysd == NULL) {
			gui_prober_select(&p);
		}

		gui_scene_debug(&p);
	} else if (argc >= 2 && strcmp("calibrate", argv[1]) == 0) {
		gui_scene_select_video_calibrate(&p);
	} else if (argc >= 2 && strcmp("tracking_overrides", argv[1]) == 0) {
		gui_scene_tracking_overrides(&p);
	} else if (argc >= 2 && strcmp("record", argv[1]) == 0) {
		gui_scene_record(&p, argc >= 3 ? argv[2] : NULL);
	} else if (argc >= 2 && strcmp("remote", argv[1]) == 0) {
		gui_scene_remote(&p, argc >= 3 ? argv[2] : NULL);
	} else {
		gui_scene_main_menu(&p);
	}

	struct gui_sdl2_callbacks cbs = {
	    .on_frame_end = on_frame_end,
	};

	// Main loop.
	gui_sdl2_loop(&sdl2, &p, &cbs);

	// Scenes can hold frames from the devices, destroy them first.
	gui_scene_manager_destroy(&p);

	// Clean up after us.
	gui_prober_teardown(&p);

	// Final close.
	gui_sdl2_close(&sdl2);

	return 0;
}
