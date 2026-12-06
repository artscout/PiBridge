// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  SDL2 Debug UI implementation
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @author Moshi Turner <moshiturner@protonmail.com>
 */

#include "xrt/xrt_system.h"
#include "xrt/xrt_config_build.h"
#include "util/u_debug_gui.h"


#ifndef XRT_FEATURE_DEBUG_GUI

int
u_debug_gui_create(const struct u_debug_gui_create_info *udgci, struct u_debug_gui **out_debug_ui)
{
	return 0;
}

void
u_debug_gui_start(struct u_debug_gui *debug_ui, struct xrt_instance *xinst, struct xrt_system_devices *xsysd)
{
	// No-op
}

void
u_debug_gui_stop(struct u_debug_gui **debug_ui)
{
	// No-op
}

#else /* XRT_FEATURE_DEBUG_GUI */

#include "xrt/xrt_config_drivers.h"

#include "os/os_threading.h"

#include "util/u_var.h"
#include "util/u_misc.h"
#include "util/u_debug.h"
#include "util/u_trace_marker.h"

#include "gui/gui_common.h"
#include "gui/gui_sdl2.h"

#ifdef XRT_BUILD_DRIVER_QWERTY
#include "qwerty_interface.h"
#endif

DEBUG_GET_ONCE_BOOL_OPTION(gui, "XRT_DEBUG_GUI", false)
#ifdef XRT_BUILD_DRIVER_QWERTY
DEBUG_GET_ONCE_BOOL_OPTION(qwerty_enable, "QWERTY_ENABLE", false)
#endif


/*!
 * Common struct holding state for the GUI interface.
 * @extends gui_program
 */
struct u_debug_gui
{
	struct gui_program base;

	//! Information passed in at create.
	struct u_debug_gui_create_info udgci;

	struct gui_sdl2 sdl2;

	struct os_thread_helper oth;

#ifdef XRT_BUILD_DRIVER_QWERTY
	bool qwerty_enabled;
#endif
};

#ifdef XRT_BUILD_DRIVER_QWERTY
static void
on_event(struct gui_program *p, const SDL_Event *event, void *userdata)
{
	struct u_debug_gui *debug_gui = (struct u_debug_gui *)userdata;

	/*
	 * Caution here, qwerty driver is being accessed by the main thread as
	 * well. Programs that host their own scene may start the GUI without
	 * devices.
	 */
	if (debug_gui->qwerty_enabled && p->xsysd != NULL) {
		qwerty_process_event(p->xsysd->static_xdevs, p->xsysd->static_xdev_count, *event);
	}
}
#endif

static void *
u_debug_gui_run_thread(void *ptr)
{
	U_TRACE_SET_THREAD_NAME("Debug GUI");

	struct u_debug_gui *debug_gui = (struct u_debug_gui *)ptr;

	struct gui_sdl2_config cfg = {
	    .window_title = debug_gui->udgci.window_title,
	    .width = 1920,
	    .height = 1080,
	    .gl_major = 4,
	    .gl_minor = 5,
	    .init_sdl = false,
	    //! @todo: Properly quit SDL without crashing SDL client apps
	    .quit_sdl = false,
	};

	if (gui_sdl2_init(&debug_gui->sdl2, &debug_gui->base, &cfg) != 0) {
		gui_sdl2_close(&debug_gui->sdl2);
		return NULL;
	}

	// To manage the scenes.
	gui_scene_manager_init(&debug_gui->base);

	// Start the scene.
	if (debug_gui->udgci.create_scene != NULL) {
		debug_gui->udgci.create_scene(&debug_gui->base);
	} else {
		gui_scene_debug(&debug_gui->base);
	}

#ifdef XRT_BUILD_DRIVER_QWERTY
	// Setup qwerty driver usage
	debug_gui->qwerty_enabled = debug_get_bool_option_qwerty_enable();
#endif

	struct gui_sdl2_callbacks cbs = {
#ifdef XRT_BUILD_DRIVER_QWERTY
	    .on_event = on_event,
#endif
	    .userdata = debug_gui,
	};

	gui_sdl2_loop(&debug_gui->sdl2, &debug_gui->base, &cbs);

	// All scenes should be destroyed by now.
	gui_scene_manager_destroy(&debug_gui->base);

	gui_sdl2_close(&debug_gui->sdl2);

	return NULL;
}

int
u_debug_gui_create(const struct u_debug_gui_create_info *udgci, struct u_debug_gui **out_debug_gui)
{
	XRT_TRACE_MARKER();

	switch (udgci->open) {
	case U_DEBUG_GUI_OPEN_AUTO:
		if (!debug_get_bool_option_gui()) {
			return 0;
		}
		break;
	case U_DEBUG_GUI_OPEN_ALWAYS: break;
	case U_DEBUG_GUI_OPEN_NEVER: return 0; // No-op
	}

	// Need to do this as early as possible.
	u_var_force_on();

	struct u_debug_gui *p = U_TYPED_CALLOC(struct u_debug_gui);
	if (p == NULL) {
		return -1;
	}

	// Copy the data.
	p->udgci = *udgci;

	os_thread_helper_init(&p->oth);

	*out_debug_gui = p;

	return 0;
}

void
u_debug_gui_start(struct u_debug_gui *debug_gui, struct xrt_instance *xinst, struct xrt_system_devices *xsysd)
{
	XRT_TRACE_MARKER();

	if (debug_gui == NULL) {
		return;
	}

	// Share the system devices.
	debug_gui->base.xsysd = xsysd;

	if (SDL_Init(SDL_INIT_EVERYTHING) < 0) {
		U_LOG_E("Failed to init SDL2!");
		return;
	}

	(void)os_thread_helper_start(&debug_gui->oth, u_debug_gui_run_thread, (void *)debug_gui);
}

void
u_debug_gui_stop(struct u_debug_gui **debug_gui)
{
	XRT_TRACE_MARKER();

	struct u_debug_gui *p = *(struct u_debug_gui **)debug_gui;
	if (p == NULL) {
		return;
	}

	p->base.stopped = true;

	// Destroy the thread object.
	os_thread_helper_destroy(&p->oth);

	free(p);
	*debug_gui = NULL;
}

#endif /* XRT_FEATURE_DEBUG_GUI */
