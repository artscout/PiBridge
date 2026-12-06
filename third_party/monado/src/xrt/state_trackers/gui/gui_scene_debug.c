// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  A debugging scene.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup gui
 */

#include "xrt/xrt_frame.h"

#include "util/u_var.h"
#include "util/u_misc.h"
#include "util/u_debug.h"
#include "util/u_logging.h"
#include "util/u_pretty_print.h"

#include "gui_common.h"
#include "gui_imgui.h"
#include "gui_var_views.h"
#include "gui_var_render.h"
#include "gui_var_finder.h"
#include "gui_var_window_picker.h"


/*
 *
 * Structs and defines.
 *
 */

/*!
 * @defgroup gui_debug Debug GUI
 * @ingroup gui
 *
 * @brief GUI for live inspecting Monado.
 */

/*!
 * Variables used by the curated debug UI, found each frame by the finder.
 *
 * @ingroup gui_debug
 */
struct curated_state
{
	struct
	{
		struct u_var_info *sink;
		struct u_var_info *enable;
	} readback; //!< Compositor readback variables.

	struct
	{
		struct u_var_info *view_0;
		struct u_var_info *enable;
	} mirror; //!< Compositor mirror variables.

	struct
	{
		struct
		{
			struct u_var_info *min;
		} apps[4];
		uint32_t app_count;

		struct u_var_info *present_to_display;
	} timing; //!< Both compositor and app timing related things.

	struct
	{
		struct u_var_info *size;
		struct u_var_info *detect;
		struct u_var_info *cams;
		struct u_var_info *graph;
	} hand_tracking;

	struct u_var_info *clear;

	struct u_var_info *ipc_running;
};

/*!
 * A GUI scene for debugging Monado while it is running, it uses the variable
 * tracking code in the @ref util/u_var.h file to provide live updates state.
 *
 * @implements gui_scene
 * @ingroup gui_debug
 */
struct debug_scene
{
	struct gui_scene base;
	struct xrt_frame_context *xfctx;

	struct gui_var_views views;

	//! Finds the variables of the curated UI, set up at creation.
	struct gui_var_finder *finder;

	struct curated_state cs;

	struct gui_var_window_picker picker;

	//! In advanced UI, show every root instead of only picked ones.
	bool show_all_windows;

	struct gui_scale_controls scale_controls;
};

DEBUG_GET_ONCE_BOOL_OPTION(curated_gui, "XRT_CURATED_GUI", false)


/*
 *
 * Advanced UI.
 *
 */

static bool g_show_advanced_gui = false;

static void
advanced_scene_render(struct debug_scene *ds, struct gui_program *p)
{
	struct gui_var_render_state state;
	gui_var_render_state_init(&state, p, &ds->views);

	if (ds->show_all_windows) {
		gui_var_render_all_roots(&state);
	} else {
		gui_var_window_picker_render(&ds->picker, &state);
	}

	igBegin("Advanced UI", NULL, 0);
	igCheckbox("Show advanced UI", &g_show_advanced_gui);
	gui_program_render_scale_controls(p, &ds->scale_controls);
	igCheckbox("Show all windows", &ds->show_all_windows);
	if (!ds->show_all_windows && igCollapsingHeader_BoolPtr("Windows", NULL, ImGuiTreeNodeFlags_DefaultOpen)) {
		gui_var_window_picker_render_list(&ds->picker);
	}
	igEnd();
}


/*
 *
 * Curated UI.
 *
 */

#define DRAW(FIELD)                                                                                                    \
	if (cs->FIELD != NULL) {                                                                                       \
		gui_var_render_elem(&render, cs->FIELD);                                                               \
	}

static void
curated_on_app_min(struct u_var_info *info, uint32_t index, void *priv)
{
	struct curated_state *cs = (struct curated_state *)priv;

	// If we have too many app timing structs, ignore them.
	if (index >= ARRAY_SIZE(cs->timing.apps)) {
		return;
	}

	cs->timing.apps[index].min = info;
	cs->timing.app_count = index + 1;
}

static void
curated_setup_finder(struct gui_var_finder *f, struct curated_state *cs)
{
	gui_var_finder_add(f, "GUI Control", "Clear Colour", &cs->clear);
	gui_var_finder_add(f, "Readback", "Readback left eye to debug GUI", &cs->readback.enable);
	gui_var_finder_add(f, "Readback", "Left view!", &cs->readback.sink);
	gui_var_finder_add(f, "Camera-based Hand Tracker", "Hand size (Meters between wrist and middle-proximal joint)",
	                   &cs->hand_tracking.size);
	gui_var_finder_add(f, "Camera-based Hand Tracker", "Estimate hand sizes", &cs->hand_tracking.detect);
	gui_var_finder_add(f, "Camera-based Hand Tracker", "Annotated camera feeds", &cs->hand_tracking.cams);
	gui_var_finder_add(f, "Camera-based Hand Tracker", "Model inputs and outputs", &cs->hand_tracking.graph);
	gui_var_finder_add(f, "Compositor", "Debug: Disable fast path", &cs->mirror.enable);
	gui_var_finder_add(f, "Compositor", "View[0]", &cs->mirror.view_0);
	gui_var_finder_add(f, "Compositor timing info", "Present to display offset(ms)",
	                   &cs->timing.present_to_display);
	gui_var_finder_add(f, "IPC Server", "running", &cs->ipc_running);
	gui_var_finder_add_cb(f, "App timing info", "Minimum app time(ms)", curated_on_app_min, cs);
}

struct curated_visit
{
	struct gui_var_finder *finder;
	struct gui_var_window_picker *picker;
	struct gui_var_render_state *render;
};

static void
curated_on_root_enter(struct u_var_root_info *info, void *priv)
{
	struct curated_visit *cv = (struct curated_visit *)priv;
	gui_var_finder_on_root_enter(cv->finder, info);
	gui_var_window_picker_on_root_enter(cv->picker, cv->render, info);
}

static void
curated_on_elem(struct u_var_info *info, void *priv)
{
	struct curated_visit *cv = (struct curated_visit *)priv;
	gui_var_finder_on_elem(cv->finder, info);
	gui_var_window_picker_on_elem(cv->picker, cv->render, info);
}

static void
curated_on_root_exit(struct u_var_root_info *info, void *priv)
{
	struct curated_visit *cv = (struct curated_visit *)priv;
	gui_var_finder_on_root_exit(cv->finder, info);
	gui_var_window_picker_on_root_exit(cv->picker, cv->render, info);
}

static void
curated_render(struct debug_scene *ds, struct gui_program *p)
{
	struct curated_state *cs = &ds->cs;

	struct gui_var_render_state render;
	gui_var_render_state_init(&render, p, &ds->views);

	// Collect the curated variables and draw any picked roots in one visit.
	struct curated_visit cv = {
	    .finder = ds->finder,
	    .picker = &ds->picker,
	    .render = &render,
	};
	U_ZERO(&cs->timing.apps);
	cs->timing.app_count = 0;
	gui_var_finder_begin(ds->finder);
	gui_var_window_picker_begin(&ds->picker);
	u_var_visit(curated_on_root_enter, curated_on_root_exit, curated_on_elem, &cv);

	// Always enable the mirror sink.
	if (cs->mirror.enable != NULL) {
		*(bool *)cs->mirror.enable->ptr = true;
	}

	// Always set the clear colour.
	if (cs->clear != NULL) {
		*(struct xrt_colour_rgb_f32 *)cs->clear->ptr = (struct xrt_colour_rgb_f32){0.f, 0.f, 0.f};
	}

	// Start drawing.
	igBegin("Monado", NULL, 0);

	// Top exit button.
	ImVec2 button_dims = {48, 24};
	igSameLine(igGetWindowWidth() - button_dims.x - 8, -1);
	if (igButton("Exit", button_dims) && cs->ipc_running != NULL) {
		*(bool *)cs->ipc_running->ptr = false;
	}

	ImGuiTabBarFlags tab_bar_flags = ImGuiTabBarFlags_None;
	if (igBeginTabBar("Tabs", tab_bar_flags)) {
		if (igBeginTabItem("Main", NULL, 0)) {
			DRAW(ipc_running);
			igCheckbox("Show advanced UI", &g_show_advanced_gui);
			gui_program_render_scale_controls(p, &ds->scale_controls);
			igEndTabItem();
		}

		if (igBeginTabItem("Timing", NULL, 0)) {
			for (uint32_t i = 0; i < cs->timing.app_count; i++) {
				igText("App %u", i + 1);
				DRAW(timing.apps[i].min);
			}

			if (cs->timing.present_to_display != NULL) {
				igText("Compositor");
				DRAW(timing.present_to_display);
			}

			igEndTabItem();
		}

		if (igBeginTabItem("Windows", NULL, 0)) {
			gui_var_window_picker_render_list(&ds->picker);
			igEndTabItem();
		}

		// Close tab bar.
		igEndTabBar();
	}

	// If available draw the mirror native images the background.
	if (cs->mirror.view_0 != NULL) {
		struct u_native_images_debug *unid = (struct u_native_images_debug *)cs->mirror.view_0->ptr;
		gui_var_views_native_images_to_background(&ds->views, unid, p);
	}

	igEnd();
}


/*
 *
 * Scene functions.
 *
 */

static void
scene_render(struct gui_scene *scene, struct gui_program *p)
{
	struct debug_scene *ds = (struct debug_scene *)scene;

	static bool first = true;
	if (first) {
		g_show_advanced_gui = !debug_get_bool_option_curated_gui();
		first = false;
	}

	if (g_show_advanced_gui) {
		advanced_scene_render(ds, p);
	} else {
		curated_render(ds, p);
	}
}

static void
scene_destroy(struct gui_scene *scene, struct gui_program *p)
{
	struct debug_scene *ds = (struct debug_scene *)scene;

	// The sinks can outlive the GUI, the record windows hold frames from them and have their own threads.
	gui_var_views_release(&ds->views);

	if (ds->xfctx != NULL) {
		xrt_frame_context_destroy_nodes(ds->xfctx);
		ds->xfctx = NULL;
	}

	gui_var_finder_destroy(&ds->finder);

	free(ds);
}


/*
 *
 * 'Exported' functions.
 *
 */

void
gui_scene_debug(struct gui_program *p)
{
	struct debug_scene *ds = U_TYPED_CALLOC(struct debug_scene);

	ds->base.render = scene_render;
	ds->base.destroy = scene_destroy;
	ds->show_all_windows = true;

	xrt_result_t xret = gui_var_finder_create(&ds->finder);
	if (xret != XRT_SUCCESS) {
		U_LOG_E("Failed to create var finder: %s", u_str_xrt_result(xret));
		free(ds);
		return;
	}

	curated_setup_finder(ds->finder, &ds->cs);

	gui_scene_push_front(p, &ds->base);
}
