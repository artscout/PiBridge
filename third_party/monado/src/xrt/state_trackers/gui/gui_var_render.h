// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Draws variables tracked by @ref util/u_var.h.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#pragma once

#include "xrt/xrt_compiler.h"


#ifdef __cplusplus
extern "C" {
#endif

struct gui_program;
struct gui_var_views;
struct u_var_info;
struct u_var_root_info;


//! How many nested gui headers can we show, overly large.
#define GUI_VAR_RENDER_MAX_HEADER_NESTING 256

/*!
 * One "frame" of draw state for variables, holds pointers to the program and
 * live state such as visibility stack of gui headers.
 *
 * @ingroup gui
 */
struct gui_var_render_state
{
	struct gui_program *p;

	//! Where sink and native images views are kept, if NULL they are not drawn.
	struct gui_var_views *views;

	//! Visibility stack for nested headers.
	bool vis_stack[GUI_VAR_RENDER_MAX_HEADER_NESTING];
	int vis_i;

	//! Should we show the GUI headers for record sinks.
	bool inhibit_sink_headers;
};


/*!
 * Init the state, single elements are visible after this.
 *
 * @public @memberof gui_var_render_state
 */
void
gui_var_render_state_init(struct gui_var_render_state *s, struct gui_program *p, struct gui_var_views *views);

/*!
 * Draws a single variable into the current window, also handles the gui
 * header kinds that control the visibility of the variables after them.
 *
 * @public @memberof gui_var_render_state
 */
void
gui_var_render_elem(struct gui_var_render_state *s, struct u_var_info *info);

/*!
 * Begins a window for the root and resets the visibility stack.
 *
 * @param p_open Passed to igBegin, may be NULL.
 * @public @memberof gui_var_render_state
 */
void
gui_var_render_root_begin(struct gui_var_render_state *s, struct u_var_root_info *info, bool *p_open);

/*!
 * Ends the window begun by @ref gui_var_render_root_begin.
 *
 * @public @memberof gui_var_render_state
 */
void
gui_var_render_root_end(struct gui_var_render_state *s, struct u_var_root_info *info);

/*!
 * Draws every root as a window, visiting all variables once.
 *
 * @public @memberof gui_var_render_state
 */
void
gui_var_render_all_roots(struct gui_var_render_state *s);


/*
 *
 * Visitor functions, all take a @ref gui_var_render_state as priv.
 *
 */

/*!
 * Calls @ref gui_var_render_root_begin, for use with u_var_visit.
 *
 * @ingroup gui
 */
void
gui_var_render_on_root_enter(struct u_var_root_info *info, void *priv);

/*!
 * Calls @ref gui_var_render_elem, for use with u_var_visit.
 *
 * @ingroup gui
 */
void
gui_var_render_on_elem(struct u_var_info *info, void *priv);

/*!
 * Calls @ref gui_var_render_root_end, for use with u_var_visit.
 *
 * @ingroup gui
 */
void
gui_var_render_on_root_exit(struct u_var_root_info *info, void *priv);


#ifdef __cplusplus
}
#endif
