// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Lets the user pick u_var roots to show as floating windows.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#pragma once

#include "xrt/xrt_compiler.h"


#ifdef __cplusplus
extern "C" {
#endif

struct u_var_info;
struct u_var_root_info;
struct gui_var_render_state;


/*!
 * A root that can be picked, only the name tells roots apart.
 *
 * @ingroup gui
 */
struct gui_var_window_picker_root
{
	char name[256];

	//! Picked by the user, shown as a window.
	bool show;

	//! Seen during the latest visit, roots that went away are not listed.
	bool seen;
};

/*!
 * Keeps which u_var roots have been picked across frames, and draws them as
 * floating windows. The visitor functions are meant to be called from the
 * scene's own visitor functions, so the variables are only visited once.
 *
 * Zero initialise to init.
 *
 * @ingroup gui
 */
struct gui_var_window_picker
{
	struct gui_var_window_picker_root roots[128];
	uint32_t root_count;

	//! The root being visited if it is shown, NULL otherwise.
	struct gui_var_window_picker_root *current;
};


/*!
 * Call before visiting the variables, forgets roots that were not seen in the
 * latest visit and are not picked.
 *
 * @public @memberof gui_var_window_picker
 */
void
gui_var_window_picker_begin(struct gui_var_window_picker *wp);

/*!
 * Remembers the root, begins its window if it is picked.
 *
 * @public @memberof gui_var_window_picker
 */
void
gui_var_window_picker_on_root_enter(struct gui_var_window_picker *wp,
                                    struct gui_var_render_state *s,
                                    struct u_var_root_info *info);

/*!
 * Draws the variable if its root is picked.
 *
 * @public @memberof gui_var_window_picker
 */
void
gui_var_window_picker_on_elem(struct gui_var_window_picker *wp,
                              struct gui_var_render_state *s,
                              struct u_var_info *info);

/*!
 * Ends the window of the root if it is picked.
 *
 * @public @memberof gui_var_window_picker
 */
void
gui_var_window_picker_on_root_exit(struct gui_var_window_picker *wp,
                                   struct gui_var_render_state *s,
                                   struct u_var_root_info *info);

/*!
 * Helper that calls begin and visits all variables with the visitor functions,
 * for scenes that don't visit the variables themselves.
 *
 * @public @memberof gui_var_window_picker
 */
void
gui_var_window_picker_render(struct gui_var_window_picker *wp, struct gui_var_render_state *s);

/*!
 * Draws a checkbox for each root seen in the latest visit, in the current window.
 *
 * @public @memberof gui_var_window_picker
 */
void
gui_var_window_picker_render_list(struct gui_var_window_picker *wp);


#ifdef __cplusplus
}
#endif
