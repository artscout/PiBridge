// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Lets the user pick u_var roots to show as floating windows.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#include "util/u_var.h"
#include "util/u_misc.h"

#include "gui_imgui.h"
#include "gui_var_render.h"
#include "gui_var_window_picker.h"

#include <stdio.h>
#include <string.h>


/*
 *
 * Helpers.
 *
 */

struct visit_state
{
	struct gui_var_window_picker *wp;
	struct gui_var_render_state *s;
};

static struct gui_var_window_picker_root *
find_or_add(struct gui_var_window_picker *wp, const char *name)
{
	for (uint32_t i = 0; i < wp->root_count; i++) {
		if (strcmp(wp->roots[i].name, name) == 0) {
			return &wp->roots[i];
		}
	}

	/*
	 * Picked roots are remembered while gone, so their windows come back with
	 * them. When full, an unseen entry is replaced instead, which may be a gone
	 * picked root or a live one not yet visited this frame, losing its pick.
	 * Unlikely, and this is debug code, so that's fine.
	 */
	struct gui_var_window_picker_root *r = NULL;
	if (wp->root_count < ARRAY_SIZE(wp->roots)) {
		r = &wp->roots[wp->root_count++];
	} else {
		for (uint32_t i = 0; i < wp->root_count; i++) {
			if (!wp->roots[i].seen) {
				r = &wp->roots[i];
				break;
			}
		}
	}

	if (r == NULL) {
		return NULL;
	}

	snprintf(r->name, sizeof(r->name), "%s", name);
	r->show = false;

	return r;
}

static void
visit_on_root_enter(struct u_var_root_info *info, void *priv)
{
	struct visit_state *vs = (struct visit_state *)priv;
	gui_var_window_picker_on_root_enter(vs->wp, vs->s, info);
}

static void
visit_on_elem(struct u_var_info *info, void *priv)
{
	struct visit_state *vs = (struct visit_state *)priv;
	gui_var_window_picker_on_elem(vs->wp, vs->s, info);
}

static void
visit_on_root_exit(struct u_var_root_info *info, void *priv)
{
	struct visit_state *vs = (struct visit_state *)priv;
	gui_var_window_picker_on_root_exit(vs->wp, vs->s, info);
}


/*
 *
 * 'Exported' functions.
 *
 */

void
gui_var_window_picker_begin(struct gui_var_window_picker *wp)
{
	// Root numbers are never reused, so roots that went away must not fill the array.
	uint32_t count = 0;
	for (uint32_t i = 0; i < wp->root_count; i++) {
		if (!wp->roots[i].seen && !wp->roots[i].show) {
			continue;
		}

		wp->roots[count] = wp->roots[i];
		wp->roots[count].seen = false;
		count++;
	}

	wp->root_count = count;
	wp->current = NULL;
}

void
gui_var_window_picker_on_root_enter(struct gui_var_window_picker *wp,
                                    struct gui_var_render_state *s,
                                    struct u_var_root_info *info)
{
	wp->current = NULL;

	struct gui_var_window_picker_root *r = find_or_add(wp, info->name);
	if (r == NULL) {
		return;
	}

	r->seen = true;

	if (!r->show) {
		return;
	}

	wp->current = r;

	// Closing the window from its title bar unpicks it.
	gui_var_render_root_begin(s, info, &r->show);
}

void
gui_var_window_picker_on_elem(struct gui_var_window_picker *wp, struct gui_var_render_state *s, struct u_var_info *info)
{
	if (wp->current == NULL) {
		return;
	}

	gui_var_render_elem(s, info);
}

void
gui_var_window_picker_on_root_exit(struct gui_var_window_picker *wp,
                                   struct gui_var_render_state *s,
                                   struct u_var_root_info *info)
{
	if (wp->current == NULL) {
		return;
	}

	gui_var_render_root_end(s, info);
	wp->current = NULL;
}

void
gui_var_window_picker_render(struct gui_var_window_picker *wp, struct gui_var_render_state *s)
{
	struct visit_state vs = {wp, s};

	gui_var_window_picker_begin(wp);
	u_var_visit(visit_on_root_enter, visit_on_root_exit, visit_on_elem, &vs);
}

void
gui_var_window_picker_render_list(struct gui_var_window_picker *wp)
{
	for (uint32_t i = 0; i < wp->root_count; i++) {
		struct gui_var_window_picker_root *r = &wp->roots[i];
		if (r->seen) {
			igCheckbox(r->name, &r->show);
		}
	}
}
