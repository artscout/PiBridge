// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Cache of the GUI side views of debug sinks and native images.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#pragma once

#include "xrt/xrt_compiler.h"

#include "gui_window_record.h"
#include "gui_widget_native_images.h"


#ifdef __cplusplus
extern "C" {
#endif

struct gui_program;
struct u_sink_debug;
struct u_native_images_debug;


/*!
 * A record window connected to a single @ref u_sink_debug.
 *
 * @ingroup gui
 */
struct gui_var_views_record
{
	//! The @ref u_sink_debug this record is connected to.
	struct u_sink_debug *usd;

	struct gui_record_window rw;
};

/*!
 * Holds the record windows and native images widgets that are created on demand
 * for @ref u_sink_debug and @ref u_native_images_debug variables, they are
 * found again by the pointer to the variable.
 *
 * Zero initialise to init.
 *
 * @ingroup gui
 */
struct gui_var_views
{
	struct gui_var_views_record recs[32];
	uint32_t rec_count;

	struct gui_widget_native_images_storage gwnis;

	/*!
	 * Set by @ref gui_var_views_release, no new views are created while set.
	 * Clear it when the variables can be viewed again.
	 */
	bool released;
};


/*!
 * Returns the record window for the sink, connecting a new one to the sink if
 * it doesn't have one. Returns NULL if out of room, released or the sink is
 * connected to something else.
 *
 * @public @memberof gui_var_views
 */
struct gui_record_window *
gui_var_views_ensure_sink(struct gui_var_views *v, struct u_sink_debug *usd);

/*!
 * Returns the updated widget for the native images, creating it if needed.
 * Returns NULL if out of room or released.
 *
 * @public @memberof gui_var_views
 */
struct gui_widget_native_images *
gui_var_views_ensure_native_images(struct gui_var_views *v, struct u_native_images_debug *unid);

/*!
 * Draws the record window of the sink, optionally under a collapsing header.
 *
 * @public @memberof gui_var_views
 */
void
gui_var_views_render_sink(
    struct gui_var_views *v, const char *name, struct u_sink_debug *usd, struct gui_program *p, bool show_header);

/*!
 * Draws the native images widget, optionally under a collapsing header.
 *
 * @public @memberof gui_var_views
 */
void
gui_var_views_render_native_images(struct gui_var_views *v,
                                   const char *name,
                                   struct u_native_images_debug *unid,
                                   struct gui_program *p,
                                   bool show_header);

/*!
 * Draws the latest frame of the sink to the background of the whole window.
 *
 * @public @memberof gui_var_views
 */
void
gui_var_views_sink_to_background(struct gui_var_views *v, struct u_sink_debug *usd, struct gui_program *p);

/*!
 * Draws the native images to the background of the whole window.
 *
 * @public @memberof gui_var_views
 */
void
gui_var_views_native_images_to_background(struct gui_var_views *v,
                                          struct u_native_images_debug *unid,
                                          struct gui_program *p);

/*!
 * Draws the latest frame of the sink to the background, fitted to the rectangle.
 *
 * @public @memberof gui_var_views
 */
void
gui_var_views_sink_to_background_rect(
    struct gui_var_views *v, struct u_sink_debug *usd, float min_x, float min_y, float max_x, float max_y);

/*!
 * Gets the size of the latest frame drawn from the sink, connecting a view to
 * the sink if it doesn't have one. Returns false if no frame has been drawn.
 *
 * @public @memberof gui_var_views
 */
bool
gui_var_views_get_sink_size(struct gui_var_views *v,
                            struct u_sink_debug *usd,
                            uint32_t *out_width,
                            uint32_t *out_height);

/*!
 * Draws the native images to the background, fitted to the rectangle.
 *
 * @public @memberof gui_var_views
 */
void
gui_var_views_native_images_to_background_rect(
    struct gui_var_views *v, struct u_native_images_debug *unid, float min_x, float min_y, float max_x, float max_y);

/*!
 * Disconnects from all sinks, then closes all record windows and native images
 * widgets, sets @ref gui_var_views::released. Must be called before whatever
 * owns the variables is destroyed, and on the GUI thread.
 *
 * @public @memberof gui_var_views
 */
void
gui_var_views_release(struct gui_var_views *v);


#ifdef __cplusplus
}
#endif
