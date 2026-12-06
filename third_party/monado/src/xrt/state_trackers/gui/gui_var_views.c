// Copyright 2019-2024, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Cache of the GUI side views of debug sinks and native images.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#include "util/u_var.h"
#include "util/u_misc.h"
#include "util/u_sink.h"
#include "util/u_native_images_debug.h"

#include "gui_common.h"
#include "gui_imgui.h"
#include "gui_ogl.h"
#include "gui_var_views.h"


/*
 *
 * Helpers.
 *
 */

static bool
is_our_sink(struct gui_var_views *v, struct xrt_frame_sink *sink)
{
	for (uint32_t i = 0; i < v->rec_count; i++) {
		if (&v->recs[i].rw.sink == sink) {
			return true;
		}
	}

	return false;
}

static void
noop_on_root(struct u_var_root_info *info, void *priv)
{}

static void
detach_on_elem(struct u_var_info *info, void *priv)
{
	struct gui_var_views *v = (struct gui_var_views *)priv;

	if (info->kind != U_VAR_KIND_SINK_DEBUG) {
		return;
	}

	struct u_sink_debug *usd = (struct u_sink_debug *)info->ptr;
	if (is_our_sink(v, usd->sink)) {
		u_sink_debug_set_sink(usd, NULL);
	}
}

static void
detach_sinks(struct gui_var_views *v)
{
	u_var_visit(noop_on_root, noop_on_root, detach_on_elem, v);
}

static bool
header(const char *name)
{
	return igCollapsingHeader_BoolPtr(name, NULL, ImGuiTreeNodeFlags_DefaultOpen);
}


/*
 *
 * 'Exported' functions.
 *
 */

struct gui_record_window *
gui_var_views_ensure_sink(struct gui_var_views *v, struct u_sink_debug *usd)
{
	if (v->released) {
		return NULL;
	}

	if (usd->sink == NULL) {
		if (v->rec_count >= ARRAY_SIZE(v->recs)) {
			return NULL;
		}

		struct gui_var_views_record *r = &v->recs[v->rec_count++];

		r->usd = usd;

		if (!gui_window_record_init(&r->rw)) {
			v->rec_count--;
			U_ZERO(r);
			return NULL;
		}

		u_sink_debug_set_sink(usd, &r->rw.sink);

		return &r->rw;
	}

	for (uint32_t i = 0; i < v->rec_count; i++) {
		struct gui_var_views_record *r = &v->recs[i];

		if (r->usd == usd) {
			return &r->rw;
		}
	}

	return NULL;
}

struct gui_widget_native_images *
gui_var_views_ensure_native_images(struct gui_var_views *v, struct u_native_images_debug *unid)
{
	if (v->released) {
		return NULL;
	}

	struct gui_widget_native_images *gwni = gui_widget_native_images_storage_ensure(&v->gwnis, unid);
	if (gwni == NULL) {
		return NULL;
	}

	gui_widget_native_images_update(gwni, unid);

	return gwni;
}

void
gui_var_views_render_sink(
    struct gui_var_views *v, const char *name, struct u_sink_debug *usd, struct gui_program *p, bool show_header)
{
	struct gui_record_window *rw = gui_var_views_ensure_sink(v, usd);
	if (rw == NULL) {
		return;
	}

	if (show_header && !header(name)) {
		return;
	}

	gui_window_record_render(rw, p);
}

void
gui_var_views_render_native_images(struct gui_var_views *v,
                                   const char *name,
                                   struct u_native_images_debug *unid,
                                   struct gui_program *p,
                                   bool show_header)
{
	if (v->released) {
		return;
	}

	if (show_header && !header(name)) {
		return;
	}

	struct gui_widget_native_images *gwni = gui_var_views_ensure_native_images(v, unid);
	if (gwni == NULL) {
		return;
	}

	gui_widget_native_images_render(gwni, p);
}

void
gui_var_views_sink_to_background(struct gui_var_views *v, struct u_sink_debug *usd, struct gui_program *p)
{
	struct gui_record_window *rw = gui_var_views_ensure_sink(v, usd);
	if (rw == NULL) {
		return;
	}

	gui_window_record_to_background(rw, p);
}

void
gui_var_views_native_images_to_background(struct gui_var_views *v,
                                          struct u_native_images_debug *unid,
                                          struct gui_program *p)
{
	struct gui_widget_native_images *gwni = gui_var_views_ensure_native_images(v, unid);
	if (gwni == NULL) {
		return;
	}

	gui_widget_native_images_to_background(gwni, p);
}

void
gui_var_views_sink_to_background_rect(
    struct gui_var_views *v, struct u_sink_debug *usd, float min_x, float min_y, float max_x, float max_y)
{
	struct gui_record_window *rw = gui_var_views_ensure_sink(v, usd);
	if (rw == NULL) {
		return;
	}

	struct gui_ogl_texture *tex = rw->texture.ogl;
	if (tex == NULL) {
		return;
	}

	gui_ogl_sink_update(tex);

	gui_ogl_draw_background_rect( //
	    tex->w,                   // width
	    tex->h,                   // height
	    tex->id,                  // tex_id
	    rw->texture.rotate_180,   // rotate_180
	    false,                    // flip_y
	    min_x,                    // min_x
	    min_y,                    // min_y
	    max_x,                    // max_x
	    max_y);                   // max_y
}

bool
gui_var_views_get_sink_size(struct gui_var_views *v,
                            struct u_sink_debug *usd,
                            uint32_t *out_width,
                            uint32_t *out_height)
{
	struct gui_record_window *rw = gui_var_views_ensure_sink(v, usd);
	if (rw == NULL || rw->texture.ogl == NULL) {
		return false;
	}

	struct gui_ogl_texture *tex = rw->texture.ogl;
	if (tex->w == 0 || tex->h == 0) {
		return false;
	}

	*out_width = tex->w;
	*out_height = tex->h;

	return true;
}

void
gui_var_views_native_images_to_background_rect(
    struct gui_var_views *v, struct u_native_images_debug *unid, float min_x, float min_y, float max_x, float max_y)
{
	struct gui_widget_native_images *gwni = gui_var_views_ensure_native_images(v, unid);
	if (gwni == NULL || gwni->active_index == GUI_WIDGET_SWAPCHAIN_INVALID_INDEX) {
		return;
	}

	gui_ogl_draw_background_rect(           //
	    gwni->width,                        // width
	    gwni->height,                       // height
	    gwni->textures[gwni->active_index], // tex_id
	    false,                              // rotate_180
	    gwni->flip_y,                       // flip_y
	    min_x,                              // min_x
	    min_y,                              // min_y
	    max_x,                              // max_x
	    max_y);                             // max_y
}

void
gui_var_views_release(struct gui_var_views *v)
{
	// Stop the sinks from pushing frames to the record windows first.
	detach_sinks(v);

	for (uint32_t i = 0; i < v->rec_count; i++) {
		gui_window_record_close(&v->recs[i].rw);
		U_ZERO(&v->recs[i]);
	}
	v->rec_count = 0;

	for (uint32_t i = 0; i < ARRAY_SIZE(v->gwnis.records); i++) {
		struct gui_widget_native_images_record *r = &v->gwnis.records[i];
		if (r->ptr == NULL) {
			continue;
		}

		gui_widget_native_images_close(&r->gwni);
		r->ptr = NULL;
	}

	v->released = true;
}
