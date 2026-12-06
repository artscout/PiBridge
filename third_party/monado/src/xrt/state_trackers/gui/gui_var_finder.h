// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Finds u_var variables by root and element name.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#pragma once

#include "xrt/xrt_compiler.h"
#include "xrt/xrt_results.h"


#ifdef __cplusplus
extern "C" {
#endif

struct u_var_info;
struct u_var_root_info;

/*!
 * Finds variables by root and element name, roots are matched on their raw
 * name (without any number suffix) and elements on their name. The names are
 * registered once, then each visit sets the registered slots and calls the
 * registered callbacks for the variables that are found.
 *
 * @ingroup gui
 */
struct gui_var_finder;

/*!
 * Called each time the element is found during a visit.
 *
 * @param info  The found variable, only valid during this frame.
 * @param index How many times this root and element name pair has been found
 *              before during this visit, starting at 0.
 * @param priv  The pointer given at registration.
 *
 * @ingroup gui
 */
typedef void (*gui_var_finder_cb)(struct u_var_info *info, uint32_t index, void *priv);


/*!
 * Creates a new @ref gui_var_finder.
 *
 * @return XRT_SUCCESS on success.
 * @public @memberof gui_var_finder
 */
xrt_result_t
gui_var_finder_create(struct gui_var_finder **out_f);

/*!
 * @public @memberof gui_var_finder
 */
void
gui_var_finder_destroy(struct gui_var_finder **f_ptr);

/*!
 * Registers a slot that is set to the found variable, or NULL if not found.
 * If found multiple times during a visit the last one is kept.
 *
 * @public @memberof gui_var_finder
 */
void
gui_var_finder_add(struct gui_var_finder *f, const char *root, const char *name, struct u_var_info **slot);

/*!
 * Registers a callback that is called each time the variable is found.
 *
 * @public @memberof gui_var_finder
 */
void
gui_var_finder_add_cb(struct gui_var_finder *f, const char *root, const char *name, gui_var_finder_cb cb, void *priv);

/*!
 * Call before visiting, sets all slots to NULL and resets the found counts.
 *
 * @public @memberof gui_var_finder
 */
void
gui_var_finder_begin(struct gui_var_finder *f);

/*!
 * Call from the root enter visitor function.
 *
 * @public @memberof gui_var_finder
 */
void
gui_var_finder_on_root_enter(struct gui_var_finder *f, struct u_var_root_info *info);

/*!
 * Call from the element visitor function.
 *
 * @public @memberof gui_var_finder
 */
void
gui_var_finder_on_elem(struct gui_var_finder *f, struct u_var_info *info);

/*!
 * Call from the root exit visitor function.
 *
 * @public @memberof gui_var_finder
 */
void
gui_var_finder_on_root_exit(struct gui_var_finder *f, struct u_var_root_info *info);

/*!
 * Helper that calls begin and visits all variables, for scenes that don't
 * visit the variables themselves.
 *
 * @public @memberof gui_var_finder
 */
void
gui_var_finder_visit(struct gui_var_finder *f);


#ifdef __cplusplus
}
#endif
