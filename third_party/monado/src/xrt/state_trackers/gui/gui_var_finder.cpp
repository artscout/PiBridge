// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Finds u_var variables by root and element name.
 * @author Jakob Bornecrantz <tbornecrantz@nvidia.com>
 * @ingroup gui
 */

#include "util/u_var.h"

#include "glue/g_catch_guard.hpp"

#include "gui_var_finder.h"

#include <cassert>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>


/*
 *
 * Structs and defines.
 *
 */

namespace {

//! Allows looking up with a std::string_view without creating a std::string.
struct string_view_hash
{
	using is_transparent = void;

	size_t
	operator()(std::string_view str) const noexcept
	{
		return std::hash<std::string_view>{}(str);
	}
};

template <typename T> using string_map = std::unordered_map<std::string, T, string_view_hash, std::equal_to<>>;

struct binding
{
	//! Either a slot is set...
	struct u_var_info **slot;

	//! ...or a callback.
	gui_var_finder_cb cb;
	void *priv;

	//! Times found during this visit.
	uint32_t found;
};

using elem_map = string_map<std::vector<binding>>;

} // namespace

struct gui_var_finder
{
	//! Root raw name to element name to bindings.
	string_map<elem_map> roots;

	//! Elements of the root being visited, null if no bindings for it.
	elem_map *current = nullptr;
};


/*
 *
 * Helpers.
 *
 */

static void
add_binding(struct gui_var_finder *f, const char *root, const char *name, const binding &b)
{
	f->roots[root][name].push_back(b);
}

static void
visit_on_root_enter(struct u_var_root_info *info, void *priv)
{
	gui_var_finder_on_root_enter(static_cast<struct gui_var_finder *>(priv), info);
}

static void
visit_on_elem(struct u_var_info *info, void *priv)
{
	gui_var_finder_on_elem(static_cast<struct gui_var_finder *>(priv), info);
}

static void
visit_on_root_exit(struct u_var_root_info *info, void *priv)
{
	gui_var_finder_on_root_exit(static_cast<struct gui_var_finder *>(priv), info);
}


/*
 *
 * 'Exported' functions.
 *
 */

extern "C" xrt_result_t
gui_var_finder_create(struct gui_var_finder **out_f)
try {
	*out_f = new gui_var_finder();

	return XRT_SUCCESS;
}
G_CATCH_GUARDS

extern "C" void
gui_var_finder_destroy(struct gui_var_finder **f_ptr)
try {
	struct gui_var_finder *f = *f_ptr;
	if (f == nullptr) {
		return;
	}

	delete f;
	*f_ptr = nullptr;
}
G_CATCH_GUARDS_VOID

extern "C" void
gui_var_finder_add(struct gui_var_finder *f, const char *root, const char *name, struct u_var_info **slot)
try {
	assert(slot != nullptr);
	add_binding(f, root, name, binding{slot, nullptr, nullptr, 0});
}
G_CATCH_GUARDS_VOID

extern "C" void
gui_var_finder_add_cb(struct gui_var_finder *f, const char *root, const char *name, gui_var_finder_cb cb, void *priv)
try {
	assert(cb != nullptr);
	add_binding(f, root, name, binding{nullptr, cb, priv, 0});
}
G_CATCH_GUARDS_VOID

extern "C" void
gui_var_finder_begin(struct gui_var_finder *f)
try {
	for (auto &[root, elems] : f->roots) {
		for (auto &[name, bindings] : elems) {
			for (binding &b : bindings) {
				if (b.slot != nullptr) {
					*b.slot = nullptr;
				}
				b.found = 0;
			}
		}
	}

	f->current = nullptr;
}
G_CATCH_GUARDS_VOID

extern "C" void
gui_var_finder_on_root_enter(struct gui_var_finder *f, struct u_var_root_info *info)
try {
	auto it = f->roots.find(std::string_view(info->raw_name));
	f->current = it != f->roots.end() ? &it->second : nullptr;
}
G_CATCH_GUARDS_VOID

extern "C" void
gui_var_finder_on_elem(struct gui_var_finder *f, struct u_var_info *info)
try {
	if (f->current == nullptr) {
		return;
	}

	auto it = f->current->find(std::string_view(info->name));
	if (it == f->current->end()) {
		return;
	}

	for (binding &b : it->second) {
		if (b.slot != nullptr) {
			*b.slot = info;
		} else {
			b.cb(info, b.found, b.priv);
		}
		b.found++;
	}
}
G_CATCH_GUARDS_VOID

extern "C" void
gui_var_finder_on_root_exit(struct gui_var_finder *f, struct u_var_root_info *info)
try {
	f->current = nullptr;
}
G_CATCH_GUARDS_VOID

extern "C" void
gui_var_finder_visit(struct gui_var_finder *f)
try {
	gui_var_finder_begin(f);
	u_var_visit(visit_on_root_enter, visit_on_root_exit, visit_on_elem, f);
}
G_CATCH_GUARDS_VOID
