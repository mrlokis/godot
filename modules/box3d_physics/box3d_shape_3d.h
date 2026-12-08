/**************************************************************************/
/*  box3d_shape_3d.h                                                      */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#pragma once

#include "box3d_types.h"

#include "core/math/aabb.h"
#include "core/math/plane.h"
#include "core/templates/local_vector.h"
#include "core/templates/rid.h"
#include "core/variant/variant.h"
#include "servers/physics_3d/physics_server_3d_enums.h"

class Box3DShape3D {
public:
	Box3DShape3D() = default;
	~Box3DShape3D();

	RID rid;
	PS3DE::ShapeType type = PS3DE::SHAPE_CUSTOM;

	real_t margin = 0.04;
	real_t solver_bias = 0.0;

	// Primitive parameters.
	real_t radius = 0.0;
	real_t height = 0.0;
	Vector3 half_extents;
	Plane boundary_plane;
	real_t ray_length = 0.0;
	bool ray_slide_on_slope = true;
	Vector<Vector3> points;
	Vector<Vector3> faces;
	bool backface_collision = false;

	// Height maps are converted to a triangle mesh because Box3D height fields are
	// corner-anchored and cannot be transformed.
	Vector<real_t> heightmap_heights;
	int heightmap_width = 0;
	int heightmap_depth = 0;

	// Native Box3D geometry. Immutable once built and shared by every body/area that uses
	// this shape.
	b3HullData *hull = nullptr;
	b3MeshData *mesh = nullptr;
	b3HeightFieldData *height_field = nullptr;

	void set_data(const Variant &p_data);
	Variant get_data() const;

	// Rebuilds the native geometry from the stored data, and destroys any previous one.
	void rebuild();

	// Whether the shape can be cast/overlapped through a `b3ShapeProxy`.
	bool is_convex() const;
	bool has_collision_geometry() const;

	// Fills `r_points` with the shape-local proxy points, and `r_radius` with the proxy
	// radius. Returns false when the shape cannot be represented by a proxy.
	bool build_proxy(LocalVector<b3Vec3> &r_points, float &r_radius) const;

	// Computes the shape-local AABB of the native geometry, excluding the margin.
	AABB get_local_aabb() const;

private:
	Variant data;
};
