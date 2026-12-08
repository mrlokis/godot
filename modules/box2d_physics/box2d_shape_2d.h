/**************************************************************************/
/*  box2d_shape_2d.h                                                      */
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

#include "box2d_types.h"

#include "core/math/rect2.h"
#include "core/templates/local_vector.h"
#include "core/templates/rid.h"
#include "core/variant/variant.h"
#include "servers/physics_2d/physics_server_2d_enums.h"

class Box2DShape2D {
public:
	Box2DShape2D() = default;

	RID rid;
	PS2DE::ShapeType type = PS2DE::SHAPE_CUSTOM;
	real_t custom_solver_bias = 0.0;

	// Primitive parameters.
	real_t radius = 0.0;
	real_t height = 0.0;
	Vector2 half_extents;
	Vector2 segment_a;
	Vector2 segment_b;
	Vector2 boundary_normal = Vector2(0, -1);
	real_t boundary_distance = 0.0;
	real_t ray_length = 0.0;
	bool ray_slide_on_slope = true;
	Vector<Vector2> points;
	Vector<Vector2> segments;

	void set_data(const Variant &p_data);
	Variant get_data() const;

	bool is_convex() const;
	bool has_collision_geometry() const;

	// Fills a Box2D query proxy (at most B2_MAX_POLYGON_VERTICES points).
	bool build_proxy(LocalVector<b2Vec2> &r_points, float &r_radius) const;

	// Creates the native Box2D shape(s) for one body/area instance. A concave shape may
	// produce one segment shape per Godot segment.
	void create_native_shapes(b2BodyId p_body, const Transform2D &p_local, const b2SurfaceMaterial &p_material, const b2Filter &p_filter, bool p_sensor, LocalVector<b2ShapeId> &r_shapes) const;

	Rect2 get_local_aabb() const;

private:
	Variant data;
};
