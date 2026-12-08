/**************************************************************************/
/*  box2d_shape_2d.cpp                                                    */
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

#include "box2d_shape_2d.h"

#include "core/error/error_macros.h"

namespace {
constexpr float WORLD_BOUNDARY_HALF_SIZE = 1000.0f;
} //namespace

void Box2DShape2D::set_data(const Variant &p_data) {
	data = p_data;

	switch (type) {
		case PS2DE::SHAPE_WORLD_BOUNDARY: {
			ERR_FAIL_COND(p_data.get_type() != Variant::ARRAY);
			const Array arr = p_data;
			ERR_FAIL_COND(arr.size() != 2);
			boundary_normal = arr[0];
			boundary_distance = arr[1];
			if (boundary_normal.is_zero_approx()) {
				boundary_normal = Vector2(0, -1);
			}
			boundary_normal = boundary_normal.normalized();
		} break;
		case PS2DE::SHAPE_SEPARATION_RAY: {
			const Dictionary d = p_data;
			ERR_FAIL_COND(!d.has("length"));
			ray_length = d["length"];
			ray_slide_on_slope = d.has("slide_on_slope") ? bool(d["slide_on_slope"]) : true;
		} break;
		case PS2DE::SHAPE_SEGMENT: {
			ERR_FAIL_COND(p_data.get_type() != Variant::RECT2);
			const Rect2 r = p_data;
			segment_a = r.position;
			segment_b = r.size;
		} break;
		case PS2DE::SHAPE_CIRCLE: {
			radius = p_data;
		} break;
		case PS2DE::SHAPE_RECTANGLE: {
			half_extents = ((Vector2)p_data).abs();
		} break;
		case PS2DE::SHAPE_CAPSULE: {
			ERR_FAIL_COND(p_data.get_type() != Variant::ARRAY && p_data.get_type() != Variant::VECTOR2);
			if (p_data.get_type() == Variant::ARRAY) {
				const Array arr = p_data;
				ERR_FAIL_COND(arr.size() != 2);
				height = arr[0];
				radius = arr[1];
			} else {
				const Vector2 p = p_data;
				radius = p.x;
				height = p.y;
			}
		} break;
		case PS2DE::SHAPE_CONVEX_POLYGON: {
			points = p_data;
			ERR_FAIL_COND(points.size() < 3);
		} break;
		case PS2DE::SHAPE_CONCAVE_POLYGON: {
			segments = p_data;
			ERR_FAIL_COND(segments.size() % 2 != 0);
		} break;
		default: {
			ERR_FAIL_MSG("Box2D physics: unhandled shape type in `set_data()`.");
		} break;
	}
}

Variant Box2DShape2D::get_data() const {
	return data;
}

bool Box2DShape2D::is_convex() const {
	switch (type) {
		case PS2DE::SHAPE_CIRCLE:
		case PS2DE::SHAPE_RECTANGLE:
		case PS2DE::SHAPE_CAPSULE:
		case PS2DE::SHAPE_CONVEX_POLYGON:
		case PS2DE::SHAPE_SEGMENT:
			return true;
		default:
			return false;
	}
}

bool Box2DShape2D::has_collision_geometry() const {
	switch (type) {
		case PS2DE::SHAPE_SEPARATION_RAY:
		case PS2DE::SHAPE_CUSTOM:
			return false;
		default:
			return true;
	}
}

bool Box2DShape2D::build_proxy(LocalVector<b2Vec2> &r_points, float &r_radius) const {
	r_points.clear();
	r_radius = 0.0f;

	switch (type) {
		case PS2DE::SHAPE_CIRCLE: {
			r_points.push_back(b2Vec2{ 0.0f, 0.0f });
			r_radius = (float)radius;
		} break;
		case PS2DE::SHAPE_CAPSULE: {
			const real_t half_segment = MAX(real_t(0.0), height * 0.5 - radius);
			r_points.push_back(b2Vec2{ 0.0f, (float)-half_segment });
			r_points.push_back(b2Vec2{ 0.0f, (float)half_segment });
			r_radius = (float)radius;
		} break;
		case PS2DE::SHAPE_RECTANGLE: {
			r_points.push_back(b2Vec2{ (float)-half_extents.x, (float)-half_extents.y });
			r_points.push_back(b2Vec2{ (float)half_extents.x, (float)-half_extents.y });
			r_points.push_back(b2Vec2{ (float)half_extents.x, (float)half_extents.y });
			r_points.push_back(b2Vec2{ (float)-half_extents.x, (float)half_extents.y });
		} break;
		case PS2DE::SHAPE_SEGMENT: {
			r_points.push_back(Box2DTypes::to_vec2(segment_a));
			r_points.push_back(Box2DTypes::to_vec2(segment_b));
		} break;
		case PS2DE::SHAPE_CONVEX_POLYGON: {
			if (points.size() < 3 || points.size() > (int)B2_MAX_POLYGON_VERTICES) {
				return false;
			}
			for (int i = 0; i < points.size(); i++) {
				r_points.push_back(Box2DTypes::to_vec2(points[i]));
			}
		} break;
		default:
			return false;
	}

	return r_points.size() > 0;
}

void Box2DShape2D::create_native_shapes(b2BodyId p_body, const Transform2D &p_local, const b2SurfaceMaterial &p_material, const b2Filter &p_filter, bool p_sensor, LocalVector<b2ShapeId> &r_shapes) const {
	b2ShapeDef def = b2DefaultShapeDef();
	def.material = p_material;
	def.density = 1.0f;
	def.filter = p_filter;
	def.isSensor = p_sensor;
	def.enableSensorEvents = true;
	def.enableContactEvents = false;
	def.enableHitEvents = false;
	def.enableCustomFiltering = true;
	def.updateBodyMass = false;

	switch (type) {
		case PS2DE::SHAPE_CIRCLE: {
			b2Circle circle;
			circle.center = Box2DTypes::to_vec2(p_local.get_origin());
			circle.radius = (float)radius;
			r_shapes.push_back(b2CreateCircleShape(p_body, &def, &circle));
		} break;
		case PS2DE::SHAPE_CAPSULE: {
			const real_t half_segment = MAX(real_t(0.0), height * 0.5 - radius);
			b2Capsule capsule;
			capsule.center1 = Box2DTypes::to_vec2(p_local.xform(Vector2(0, -half_segment)));
			capsule.center2 = Box2DTypes::to_vec2(p_local.xform(Vector2(0, half_segment)));
			capsule.radius = (float)radius;
			r_shapes.push_back(b2CreateCapsuleShape(p_body, &def, &capsule));
		} break;
		case PS2DE::SHAPE_SEGMENT: {
			b2Segment segment;
			segment.point1 = Box2DTypes::to_vec2(p_local.xform(segment_a));
			segment.point2 = Box2DTypes::to_vec2(p_local.xform(segment_b));
			r_shapes.push_back(b2CreateSegmentShape(p_body, &def, &segment));
		} break;
		case PS2DE::SHAPE_RECTANGLE: {
			b2Polygon polygon = b2MakeOffsetBox((float)half_extents.x, (float)half_extents.y, Box2DTypes::to_vec2(p_local.get_origin()), Box2DTypes::to_rot(p_local.get_rotation()));
			r_shapes.push_back(b2CreatePolygonShape(p_body, &def, &polygon));
		} break;
		case PS2DE::SHAPE_CONVEX_POLYGON: {
			const int count = points.size();
			if (count < 3 || count > B2_MAX_POLYGON_VERTICES) {
				WARN_PRINT_ONCE(vformat("Box2D physics: convex shapes support 3 to %d vertices; the shape is ignored.", (int)B2_MAX_POLYGON_VERTICES));
				break;
			}
			LocalVector<b2Vec2> vertices;
			vertices.resize(count);
			for (int i = 0; i < count; i++) {
				vertices[i] = Box2DTypes::to_vec2(points[i]);
			}
			const b2Hull hull = b2ComputeHull(vertices.ptr(), count);
			if (hull.count < 3) {
				WARN_PRINT_ONCE("Box2D physics: degenerate convex polygon; the shape is ignored.");
				break;
			}
			const b2Polygon polygon = b2MakeOffsetPolygon(&hull, Box2DTypes::to_vec2(p_local.get_origin()), Box2DTypes::to_rot(p_local.get_rotation()));
			r_shapes.push_back(b2CreatePolygonShape(p_body, &def, &polygon));
		} break;
		case PS2DE::SHAPE_CONCAVE_POLYGON: {
			for (int i = 0; i + 1 < segments.size(); i += 2) {
				b2Segment segment;
				segment.point1 = Box2DTypes::to_vec2(p_local.xform(segments[i]));
				segment.point2 = Box2DTypes::to_vec2(p_local.xform(segments[i + 1]));
				r_shapes.push_back(b2CreateSegmentShape(p_body, &def, &segment));
			}
		} break;
		case PS2DE::SHAPE_WORLD_BOUNDARY: {
			// Box2D has no infinite plane. Use a large oriented box whose top face lies on
			// the Godot plane.
			const float half_size = WORLD_BOUNDARY_HALF_SIZE;
			const real_t rotation = Math::atan2(-boundary_normal.x, boundary_normal.y);
			const Vector2 center = boundary_normal * (boundary_distance - half_size);
			b2Polygon polygon = b2MakeOffsetBox(half_size, half_size, Box2DTypes::to_vec2(p_local.xform(center)), Box2DTypes::to_rot(p_local.get_rotation() + rotation));
			r_shapes.push_back(b2CreatePolygonShape(p_body, &def, &polygon));
		} break;
		default:
			break;
	}
}

Rect2 Box2DShape2D::get_local_aabb() const {
	switch (type) {
		case PS2DE::SHAPE_CIRCLE:
			return Rect2(Vector2(-radius, -radius), Vector2(radius, radius) * 2.0f);
		case PS2DE::SHAPE_CAPSULE:
			return Rect2(Vector2(-radius, -height * 0.5), Vector2(radius * 2.0, height));
		case PS2DE::SHAPE_RECTANGLE:
			return Rect2(-half_extents, half_extents * 2.0f);
		case PS2DE::SHAPE_SEGMENT: {
			Rect2 aabb(segment_a, Vector2());
			aabb.expand_to(segment_b);
			return aabb;
		}
		case PS2DE::SHAPE_SEPARATION_RAY:
			return Rect2(Vector2(0, 0), Vector2(0.001, ray_length));
		case PS2DE::SHAPE_CONVEX_POLYGON: {
			if (points.is_empty()) {
				return Rect2();
			}
			Rect2 aabb(points[0], Vector2());
			for (int i = 1; i < points.size(); i++) {
				aabb.expand_to(points[i]);
			}
			return aabb;
		}
		case PS2DE::SHAPE_CONCAVE_POLYGON: {
			if (segments.is_empty()) {
				return Rect2();
			}
			Rect2 aabb(segments[0], Vector2());
			for (int i = 1; i < segments.size(); i++) {
				aabb.expand_to(segments[i]);
			}
			return aabb;
		}
		case PS2DE::SHAPE_WORLD_BOUNDARY:
			return Rect2(Vector2(-WORLD_BOUNDARY_HALF_SIZE, -WORLD_BOUNDARY_HALF_SIZE), Vector2(WORLD_BOUNDARY_HALF_SIZE * 2.0f, WORLD_BOUNDARY_HALF_SIZE * 2.0f));
		default:
			return Rect2();
	}
}
