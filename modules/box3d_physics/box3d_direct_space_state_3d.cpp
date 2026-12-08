/**************************************************************************/
/*  box3d_direct_space_state_3d.cpp                                       */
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

#include "box3d_direct_space_state_3d.h"

#include "box3d_physics_server_3d.h"

#include "core/error/error_macros.h"

namespace {

template <typename T>
bool _accepts_object(const Box3DCollisionObject3D *p_object, const T &p_parameters) {
	if (p_object == nullptr) {
		return false;
	}
	if (p_parameters.exclude.has(p_object->rid)) {
		return false;
	}
	if (p_object->is_area()) {
		if (!p_parameters.collide_with_areas) {
			return false;
		}
	} else {
		if (!p_parameters.collide_with_bodies) {
			return false;
		}
	}
	if ((p_parameters.collision_mask & p_object->collision_layer) == 0) {
		return false;
	}
	return true;
}

struct RayCastContext {
	const Box3DPhysicsDirectSpaceState3D *state = nullptr;
	const PS3DT::RayParameters *parameters = nullptr;
	bool hit = false;
	real_t fraction = 1.0;
	b3ShapeId shape_id = { -1, 0, 0 };
	Vector3 point;
	Vector3 normal;
	int triangle_index = -1;
};

struct OverlapContext {
	const Box3DPhysicsDirectSpaceState3D *state = nullptr;
	const PS3DT::ShapeParameters *parameters = nullptr;
	PS3DT::ShapeResult *results = nullptr;
	int max_results = 0;
	int result_count = 0;
};

struct ShapeCastContext {
	const Box3DPhysicsDirectSpaceState3D *state = nullptr;
	const PS3DT::ShapeParameters *parameters = nullptr;
	bool hit = false;
	real_t fraction = 1.0;
	b3ShapeId shape_id = { -1, 0, 0 };
	Vector3 point;
	Vector3 normal;
	int triangle_index = -1;
};

float _ray_cast_callback(b3ShapeId p_shape_id, b3Pos p_point, b3Vec3 p_normal, float p_fraction, uint64_t, int p_triangle_index, int, void *p_context) {
	RayCastContext *context = (RayCastContext *)p_context;
	Box3DCollisionObject3D *object = context->state->_object_from_shape(p_shape_id);
	if (!_accepts_object(object, *context->parameters)) {
		return -1.0f;
	}

	// Box3D reports an initial overlap as a zero-fraction hit with a zero normal. Ignore it
	// here; `hit_from_inside` is handled separately by the caller.
	if (p_fraction <= 0.0f) {
		return -1.0f;
	}

	if (object->is_body() && object->ray_pickable == false) {
		// Bodies are pickable by default; only reject when explicitly disabled.
		return -1.0f;
	}

	if (!context->hit || p_fraction < context->fraction) {
		context->hit = true;
		context->fraction = p_fraction;
		context->shape_id = p_shape_id;
		context->point = Box3DTypes::from_pos(p_point);
		context->normal = Box3DTypes::from_vec3(p_normal);
		context->triangle_index = p_triangle_index;
	}

	return p_fraction;
}

bool _overlap_callback(b3ShapeId p_shape_id, void *p_context) {
	OverlapContext *context = (OverlapContext *)p_context;
	Box3DCollisionObject3D *object = context->state->_object_from_shape(p_shape_id);
	if (!_accepts_object(object, *context->parameters)) {
		return true;
	}

	Box3DShapeInstance *instance = object->find_shape_instance(p_shape_id);
	if (instance == nullptr) {
		return true;
	}

	if (context->result_count < context->max_results) {
		if (context->results != nullptr) {
			PS3DT::ShapeResult &result = context->results[context->result_count];
			result.rid = object->rid;
			result.collider_id = object->instance_id;
			result.shape = instance->index;
		}
		context->result_count++;
	}

	return context->result_count < context->max_results;
}

float _shape_cast_callback(b3ShapeId p_shape_id, b3Pos p_point, b3Vec3 p_normal, float p_fraction, uint64_t, int p_triangle_index, int, void *p_context) {
	ShapeCastContext *context = (ShapeCastContext *)p_context;
	Box3DCollisionObject3D *object = context->state->_object_from_shape(p_shape_id);
	if (!_accepts_object(object, *context->parameters)) {
		return -1.0f;
	}

	if (!context->hit || p_fraction < context->fraction) {
		context->hit = true;
		context->fraction = p_fraction;
		context->shape_id = p_shape_id;
		context->point = Box3DTypes::from_pos(p_point);
		context->normal = Box3DTypes::from_vec3(p_normal);
		context->triangle_index = p_triangle_index;
	}

	return p_fraction;
}

b3QueryFilter _make_query_filter(uint32_t p_collision_mask) {
	b3QueryFilter filter = b3DefaultQueryFilter();
	// Box3D requires both directions of the two-way category/mask test to pass for queries.
	// The query has no layer of its own, so it presents as matching every shape category and
	// only filters through the caller's collision mask.
	filter.categoryBits = UINT64_MAX;
	filter.maskBits = p_collision_mask;
	return filter;
}

} //namespace

bool Box3DPhysicsDirectSpaceState3D::_check_stepping(const char *p_method) const {
	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_COND_V_MSG(space->stepping, false, vformat("Box3D physics: '%s' must not be called while the physics space is being stepped.", p_method));
	return true;
}

Box3DCollisionObject3D *Box3DPhysicsDirectSpaceState3D::_object_from_shape(b3ShapeId p_shape_id) const {
	if (!b3Shape_IsValid(p_shape_id)) {
		return nullptr;
	}
	Box3DShapeInstance *instance = (Box3DShapeInstance *)b3Shape_GetUserData(p_shape_id);
	return instance != nullptr ? instance->owner : nullptr;
}

bool Box3DPhysicsDirectSpaceState3D::build_proxy(RID p_shape, const Transform3D &p_transform, LocalVector<b3Vec3> &r_points, float &r_radius) const {
	ERR_FAIL_NULL_V(space, false);
	Box3DShape3D *shape = space->server->get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, false);

	LocalVector<b3Vec3> local_points;
	if (!shape->build_proxy(local_points, r_radius)) {
		return false;
	}

	r_points.clear();
	r_points.resize(local_points.size());
	for (uint32_t i = 0; i < local_points.size(); i++) {
		r_points[i] = Box3DTypes::to_vec3(p_transform.basis.xform(Box3DTypes::from_vec3(local_points[i])));
	}
	return true;
}

bool Box3DPhysicsDirectSpaceState3D::accepts(const PS3DT::RayParameters &p_parameters, const Box3DCollisionObject3D *p_object) const {
	return _accepts_object(p_object, p_parameters);
}

bool Box3DPhysicsDirectSpaceState3D::accepts(const PS3DT::ShapeParameters &p_parameters, const Box3DCollisionObject3D *p_object) const {
	return _accepts_object(p_object, p_parameters);
}

bool Box3DPhysicsDirectSpaceState3D::intersect_ray(const PS3DT::RayParameters &p_parameters, PS3DT::RayResult &r_result) {
	if (!_check_stepping("intersect_ray")) {
		return false;
	}

	RayCastContext context;
	context.state = this;
	context.parameters = &p_parameters;

	const Vector3 from = p_parameters.from;
	const Vector3 to = p_parameters.to;
	const Vector3 translation = to - from;

	if (p_parameters.hit_from_inside) {
		// Box3D ignores rays that start inside geometry, so test the start point
		// separately when the query asks for inside hits.
		const real_t probe_radius = 0.001;
		b3ShapeProxy probe_proxy;
		b3Vec3 probe_point = Box3DTypes::to_vec3(Vector3());
		probe_proxy.points = &probe_point;
		probe_proxy.count = 1;
		probe_proxy.radius = (float)probe_radius;

		PS3DT::ShapeParameters shape_parameters;
		shape_parameters.transform = Transform3D(Basis(), from);
		shape_parameters.margin = 0.0;
		shape_parameters.exclude = p_parameters.exclude;
		shape_parameters.collision_mask = p_parameters.collision_mask;
		shape_parameters.collide_with_bodies = p_parameters.collide_with_bodies;
		shape_parameters.collide_with_areas = p_parameters.collide_with_areas;

		OverlapContext probe_context;
		probe_context.state = this;
		probe_context.parameters = &shape_parameters;
		probe_context.max_results = 1;
		PS3DT::ShapeResult probe_result;
		probe_context.results = &probe_result;

		b3World_OverlapShape(space->get_world(), Box3DTypes::to_pos(from), &probe_proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &probe_context);
		if (probe_context.result_count > 0) {
			r_result.position = from;
			r_result.normal = Vector3();
			r_result.rid = probe_result.rid;
			r_result.collider_id = probe_result.collider_id;
			r_result.shape = probe_result.shape;
			r_result.face_index = -1;
			return true;
		}
	}

	b3World_CastRay(space->get_world(), Box3DTypes::to_pos(from), Box3DTypes::to_vec3(translation), _make_query_filter(p_parameters.collision_mask), &_ray_cast_callback, &context);

	if (!context.hit) {
		return false;
	}

	r_result.position = context.point;
	r_result.normal = p_parameters.hit_back_faces ? context.normal : context.normal;
	r_result.rid = _object_from_shape(context.shape_id) != nullptr ? _object_from_shape(context.shape_id)->rid : RID();
	r_result.collider_id = _object_from_shape(context.shape_id) != nullptr ? _object_from_shape(context.shape_id)->instance_id : ObjectID();
	Box3DShapeInstance *instance = _object_from_shape(context.shape_id) != nullptr ? _object_from_shape(context.shape_id)->find_shape_instance(context.shape_id) : nullptr;
	r_result.shape = instance != nullptr ? instance->index : 0;
	r_result.face_index = p_parameters.hit_back_faces ? context.triangle_index : -1;

	return true;
}

int Box3DPhysicsDirectSpaceState3D::intersect_point(const PS3DT::PointParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) {
	ERR_FAIL_NULL_V(space, 0);
	ERR_FAIL_COND_V_MSG(space->stepping, 0, "Box3D physics: 'intersect_point' must not be called while the physics space is being stepped.");
	ERR_FAIL_COND_V(p_result_max <= 0, 0);

	PS3DT::ShapeParameters shape_parameters;
	shape_parameters.transform = Transform3D(Basis(), p_parameters.position);
	shape_parameters.exclude = p_parameters.exclude;
	shape_parameters.collision_mask = p_parameters.collision_mask;
	shape_parameters.collide_with_bodies = p_parameters.collide_with_bodies;
	shape_parameters.collide_with_areas = p_parameters.collide_with_areas;

	const real_t radius = 0.001;
	b3ShapeProxy proxy;
	b3Vec3 point = Box3DTypes::to_vec3(Vector3());
	proxy.points = &point;
	proxy.count = 1;
	proxy.radius = (float)radius;

	OverlapContext context;
	context.state = this;
	context.parameters = &shape_parameters;
	context.results = r_results;
	context.max_results = p_result_max;

	b3World_OverlapShape(space->get_world(), Box3DTypes::to_pos(p_parameters.position), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &context);

	return context.result_count;
}

int Box3DPhysicsDirectSpaceState3D::intersect_shape(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) {
	ERR_FAIL_NULL_V(space, 0);
	ERR_FAIL_COND_V_MSG(space->stepping, 0, "Box3D physics: 'intersect_shape' must not be called while the physics space is being stepped.");
	ERR_FAIL_COND_V(p_result_max <= 0, 0);

	LocalVector<b3Vec3> points;
	float radius = 0.0f;
	if (!build_proxy(p_parameters.shape_rid, p_parameters.transform, points, radius)) {
		return 0;
	}

	b3ShapeProxy proxy;
	proxy.points = points.ptr();
	proxy.count = points.size();
	proxy.radius = radius + (float)p_parameters.margin;

	OverlapContext context;
	context.state = this;
	context.parameters = &p_parameters;
	context.results = r_results;
	context.max_results = p_result_max;

	b3World_OverlapShape(space->get_world(), Box3DTypes::to_pos(p_parameters.transform.origin), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &context);

	return context.result_count;
}

bool Box3DPhysicsDirectSpaceState3D::cast_motion(const PS3DT::ShapeParameters &p_parameters, real_t &p_closest_safe, real_t &p_closest_unsafe, PS3DT::ShapeRestInfo *r_info) {
	p_closest_safe = 1.0;
	p_closest_unsafe = 1.0;

	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_COND_V_MSG(space->stepping, false, "Box3D physics: 'cast_motion' must not be called while the physics space is being stepped.");
	ERR_FAIL_COND_V_MSG(r_info != nullptr, false, "Box3D physics: 'cast_motion' does not support a rest info result.");

	LocalVector<b3Vec3> points;
	float radius = 0.0f;
	if (!build_proxy(p_parameters.shape_rid, p_parameters.transform, points, radius)) {
		return false;
	}

	b3ShapeProxy proxy;
	proxy.points = points.ptr();
	proxy.count = points.size();
	proxy.radius = radius + (float)p_parameters.margin;

	// Detect an initial overlap: Box3D shape casts ignore shapes the cast starts inside.
	{
		OverlapContext overlap_context;
		overlap_context.state = this;
		overlap_context.parameters = &p_parameters;
		overlap_context.max_results = 1;

		if (b3World_OverlapShape(space->get_world(), Box3DTypes::to_pos(p_parameters.transform.origin), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &overlap_context).leafVisits >= 0 && overlap_context.result_count > 0) {
			p_closest_safe = 0.0;
			p_closest_unsafe = 0.0;
			return true;
		}
	}

	ShapeCastContext context;
	context.state = this;
	context.parameters = &p_parameters;

	b3World_CastShape(space->get_world(), Box3DTypes::to_pos(p_parameters.transform.origin), &proxy, Box3DTypes::to_vec3(p_parameters.motion), _make_query_filter(p_parameters.collision_mask), &_shape_cast_callback, &context);

	p_closest_unsafe = context.hit ? context.fraction : 1.0;
	p_closest_safe = context.hit ? MAX(real_t(0.0), context.fraction - 0.001) : 1.0;

	return true;
}

bool Box3DPhysicsDirectSpaceState3D::collide_shape(const PS3DT::ShapeParameters &p_parameters, Vector3 *r_results, int p_result_max, int &r_result_count) {
	r_result_count = 0;

	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_COND_V_MSG(space->stepping, false, "Box3D physics: 'collide_shape' must not be called while the physics space is being stepped.");

	if (p_result_max <= 0) {
		return false;
	}

	LocalVector<b3Vec3> points;
	float radius = 0.0f;
	if (!build_proxy(p_parameters.shape_rid, p_parameters.transform, points, radius)) {
		return false;
	}

	b3ShapeProxy proxy;
	proxy.points = points.ptr();
	proxy.count = points.size();
	proxy.radius = radius + (float)p_parameters.margin;

	LocalVector<PS3DT::ShapeResult> hits;
	hits.resize(p_result_max / 2 > 0 ? p_result_max / 2 : 1);

	OverlapContext context;
	context.state = this;
	context.parameters = &p_parameters;
	context.results = hits.ptr();
	context.max_results = hits.size();

	b3World_OverlapShape(space->get_world(), Box3DTypes::to_pos(p_parameters.transform.origin), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &context);

	for (int i = 0; i < context.result_count && r_result_count + 1 < p_result_max; i++) {
		Box3DCollisionObject3D *object = space->server->get_collision_object(hits[i].rid);
		if (object == nullptr) {
			continue;
		}
		const Transform3D object_transform = object->get_transform();
		r_results[r_result_count++] = p_parameters.transform.origin;
		r_results[r_result_count++] = object_transform.origin;
	}

	return context.result_count > 0;
}

bool Box3DPhysicsDirectSpaceState3D::rest_info(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeRestInfo *r_info) {
	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_NULL_V(r_info, false);
	ERR_FAIL_COND_V_MSG(space->stepping, false, "Box3D physics: 'rest_info' must not be called while the physics space is being stepped.");

	LocalVector<b3Vec3> points;
	float radius = 0.0f;
	if (!build_proxy(p_parameters.shape_rid, p_parameters.transform, points, radius)) {
		return false;
	}

	b3ShapeProxy proxy;
	proxy.points = points.ptr();
	proxy.count = points.size();
	proxy.radius = radius + (float)p_parameters.margin;

	PS3DT::ShapeResult hit;
	OverlapContext context;
	context.state = this;
	context.parameters = &p_parameters;
	context.results = &hit;
	context.max_results = 1;

	b3World_OverlapShape(space->get_world(), Box3DTypes::to_pos(p_parameters.transform.origin), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &context);

	if (context.result_count == 0) {
		return false;
	}

	Box3DCollisionObject3D *object = space->server->get_collision_object(hit.rid);
	ERR_FAIL_NULL_V(object, false);

	Box3DShapeInstance *instance = object->find_shape_instance_by_index(hit.shape);
	Vector3 closest = object->get_transform().origin;
	if (instance != nullptr && instance->has_native_shape()) {
		closest = Box3DTypes::from_vec3(b3Shape_GetClosestPoint(instance->native_id, Box3DTypes::to_vec3(p_parameters.transform.origin)));
	}

	r_info->rid = object->rid;
	r_info->collider_id = object->instance_id;
	r_info->shape = hit.shape;
	r_info->point = closest;
	r_info->normal = (p_parameters.transform.origin - closest).normalized();
	if (object->is_body()) {
		Box3DBody3D *body = static_cast<Box3DBody3D *>(object);
		r_info->linear_velocity = Box3DTypes::from_vec3(b3Body_GetWorldPointVelocity(body->body_id, Box3DTypes::to_pos(closest)));
	}

	return true;
}

Vector3 Box3DPhysicsDirectSpaceState3D::get_closest_point_to_object_volume(RID p_object, const Vector3 p_point) const {
	ERR_FAIL_NULL_V(space, p_point);

	Box3DCollisionObject3D *object = space->server->get_collision_object(p_object);
	ERR_FAIL_NULL_V(object, p_point);

	for (Box3DShapeInstance *instance : object->shape_instances) {
		if (instance->has_native_shape()) {
			return Box3DTypes::from_vec3(b3Shape_GetClosestPoint(instance->native_id, Box3DTypes::to_vec3(p_point)));
		}
	}

	return p_point;
}
