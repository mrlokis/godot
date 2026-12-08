/**************************************************************************/
/*  box2d_direct_space_state_2d.cpp                                       */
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

#include "box2d_direct_space_state_2d.h"

#include "box2d_physics_server_2d.h"

#include "core/error/error_macros.h"

namespace {

template <typename T>
bool _accepts_object(const Box2DCollisionObject2D *p_object, const T &p_parameters) {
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

b2QueryFilter _make_query_filter(uint32_t p_collision_mask) {
	b2QueryFilter filter = b2DefaultQueryFilter();
	filter.categoryBits = UINT64_MAX;
	filter.maskBits = p_collision_mask;
	return filter;
}

struct RayCastContext {
	const Box2DPhysicsDirectSpaceState2D *state = nullptr;
	const PS2DT::RayParameters *parameters = nullptr;
	bool hit = false;
	real_t fraction = 1.0;
	b2ShapeId shape_id = b2_nullShapeId;
	Vector2 point;
	Vector2 normal;
};

struct OverlapContext {
	const Box2DPhysicsDirectSpaceState2D *state = nullptr;
	const void *parameters = nullptr;
	PS2DT::ShapeResult *results = nullptr;
	int max_results = 0;
	int result_count = 0;
	bool collide_with_bodies = true;
	bool collide_with_areas = false;
	uint32_t collision_mask = UINT32_MAX;
	const HashSet<RID> *exclude = nullptr;
	bool pickable_only = false;
};

struct ShapeCastContext {
	const Box2DPhysicsDirectSpaceState2D *state = nullptr;
	const PS2DT::ShapeParameters *parameters = nullptr;
	bool hit = false;
	real_t fraction = 1.0;
	b2ShapeId shape_id = b2_nullShapeId;
	Vector2 point;
	Vector2 normal;
};

float _ray_cast_callback(b2ShapeId p_shape_id, b2Pos p_point, b2Vec2 p_normal, float p_fraction, void *p_context) {
	RayCastContext *context = (RayCastContext *)p_context;
	Box2DCollisionObject2D *object = context->state->_object_from_shape(p_shape_id);
	if (!_accepts_object(object, *context->parameters)) {
		return -1.0f;
	}

	if (p_fraction <= 0.0f) {
		return -1.0f;
	}

	if (!context->hit || p_fraction < context->fraction) {
		context->hit = true;
		context->fraction = p_fraction;
		context->shape_id = p_shape_id;
		context->point = Box2DTypes::from_pos(p_point);
		context->normal = Box2DTypes::from_vec2(p_normal);
	}

	return p_fraction;
}

bool _overlap_callback(b2ShapeId p_shape_id, void *p_context) {
	OverlapContext *context = (OverlapContext *)p_context;
	Box2DCollisionObject2D *object = context->state->_object_from_shape(p_shape_id);
	if (object == nullptr) {
		return true;
	}
	if (context->exclude != nullptr && context->exclude->has(object->rid)) {
		return true;
	}
	if (object->is_area() ? !context->collide_with_areas : !context->collide_with_bodies) {
		return true;
	}
	if ((context->collision_mask & object->collision_layer) == 0) {
		return true;
	}
	if (context->pickable_only && !object->pickable) {
		return true;
	}

	if (context->result_count < context->max_results) {
		if (context->results != nullptr) {
			PS2DT::ShapeResult &result = context->results[context->result_count];
			result.rid = object->rid;
			result.collider_id = object->instance_id;
			Box2DShapeInstance *instance = object->find_shape_instance(p_shape_id);
			result.shape = instance != nullptr ? instance->index : 0;
		}
		context->result_count++;
	}

	return context->result_count < context->max_results;
}

float _shape_cast_callback(b2ShapeId p_shape_id, b2Pos p_point, b2Vec2 p_normal, float p_fraction, void *p_context) {
	ShapeCastContext *context = (ShapeCastContext *)p_context;
	Box2DCollisionObject2D *object = context->state->_object_from_shape(p_shape_id);
	if (!_accepts_object(object, *context->parameters)) {
		return -1.0f;
	}

	if (!context->hit || p_fraction < context->fraction) {
		context->hit = true;
		context->fraction = p_fraction;
		context->shape_id = p_shape_id;
		context->point = Box2DTypes::from_pos(p_point);
		context->normal = Box2DTypes::from_vec2(p_normal);
	}

	return p_fraction;
}

} //namespace

bool Box2DPhysicsDirectSpaceState2D::_check_stepping(const char *p_method) const {
	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_COND_V_MSG(space->stepping, false, vformat("Box2D physics: '%s' must not be called while the physics space is being stepped.", p_method));
	return true;
}

Box2DCollisionObject2D *Box2DPhysicsDirectSpaceState2D::_object_from_shape(b2ShapeId p_shape_id) const {
	if (!b2Shape_IsValid(p_shape_id)) {
		return nullptr;
	}
	Box2DShapeInstance *instance = (Box2DShapeInstance *)b2Shape_GetUserData(p_shape_id);
	return instance != nullptr ? instance->owner : nullptr;
}

bool Box2DPhysicsDirectSpaceState2D::build_proxy(RID p_shape, const Transform2D &p_transform, float p_margin, b2ShapeProxy &r_proxy) const {
	ERR_FAIL_NULL_V(space, false);
	Box2DShape2D *shape = space->server->get_shape(p_shape);
	ERR_FAIL_NULL_V(shape, false);

	LocalVector<b2Vec2> local_points;
	float radius = 0.0f;
	if (!shape->build_proxy(local_points, radius)) {
		return false;
	}

	LocalVector<b2Vec2> world_points;
	world_points.resize(local_points.size());
	for (uint32_t i = 0; i < local_points.size(); i++) {
		world_points[i] = Box2DTypes::to_vec2(p_transform.basis_xform(Box2DTypes::from_vec2(local_points[i])));
	}

	r_proxy = b2MakeProxy(world_points.ptr(), world_points.size(), radius + p_margin);
	return true;
}

bool Box2DPhysicsDirectSpaceState2D::intersect_ray(const PS2DT::RayParameters &p_parameters, PS2DT::RayResult &r_result) {
	if (!_check_stepping("intersect_ray")) {
		return false;
	}

	const Vector2 from = p_parameters.from;
	const Vector2 to = p_parameters.to;

	if (p_parameters.hit_from_inside) {
		const b2Vec2 probe_origin{ 0.0f, 0.0f };
		b2ShapeProxy probe = b2MakeProxy(&probe_origin, 1, 0.001f);
		OverlapContext probe_context;
		probe_context.state = this;
		probe_context.parameters = &p_parameters;
		probe_context.max_results = 1;
		probe_context.collide_with_bodies = p_parameters.collide_with_bodies;
		probe_context.collide_with_areas = p_parameters.collide_with_areas;
		probe_context.collision_mask = p_parameters.collision_mask;
		probe_context.exclude = &p_parameters.exclude;
		PS2DT::ShapeResult probe_result;
		probe_context.results = &probe_result;

		b2World_OverlapShape(space->get_world(), Box2DTypes::to_pos(from), &probe, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &probe_context);
		if (probe_context.result_count > 0) {
			r_result.position = from;
			r_result.normal = Vector2();
			r_result.rid = probe_result.rid;
			r_result.collider_id = probe_result.collider_id;
			r_result.shape = probe_result.shape;
			return true;
		}
	}

	RayCastContext context;
	context.state = this;
	context.parameters = &p_parameters;

	b2World_CastRay(space->get_world(), Box2DTypes::to_pos(from), Box2DTypes::to_vec2(to - from), _make_query_filter(p_parameters.collision_mask), &_ray_cast_callback, &context);

	if (!context.hit) {
		return false;
	}

	Box2DCollisionObject2D *object = _object_from_shape(context.shape_id);
	Box2DShapeInstance *instance = object != nullptr ? object->find_shape_instance(context.shape_id) : nullptr;

	r_result.position = context.point;
	r_result.normal = context.normal;
	r_result.rid = object != nullptr ? object->rid : RID();
	r_result.collider_id = object != nullptr ? object->instance_id : ObjectID();
	r_result.shape = instance != nullptr ? instance->index : 0;
	return true;
}

int Box2DPhysicsDirectSpaceState2D::intersect_point(const PS2DT::PointParameters &p_parameters, PS2DT::ShapeResult *r_results, int p_result_max) {
	ERR_FAIL_NULL_V(space, 0);
	ERR_FAIL_COND_V_MSG(space->stepping, 0, "Box2D physics: 'intersect_point' must not be called while the physics space is being stepped.");
	ERR_FAIL_COND_V(p_result_max <= 0, 0);

	OverlapContext context;
	context.state = this;
	context.parameters = &p_parameters;
	context.results = r_results;
	context.max_results = p_result_max;
	context.collide_with_bodies = p_parameters.collide_with_bodies;
	context.collide_with_areas = p_parameters.collide_with_areas;
	context.collision_mask = p_parameters.collision_mask;
	context.exclude = &p_parameters.exclude;
	context.pickable_only = p_parameters.pick_point;

	const b2Vec2 point_origin{ 0.0f, 0.0f };
	b2ShapeProxy proxy = b2MakeProxy(&point_origin, 1, 0.001f);
	b2World_OverlapShape(space->get_world(), Box2DTypes::to_pos(p_parameters.position), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &context);

	return context.result_count;
}

int Box2DPhysicsDirectSpaceState2D::intersect_shape(const PS2DT::ShapeParameters &p_parameters, PS2DT::ShapeResult *r_results, int p_result_max) {
	ERR_FAIL_NULL_V(space, 0);
	ERR_FAIL_COND_V_MSG(space->stepping, 0, "Box2D physics: 'intersect_shape' must not be called while the physics space is being stepped.");
	ERR_FAIL_COND_V(p_result_max <= 0, 0);

	b2ShapeProxy proxy;
	if (!build_proxy(p_parameters.shape_rid, p_parameters.transform, (float)p_parameters.margin, proxy)) {
		return 0;
	}

	OverlapContext context;
	context.state = this;
	context.parameters = &p_parameters;
	context.results = r_results;
	context.max_results = p_result_max;
	context.collide_with_bodies = p_parameters.collide_with_bodies;
	context.collide_with_areas = p_parameters.collide_with_areas;
	context.collision_mask = p_parameters.collision_mask;
	context.exclude = &p_parameters.exclude;

	b2World_OverlapShape(space->get_world(), Box2DTypes::to_pos(p_parameters.transform.get_origin()), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &context);

	return context.result_count;
}

bool Box2DPhysicsDirectSpaceState2D::cast_motion(const PS2DT::ShapeParameters &p_parameters, real_t &p_closest_safe, real_t &p_closest_unsafe) {
	p_closest_safe = 1.0;
	p_closest_unsafe = 1.0;

	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_COND_V_MSG(space->stepping, false, "Box2D physics: 'cast_motion' must not be called while the physics space is being stepped.");

	b2ShapeProxy proxy;
	if (!build_proxy(p_parameters.shape_rid, p_parameters.transform, (float)p_parameters.margin, proxy)) {
		return false;
	}

	{
		OverlapContext overlap_context;
		overlap_context.state = this;
		overlap_context.parameters = &p_parameters;
		overlap_context.max_results = 1;
		overlap_context.collide_with_bodies = p_parameters.collide_with_bodies;
		overlap_context.collide_with_areas = p_parameters.collide_with_areas;
		overlap_context.collision_mask = p_parameters.collision_mask;
		overlap_context.exclude = &p_parameters.exclude;

		b2World_OverlapShape(space->get_world(), Box2DTypes::to_pos(p_parameters.transform.get_origin()), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &overlap_context);
		if (overlap_context.result_count > 0) {
			p_closest_safe = 0.0;
			p_closest_unsafe = 0.0;
			return true;
		}
	}

	ShapeCastContext context;
	context.state = this;
	context.parameters = &p_parameters;

	b2World_CastShape(space->get_world(), Box2DTypes::to_pos(p_parameters.transform.get_origin()), &proxy, Box2DTypes::to_vec2(p_parameters.motion), _make_query_filter(p_parameters.collision_mask), &_shape_cast_callback, &context);

	p_closest_unsafe = context.hit ? context.fraction : 1.0;
	p_closest_safe = context.hit ? MAX(real_t(0.0), context.fraction - 0.001) : 1.0;

	return true;
}

bool Box2DPhysicsDirectSpaceState2D::collide_shape(const PS2DT::ShapeParameters &p_parameters, Vector2 *r_results, int p_result_max, int &r_result_count) {
	r_result_count = 0;

	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_COND_V_MSG(space->stepping, false, "Box2D physics: 'collide_shape' must not be called while the physics space is being stepped.");

	if (p_result_max <= 0) {
		return false;
	}

	b2ShapeProxy proxy;
	if (!build_proxy(p_parameters.shape_rid, p_parameters.transform, (float)p_parameters.margin, proxy)) {
		return false;
	}

	const int max_hits = p_result_max / 2 > 0 ? p_result_max / 2 : 1;
	LocalVector<PS2DT::ShapeResult> hits;
	hits.resize(max_hits);

	OverlapContext context;
	context.state = this;
	context.parameters = &p_parameters;
	context.results = hits.ptr();
	context.max_results = max_hits;
	context.collide_with_bodies = p_parameters.collide_with_bodies;
	context.collide_with_areas = p_parameters.collide_with_areas;
	context.collision_mask = p_parameters.collision_mask;
	context.exclude = &p_parameters.exclude;

	b2World_OverlapShape(space->get_world(), Box2DTypes::to_pos(p_parameters.transform.get_origin()), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &context);

	for (int i = 0; i < context.result_count && r_result_count + 1 < p_result_max; i++) {
		Box2DCollisionObject2D *object = space->server->get_collision_object(hits[i].rid);
		if (object == nullptr) {
			continue;
		}
		const Box2DShapeInstance *instance = object->find_shape_instance_by_index(hits[i].shape);
		Vector2 closest = object->get_transform().get_origin();
		if (instance != nullptr && !instance->native_ids.is_empty()) {
			closest = Box2DTypes::from_pos(b2Shape_GetClosestPoint(instance->native_ids[0], Box2DTypes::to_pos(p_parameters.transform.get_origin())));
		}
		r_results[r_result_count++] = p_parameters.transform.get_origin();
		r_results[r_result_count++] = closest;
	}

	return context.result_count > 0;
}

bool Box2DPhysicsDirectSpaceState2D::rest_info(const PS2DT::ShapeParameters &p_parameters, PS2DT::ShapeRestInfo *r_info) {
	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_NULL_V(r_info, false);
	ERR_FAIL_COND_V_MSG(space->stepping, false, "Box2D physics: 'rest_info' must not be called while the physics space is being stepped.");

	b2ShapeProxy proxy;
	if (!build_proxy(p_parameters.shape_rid, p_parameters.transform, (float)p_parameters.margin, proxy)) {
		return false;
	}

	PS2DT::ShapeResult hit;
	OverlapContext context;
	context.state = this;
	context.parameters = &p_parameters;
	context.results = &hit;
	context.max_results = 1;
	context.collide_with_bodies = p_parameters.collide_with_bodies;
	context.collide_with_areas = p_parameters.collide_with_areas;
	context.collision_mask = p_parameters.collision_mask;
	context.exclude = &p_parameters.exclude;

	b2World_OverlapShape(space->get_world(), Box2DTypes::to_pos(p_parameters.transform.get_origin()), &proxy, _make_query_filter(p_parameters.collision_mask), &_overlap_callback, &context);

	if (context.result_count == 0) {
		return false;
	}

	Box2DCollisionObject2D *object = space->server->get_collision_object(hit.rid);
	ERR_FAIL_NULL_V(object, false);
	const Box2DShapeInstance *instance = object->find_shape_instance_by_index(hit.shape);

	Vector2 closest = object->get_transform().get_origin();
	if (instance != nullptr && !instance->native_ids.is_empty()) {
		closest = Box2DTypes::from_pos(b2Shape_GetClosestPoint(instance->native_ids[0], Box2DTypes::to_pos(p_parameters.transform.get_origin())));
	}

	r_info->rid = object->rid;
	r_info->collider_id = object->instance_id;
	r_info->shape = hit.shape;
	r_info->point = closest;
	r_info->normal = (p_parameters.transform.get_origin() - closest).normalized();
	if (object->is_body()) {
		Box2DBody2D *body = static_cast<Box2DBody2D *>(object);
		if (b2Body_IsValid(body->body_id)) {
			r_info->linear_velocity = Box2DTypes::from_vec2(b2Body_GetWorldPointVelocity(body->body_id, Box2DTypes::to_pos(closest)));
		}
	}

	return true;
}
