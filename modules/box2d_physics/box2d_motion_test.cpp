/**************************************************************************/
/*  box2d_motion_test.cpp                                                 */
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

#include "box2d_motion_test.h"

#include "box2d_direct_space_state_2d.h"
#include "box2d_globals.h"
#include "box2d_physics_server_2d.h"
#include "box2d_space_2d.h"

#include "core/error/error_macros.h"

#include <cfloat>

namespace {

struct MotionFilter {
	Box2DBody2D *body = nullptr;
	const PS2DT::MotionParameters *parameters = nullptr;

	bool accepts(Box2DCollisionObject2D *p_object) const {
		if (p_object == nullptr || p_object == body) {
			return false;
		}
		if (p_object->is_area()) {
			return false;
		}
		if (parameters->exclude_bodies.has(p_object->rid)) {
			return false;
		}
		if (parameters->exclude_objects.has(p_object->instance_id)) {
			return false;
		}
		if (body->has_exception(p_object)) {
			return false;
		}
		if ((body->collision_mask & p_object->collision_layer) == 0) {
			return false;
		}
		return true;
	}
};

struct CastContext {
	const Box2DPhysicsServer2D *server = nullptr;
	MotionFilter *filter = nullptr;
	const PS2DT::MotionParameters *parameters = nullptr;

	bool hit = false;
	real_t fraction = 1.0;
	b2ShapeId shape_id = b2_nullShapeId;
	Vector2 point;
	Vector2 normal;
	Box2DCollisionObject2D *collider = nullptr;

	float callback(b2ShapeId p_shape_id, b2Pos p_point, b2Vec2 p_normal, float p_fraction) {
		Box2DShapeInstance *instance = (Box2DShapeInstance *)b2Shape_GetUserData(p_shape_id);
		Box2DCollisionObject2D *object = instance != nullptr ? instance->owner : nullptr;
		if (object == nullptr || !filter->accepts(object)) {
			return -1.0f;
		}

		if (!hit || p_fraction < fraction) {
			hit = true;
			fraction = p_fraction;
			shape_id = p_shape_id;
			point = Box2DTypes::from_pos(p_point);
			normal = Box2DTypes::from_vec2(p_normal);
			collider = object;
		}

		return p_fraction;
	}
};

float _cast_callback(b2ShapeId p_shape_id, b2Pos p_point, b2Vec2 p_normal, float p_fraction, void *p_context) {
	return ((CastContext *)p_context)->callback(p_shape_id, p_point, p_normal, p_fraction);
}

struct PlaneContext {
	LocalVector<b2CollisionPlane> planes;
	MotionFilter *filter = nullptr;
};

bool _plane_callback(b2ShapeId p_shape_id, const b2PlaneResult *p_plane, void *p_context) {
	PlaneContext *context = (PlaneContext *)p_context;
	Box2DShapeInstance *instance = (Box2DShapeInstance *)b2Shape_GetUserData(p_shape_id);
	if (instance == nullptr || !context->filter->accepts(instance->owner)) {
		return true;
	}
	if (context->planes.size() >= 16) {
		return false;
	}

	b2CollisionPlane plane;
	plane.plane = p_plane->plane;
	plane.pushLimit = FLT_MAX;
	plane.push = 0.0f;
	plane.clipVelocity = false;
	context->planes.push_back(plane);
	return true;
}

} //namespace

bool box2d_body_test_motion(Box2DPhysicsServer2D *p_server, Box2DBody2D *p_body, const PS2DT::MotionParameters &p_parameters, PS2DT::MotionResult *r_result) {
	ERR_FAIL_NULL_V(p_server, false);
	ERR_FAIL_NULL_V(p_body, false);

	if (r_result != nullptr) {
		*r_result = PS2DT::MotionResult();
	}

	Box2DSpace2D *space = p_body->get_space();
	if (space == nullptr) {
		return false;
	}

	ERR_FAIL_COND_V_MSG(space->stepping, false, "Box2D physics: 'body_test_motion' (maybe from `move_and_slide()`) must not be called while the physics space is being stepped.");

	Transform2D transform = p_parameters.from;
	const Vector2 motion = p_parameters.motion;
	const real_t margin = MAX(p_parameters.margin, real_t(0.0001));

	MotionFilter filter;
	filter.body = p_body;
	filter.parameters = &p_parameters;

	b2QueryFilter query_filter = b2DefaultQueryFilter();
	query_filter.categoryBits = UINT64_MAX;
	query_filter.maskBits = p_body->collision_mask;

	Vector2 recovery;
	bool recovered = false;
	Vector2 recovery_normal;

	Box2DShapeInstance *capsule_instance = nullptr;
	Box2DShape2D *capsule_shape = nullptr;
	{
		int convex_count = 0;
		for (Box2DShapeInstance *instance : p_body->shape_instances) {
			if (instance->disabled || instance->shape == nullptr) {
				continue;
			}
			if (instance->shape->type == PS2DE::SHAPE_CAPSULE) {
				capsule_instance = instance;
				capsule_shape = instance->shape;
				convex_count++;
			} else if (instance->shape->is_convex()) {
				convex_count++;
			}
		}
		if (convex_count != 1) {
			capsule_instance = nullptr;
		}
	}

	if (capsule_instance != nullptr && b2Body_IsValid(p_body->body_id)) {
		const real_t half_segment = MAX(real_t(0.0), capsule_shape->height * 0.5 - capsule_shape->radius);
		b2Capsule mover;
		mover.center1 = Box2DTypes::to_vec2(capsule_instance->local_transform.xform(Vector2(0, -half_segment)));
		mover.center2 = Box2DTypes::to_vec2(capsule_instance->local_transform.xform(Vector2(0, half_segment)));
		mover.radius = (float)capsule_shape->radius;

		// Box2D mover queries cannot exclude a specific body, so disable the tested body
		// while the depenetration queries run.
		b2Body_Disable(p_body->body_id);

		for (int iteration = 0; iteration < Box2DPhysicsSettings::get_recovery_iterations(); iteration++) {
			PlaneContext context;
			context.filter = &filter;

			b2World_CollideMover(space->get_world(), Box2DTypes::to_pos(transform.get_origin()), &mover, query_filter, &_plane_callback, &context);

			if (context.planes.is_empty()) {
				break;
			}

			const b2PlaneSolverResult result = b2SolvePlanes(b2Vec2{ 0.0f, 0.0f }, context.planes.ptr(), context.planes.size());
			const Vector2 delta = Box2DTypes::from_vec2(result.delta);
			if (delta.length_squared() < 1e-12) {
				break;
			}

			const Vector2 correction = delta * Box2DPhysicsSettings::get_recovery_amount();
			transform.set_origin(transform.get_origin() + correction);
			recovery += correction;
			recovered = true;
			recovery_normal = Box2DTypes::from_vec2(context.planes[0].plane.normal);
		}

		b2Body_Enable(p_body->body_id);
	}

	CastContext cast_context;
	cast_context.server = p_server;
	cast_context.filter = &filter;
	cast_context.parameters = &p_parameters;

	real_t safe_fraction = 1.0;
	real_t unsafe_fraction = 1.0;

	Box2DPhysicsDirectSpaceState2D *direct_state = space->get_direct_state();

	for (Box2DShapeInstance *instance : p_body->shape_instances) {
		if (instance->disabled || instance->shape == nullptr) {
			continue;
		}

		const Box2DShape2D *shape = instance->shape;

		if (shape->type == PS2DE::SHAPE_SEPARATION_RAY) {
			if (!p_parameters.collide_separation_ray) {
				continue;
			}
			CastContext ray_context;
			ray_context.server = p_server;
			ray_context.filter = &filter;
			ray_context.parameters = &p_parameters;

			const Transform2D shape_transform = transform * instance->local_transform;
			const Vector2 ray_origin = shape_transform.get_origin();
			const Vector2 ray_direction = shape_transform.basis_xform(Vector2(0, shape->ray_length));

			b2World_CastRay(space->get_world(), Box2DTypes::to_pos(ray_origin), Box2DTypes::to_vec2(ray_direction), query_filter, &_cast_callback, &ray_context);
			if (ray_context.hit && ray_context.fraction < safe_fraction) {
				ray_context.fraction = MAX(real_t(0.0), ray_context.fraction - 0.001);
				cast_context = ray_context;
				safe_fraction = ray_context.fraction;
				unsafe_fraction = ray_context.fraction;
			}
			continue;
		}

		const Transform2D shape_transform = transform * instance->local_transform;

		b2ShapeProxy proxy;
		if (!direct_state->build_proxy(instance->shape_rid, shape_transform, (float)margin, proxy)) {
			continue;
		}

		CastContext shape_context;
		shape_context.server = p_server;
		shape_context.filter = &filter;
		shape_context.parameters = &p_parameters;

		b2World_CastShape(space->get_world(), Box2DTypes::to_pos(shape_transform.get_origin()), &proxy, Box2DTypes::to_vec2(motion), query_filter, &_cast_callback, &shape_context);

		if (shape_context.hit && shape_context.fraction < safe_fraction) {
			cast_context = shape_context;
			safe_fraction = shape_context.fraction;
			unsafe_fraction = shape_context.fraction;
		}
	}

	const bool collided = cast_context.hit || (recovered && p_parameters.recovery_as_collision);

	if (r_result != nullptr) {
		r_result->travel = recovery + motion * safe_fraction;
		r_result->remainder = motion - motion * safe_fraction;
		r_result->collision_safe_fraction = safe_fraction;
		r_result->collision_unsafe_fraction = unsafe_fraction;

		if (collided) {
			if (cast_context.hit) {
				r_result->collision_point = cast_context.point;
				r_result->collision_normal = cast_context.normal;
				r_result->collider = cast_context.collider != nullptr ? cast_context.collider->rid : RID();
				r_result->collider_id = cast_context.collider != nullptr ? cast_context.collider->instance_id : ObjectID();
				Box2DShapeInstance *instance = cast_context.collider != nullptr ? cast_context.collider->find_shape_instance(cast_context.shape_id) : nullptr;
				r_result->collider_shape = instance != nullptr ? instance->index : 0;
				if (cast_context.collider != nullptr && cast_context.collider->is_body()) {
					Box2DBody2D *collider_body = static_cast<Box2DBody2D *>(cast_context.collider);
					if (b2Body_IsValid(collider_body->body_id)) {
						r_result->collider_velocity = Box2DTypes::from_vec2(b2Body_GetWorldPointVelocity(collider_body->body_id, Box2DTypes::to_pos(r_result->collision_point)));
					}
				}
			} else {
				r_result->collision_point = transform.get_origin();
				r_result->collision_normal = recovery_normal;
				r_result->collision_depth = recovery.length();
			}
		}
	}

	return collided;
}
