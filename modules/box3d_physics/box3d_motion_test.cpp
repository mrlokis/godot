/**************************************************************************/
/*  box3d_motion_test.cpp                                                 */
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

#include "box3d_motion_test.h"

#include "box3d_direct_space_state_3d.h"
#include "box3d_globals.h"
#include "box3d_physics_server_3d.h"
#include "box3d_space_3d.h"

#include "core/error/error_macros.h"

#include <cfloat>

namespace {

struct MotionFilter {
	Box3DBody3D *body = nullptr;
	const PS3DT::MotionParameters *parameters = nullptr;

	bool accepts(Box3DCollisionObject3D *p_object) const {
		if (p_object == nullptr) {
			return false;
		}
		if (p_object == body) {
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
	const Box3DPhysicsServer3D *server = nullptr;
	MotionFilter *filter = nullptr;
	const PS3DT::MotionParameters *parameters = nullptr;

	bool hit = false;
	real_t fraction = 1.0;
	b3ShapeId shape_id = { -1, 0, 0 };
	Vector3 point;
	Vector3 normal;
	Box3DCollisionObject3D *collider = nullptr;

	float callback(b3ShapeId p_shape_id, b3Pos p_point, b3Vec3 p_normal, float p_fraction, int p_triangle_index) {
		Box3DShapeInstance *instance = (Box3DShapeInstance *)b3Shape_GetUserData(p_shape_id);
		Box3DCollisionObject3D *object = instance != nullptr ? instance->owner : nullptr;
		if (object == nullptr || !filter->accepts(object)) {
			return -1.0f;
		}

		if (!hit || p_fraction < fraction) {
			hit = true;
			fraction = p_fraction;
			shape_id = p_shape_id;
			point = Box3DTypes::from_pos(p_point);
			normal = Box3DTypes::from_vec3(p_normal);
			collider = object;
		}

		return p_fraction;
	}
};

float _cast_callback(b3ShapeId p_shape_id, b3Pos p_point, b3Vec3 p_normal, float p_fraction, uint64_t, int p_triangle_index, int, void *p_context) {
	return ((CastContext *)p_context)->callback(p_shape_id, p_point, p_normal, p_fraction, p_triangle_index);
}

struct PlaneContext {
	LocalVector<b3CollisionPlane> planes;
	LocalVector<Box3DCollisionObject3D *> objects;
	MotionFilter *filter = nullptr;
};

bool _plane_callback(b3ShapeId p_shape_id, const b3PlaneResult *p_plane, int p_count, void *p_context) {
	PlaneContext *context = (PlaneContext *)p_context;
	Box3DShapeInstance *instance = (Box3DShapeInstance *)b3Shape_GetUserData(p_shape_id);
	if (instance == nullptr || !context->filter->accepts(instance->owner)) {
		return true;
	}
	if (context->planes.size() >= 16) {
		return false;
	}

	for (int i = 0; i < p_count; i++) {
		b3CollisionPlane plane;
		plane.plane = p_plane[i].plane;
		plane.pushLimit = FLT_MAX;
		plane.push = 0.0f;
		plane.clipVelocity = false;
		context->planes.push_back(plane);
		context->objects.push_back(instance->owner);
	}
	return true;
}

} //namespace

bool box3d_body_test_motion(Box3DPhysicsServer3D *p_server, Box3DBody3D *p_body, const PS3DT::MotionParameters &p_parameters, PS3DT::MotionResult *r_result) {
	ERR_FAIL_NULL_V(p_server, false);
	ERR_FAIL_NULL_V(p_body, false);

	if (r_result != nullptr) {
		*r_result = PS3DT::MotionResult();
	}

	Box3DSpace3D *space = p_body->get_space();
	if (space == nullptr) {
		return false;
	}

	ERR_FAIL_COND_V_MSG(space->stepping, false, "Box3D physics: 'body_test_motion' (maybe from `move_and_slide()`) must not be called while the physics space is being stepped.");
	ERR_FAIL_COND_V(p_parameters.max_collisions < 0 || p_parameters.max_collisions > PS3DT::MotionResult::MAX_COLLISIONS, false);

	Transform3D transform = p_parameters.from;
	const Vector3 motion = p_parameters.motion;
	const real_t margin = MAX(p_parameters.margin, real_t(0.0001));

	MotionFilter filter;
	filter.body = p_body;
	filter.parameters = &p_parameters;

	const b3QueryFilter query_filter = [&]() {
		b3QueryFilter f = b3DefaultQueryFilter();
		f.maskBits = p_body->collision_mask;
		return f;
	}();

	Vector3 recovery;
	bool recovered = false;
	Vector3 recovery_normal;

	// Depenetration. Box3D can only do this geometrically for capsule movers, which covers
	// the typical `CharacterBody3D` setup (a single upright capsule).
	Box3DShapeInstance *capsule_instance = nullptr;
	Box3DShape3D *capsule_shape = nullptr;
	{
		int convex_count = 0;
		for (Box3DShapeInstance *instance : p_body->shape_instances) {
			if (instance->disabled || instance->shape == nullptr) {
				continue;
			}
			if (instance->shape->type == PS3DE::SHAPE_CAPSULE) {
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

	if (capsule_instance != nullptr) {
		const real_t half_segment = MAX(real_t(0.0), capsule_shape->height * 0.5 - capsule_shape->radius);
		const b3Capsule mover = {
			Box3DTypes::to_vec3(capsule_instance->local_transform.xform(Vector3(0, -half_segment, 0))),
			Box3DTypes::to_vec3(capsule_instance->local_transform.xform(Vector3(0, half_segment, 0))),
			(float)capsule_shape->radius
		};

		for (int iteration = 0; iteration < Box3DPhysicsSettings::get_recovery_iterations(); iteration++) {
			PlaneContext context;
			context.filter = &filter;

			b3World_CollideMover(space->get_world(), Box3DTypes::to_pos(transform.origin), &mover, query_filter, &_plane_callback, &context);

			if (context.planes.is_empty()) {
				break;
			}

			const b3PlaneSolverResult result = b3SolvePlanes(b3Vec3{ 0.0f, 0.0f, 0.0f }, context.planes.ptr(), context.planes.size());
			const Vector3 delta = Box3DTypes::from_vec3(result.delta);
			if (delta.length_squared() < 1e-12) {
				break;
			}

			const Vector3 correction = delta * Box3DPhysicsSettings::get_recovery_amount();
			transform.origin += correction;
			recovery += correction;
			recovered = true;
			recovery_normal = Box3DTypes::from_vec3(context.planes[0].plane.normal);
		}
	}

	// Sweep every enabled convex shape and keep the closest hit.
	CastContext cast_context;
	cast_context.server = p_server;
	cast_context.filter = &filter;
	cast_context.parameters = &p_parameters;

	real_t safe_fraction = 1.0;
	real_t unsafe_fraction = 1.0;

	Box3DPhysicsDirectSpaceState3D *direct_state = space->get_direct_state();

	for (Box3DShapeInstance *instance : p_body->shape_instances) {
		if (instance->disabled || instance->shape == nullptr) {
			continue;
		}

		const Box3DShape3D *shape = instance->shape;

		if (shape->type == PS3DE::SHAPE_SEPARATION_RAY) {
			if (!p_parameters.collide_separation_ray) {
				continue;
			}
			CastContext ray_context;
			ray_context.server = p_server;
			ray_context.filter = &filter;
			ray_context.parameters = &p_parameters;

			const Transform3D shape_transform = transform * instance->local_transform;
			const Vector3 ray_origin = shape_transform.origin;
			const Vector3 ray_direction = shape_transform.basis.get_column(2) * shape->ray_length;

			b3World_CastRay(space->get_world(), Box3DTypes::to_pos(ray_origin), Box3DTypes::to_vec3(ray_direction), query_filter, &_cast_callback, &ray_context);
			if (ray_context.hit && ray_context.fraction < safe_fraction) {
				ray_context.fraction = MAX(real_t(0.0), ray_context.fraction - 0.001);
				cast_context = ray_context;
				safe_fraction = ray_context.fraction;
				unsafe_fraction = ray_context.fraction;
			}
			continue;
		}

		LocalVector<b3Vec3> points;
		float radius = 0.0f;
		if (!direct_state->build_proxy(instance->shape_rid, transform * instance->local_transform, points, radius)) {
			continue;
		}

		b3ShapeProxy proxy;
		proxy.points = points.ptr();
		proxy.count = points.size();
		proxy.radius = radius + (float)margin;

		CastContext shape_context;
		shape_context.server = p_server;
		shape_context.filter = &filter;
		shape_context.parameters = &p_parameters;

		b3World_CastShape(space->get_world(), Box3DTypes::to_pos(transform.origin), &proxy, Box3DTypes::to_vec3(motion), query_filter, &_cast_callback, &shape_context);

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
			PS3DT::MotionCollision collision;
			if (cast_context.hit) {
				collision.position = cast_context.point;
				collision.normal = cast_context.normal;
				collision.collider = cast_context.collider != nullptr ? cast_context.collider->rid : RID();
				collision.collider_id = cast_context.collider != nullptr ? cast_context.collider->instance_id : ObjectID();
				Box3DShapeInstance *instance = cast_context.collider != nullptr ? cast_context.collider->find_shape_instance(cast_context.shape_id) : nullptr;
				collision.collider_shape = instance != nullptr ? instance->index : 0;
				if (cast_context.collider != nullptr && cast_context.collider->is_body()) {
					Box3DBody3D *collider_body = static_cast<Box3DBody3D *>(cast_context.collider);
					if (collider_body->body_id.index1 > 0) {
						collision.collider_velocity = Box3DTypes::from_vec3(b3Body_GetWorldPointVelocity(collider_body->body_id, Box3DTypes::to_pos(collision.position)));
						collision.collider_angular_velocity = collider_body->angular_velocity;
					}
				}
				collision.depth = 0.0;
			} else {
				collision.position = transform.origin;
				collision.normal = recovery_normal;
				collision.depth = recovery.length();
			}

			if (r_result->collision_count < PS3DT::MotionResult::MAX_COLLISIONS) {
				r_result->collisions[r_result->collision_count++] = collision;
			}
			r_result->collision_depth = collision.depth;
		} else {
			r_result->travel = recovery + motion;
			r_result->remainder = Vector3();
			r_result->collision_safe_fraction = 1.0;
			r_result->collision_unsafe_fraction = 1.0;
		}
	}

	return collided;
}
