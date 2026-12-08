/**************************************************************************/
/*  box2d_joint_2d.cpp                                                    */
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

#include "box2d_joint_2d.h"

#include "box2d_space_2d.h"

#include "core/error/error_macros.h"

bool Box2DJoint2D::can_rebuild() const {
	Box2DBody2D *primary = body_a != nullptr ? body_a : body_b;
	if (primary == nullptr || primary->get_space() == nullptr || !b2Body_IsValid(primary->body_id)) {
		return false;
	}
	if (body_a != nullptr && body_b != nullptr) {
		return body_a->get_space() == body_b->get_space() && b2Body_IsValid(body_b->body_id);
	}
	return true;
}

void Box2DJoint2D::destroy() {
	if (b2Joint_IsValid(joint_id)) {
		b2DestroyJoint(joint_id);
	}
	joint_id = b2_nullJointId;

	if (b2Body_IsValid(anchor_body_id)) {
		b2DestroyBody(anchor_body_id);
	}
	anchor_body_id = b2_nullBodyId;

	if (body_a != nullptr) {
		const int64_t index = body_a->joints.find(this);
		if (index >= 0) {
			body_a->joints.remove_at(index);
		}
	}
	if (body_b != nullptr) {
		const int64_t index = body_b->joints.find(this);
		if (index >= 0) {
			body_b->joints.remove_at(index);
		}
	}
}

void Box2DJoint2D::rebuild() {
	destroy();

	if (type == PS2DE::JOINT_TYPE_MAX || !can_rebuild()) {
		return;
	}

	Box2DBody2D *primary = body_a != nullptr ? body_a : body_b;
	b2WorldId world = primary->get_space()->get_world();
	void *user_data = this;

	if (body_a == nullptr || body_b == nullptr) {
		b2BodyDef anchor_def = b2DefaultBodyDef();
		anchor_def.type = b2_staticBody;
		anchor_body_id = b2CreateBody(world, &anchor_def);
		ERR_FAIL_COND_MSG(!b2Body_IsValid(anchor_body_id), "Box2D physics: failed to create the joint's world anchor body.");
	}

	const b2BodyId joint_body_a = body_a != nullptr ? body_a->body_id : anchor_body_id;
	const b2BodyId joint_body_b = body_b != nullptr ? body_b->body_id : anchor_body_id;

	if (type == PS2DE::JOINT_TYPE_PIN) {
		b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
		def.base.bodyIdA = joint_body_a;
		def.base.bodyIdB = joint_body_b;
		def.base.userData = user_data;

		const Vector2 local_a = body_a != nullptr ? body_a->get_transform().affine_inverse().xform(pin_anchor) : pin_anchor;
		const Vector2 local_b = body_b != nullptr ? body_b->get_transform().affine_inverse().xform(pin_anchor) : pin_anchor;
		def.base.localFrameA = Box2DTypes::to_transform(Transform2D(0.0, local_a));
		def.base.localFrameB = Box2DTypes::to_transform(Transform2D(0.0, local_b));

		joint_id = b2CreateRevoluteJoint(world, &def);
		if (!b2Joint_IsValid(joint_id)) {
			return;
		}
		b2Joint_SetCollideConnected(joint_id, !disabled_collisions);

		if (pin_angular_limit) {
			b2RevoluteJoint_EnableLimit(joint_id, true);
			b2RevoluteJoint_SetLimits(joint_id, (float)pin_limit_lower, (float)pin_limit_upper);
		}
		if (pin_motor) {
			b2RevoluteJoint_EnableMotor(joint_id, true);
			b2RevoluteJoint_SetTargetMotorSpeed(joint_id, (float)pin_motor_target_velocity);
			const real_t max_force = joint_params[PS2DE::JOINT_PARAM_MAX_FORCE];
			if (max_force > 0.0) {
				b2RevoluteJoint_SetMaxMotorTorque(joint_id, (float)max_force);
			}
		}
	} else if (type == PS2DE::JOINT_TYPE_GROOVE) {
		b2PrismaticJointDef def = b2DefaultPrismaticJointDef();
		def.base.bodyIdA = joint_body_a;
		def.base.bodyIdB = joint_body_b;
		def.base.userData = user_data;

		const Vector2 local_a1 = body_a != nullptr ? body_a->get_transform().affine_inverse().xform(groove_a1) : groove_a1;
		const Vector2 local_a2 = body_a != nullptr ? body_a->get_transform().affine_inverse().xform(groove_a2) : groove_a2;
		const Vector2 local_b_anchor = body_b != nullptr ? body_b->get_transform().affine_inverse().xform(groove_b_anchor) : groove_b_anchor;
		const Vector2 groove_delta = local_a2 - local_a1;
		const real_t angle = groove_delta.length_squared() > 0.0 ? Math::atan2(groove_delta.y, groove_delta.x) : 0.0;
		const float length = groove_delta.length();

		def.base.localFrameA = Box2DTypes::to_transform(Transform2D(angle, local_a1));
		def.base.localFrameB = Box2DTypes::to_transform(Transform2D(angle, local_b_anchor));

		joint_id = b2CreatePrismaticJoint(world, &def);
		if (!b2Joint_IsValid(joint_id)) {
			return;
		}
		b2Joint_SetCollideConnected(joint_id, !disabled_collisions);
		b2PrismaticJoint_EnableLimit(joint_id, true);
		b2PrismaticJoint_SetLimits(joint_id, 0.0f, length);
	} else if (type == PS2DE::JOINT_TYPE_DAMPED_SPRING) {
		b2DistanceJointDef def = b2DefaultDistanceJointDef();
		def.base.bodyIdA = joint_body_a;
		def.base.bodyIdB = joint_body_b;
		def.base.userData = user_data;
		const Vector2 local_anchor_a = body_a != nullptr ? body_a->get_transform().affine_inverse().xform(spring_anchor_a) : spring_anchor_a;
		const Vector2 local_anchor_b = body_b != nullptr ? body_b->get_transform().affine_inverse().xform(spring_anchor_b) : spring_anchor_b;

		def.base.localFrameA = Box2DTypes::to_transform(Transform2D(0.0, local_anchor_a));
		def.base.localFrameB = Box2DTypes::to_transform(Transform2D(0.0, local_anchor_b));

		const Vector2 world_a = body_a != nullptr ? body_a->get_transform().xform(local_anchor_a) : spring_anchor_a;
		const Vector2 world_b = body_b != nullptr ? body_b->get_transform().xform(local_anchor_b) : spring_anchor_b;
		const real_t current_length = world_a.distance_to(world_b);
		def.length = (float)(spring_rest_length > 0.0 ? spring_rest_length : current_length);

		joint_id = b2CreateDistanceJoint(world, &def);
		if (!b2Joint_IsValid(joint_id)) {
			return;
		}
		b2Joint_SetCollideConnected(joint_id, !disabled_collisions);

		const real_t effective_mass = body_a != nullptr && b2Body_IsValid(body_a->body_id) && b2Body_GetMass(body_a->body_id) > 0.0
				? b2Body_GetMass(body_a->body_id)
				: (body_b != nullptr && b2Body_IsValid(body_b->body_id) && b2Body_GetMass(body_b->body_id) > 0.0 ? b2Body_GetMass(body_b->body_id) : real_t(1.0));
		const real_t stiffness = MAX(spring_stiffness, real_t(0.001));
		const real_t omega = Math::sqrt(stiffness / effective_mass);
		const real_t hertz = CLAMP(omega / (2.0 * Math::PI), real_t(0.05), real_t(30.0));
		const real_t damping_ratio = CLAMP(spring_damping / MAX(2.0 * omega, real_t(0.001)), real_t(0.0), real_t(1.0));

		b2DistanceJoint_EnableSpring(joint_id, true);
		b2DistanceJoint_SetRestLength(joint_id, (float)(spring_rest_length > 0.0 ? spring_rest_length : current_length));
		b2DistanceJoint_SetSpringHertz(joint_id, (float)hertz);
		b2DistanceJoint_SetSpringDampingRatio(joint_id, (float)damping_ratio);
	}

	if (b2Joint_IsValid(joint_id)) {
		if (body_a != nullptr) {
			body_a->joints.push_back(this);
		}
		if (body_b != nullptr && body_b != body_a) {
			body_b->joints.push_back(this);
		}
	}
}
