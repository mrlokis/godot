/**************************************************************************/
/*  box3d_joint_3d.cpp                                                    */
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

#include "box3d_joint_3d.h"

#include "box3d_space_3d.h"

#include "core/error/error_macros.h"

bool Box3DJoint3D::can_rebuild() const {
	Box3DBody3D *primary = body_a != nullptr ? body_a : body_b;
	if (primary == nullptr || primary->get_space() == nullptr || primary->body_id.index1 <= 0) {
		return false;
	}
	if (body_a != nullptr && body_b != nullptr) {
		return body_a->get_space() == body_b->get_space() && body_b->body_id.index1 > 0;
	}
	return true;
}

void Box3DJoint3D::destroy() {
	// Destroying a body implicitly destroys its joints, so the id may already be stale.
	if (joint_id.index1 > 0 && b3Joint_IsValid(joint_id)) {
		b3DestroyJoint(joint_id, true);
	}
	joint_id = b3JointId{ -1, 0, 0 };

	if (anchor_body_id.index1 > 0 && b3Body_IsValid(anchor_body_id)) {
		b3DestroyBody(anchor_body_id);
	}
	anchor_body_id = b3BodyId{ -1, 0, 0 };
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

void Box3DJoint3D::rebuild() {
	destroy();

	if (type == PS3DE::JOINT_TYPE_MAX || !can_rebuild()) {
		return;
	}

	Box3DBody3D *primary = body_a != nullptr ? body_a : body_b;
	b3WorldId world = primary->get_space()->get_world();
	void *user_data = this;

	// A joint can be attached to the world on one side (`Joint3D` passes an invalid body
	// RID in that case). Box3D requires two bodies, so use a hidden static body at the
	// world identity transform as the anchor.
	if (body_a == nullptr || body_b == nullptr) {
		b3BodyDef anchor_def = b3DefaultBodyDef();
		anchor_def.type = b3_staticBody;
		anchor_body_id = b3CreateBody(world, &anchor_def);
		ERR_FAIL_COND_MSG(anchor_body_id.index1 <= 0, "Box3D physics: failed to create the joint's world anchor body.");
	}

	const Transform3D local_a = type == PS3DE::JOINT_TYPE_PIN ? Transform3D(Basis(), pin_a) : frame_a;
	const Transform3D local_b = type == PS3DE::JOINT_TYPE_PIN ? Transform3D(Basis(), pin_b) : frame_b;

	const b3BodyId joint_body_a = body_a != nullptr ? body_a->body_id : anchor_body_id;
	const b3BodyId joint_body_b = body_b != nullptr ? body_b->body_id : anchor_body_id;

	const auto fill_base = [&](b3JointDef &r_base) {
		r_base.bodyIdA = joint_body_a;
		r_base.bodyIdB = joint_body_b;
		r_base.localFrameA = Box3DTypes::to_transform(local_a);
		r_base.localFrameB = Box3DTypes::to_transform(local_b);
		r_base.userData = user_data;
	};

	switch (type) {
		case PS3DE::JOINT_TYPE_PIN: {
			b3SphericalJointDef def = b3DefaultSphericalJointDef();
			fill_base(def.base);
			joint_id = b3CreateSphericalJoint(world, &def);
		} break;
		case PS3DE::JOINT_TYPE_HINGE: {
			b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
			fill_base(def.base);
			joint_id = b3CreateRevoluteJoint(world, &def);
			if (joint_id.index1 > 0) {
				b3RevoluteJoint_EnableLimit(joint_id, hinge_flags[PS3DE::HINGE_JOINT_FLAG_USE_LIMIT]);
				if (hinge_flags[PS3DE::HINGE_JOINT_FLAG_USE_LIMIT]) {
					b3RevoluteJoint_SetLimits(joint_id, (float)hinge_params[PS3DE::HINGE_JOINT_LIMIT_LOWER], (float)hinge_params[PS3DE::HINGE_JOINT_LIMIT_UPPER]);
				}
				b3RevoluteJoint_EnableMotor(joint_id, hinge_flags[PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR]);
				if (hinge_flags[PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR]) {
					b3RevoluteJoint_SetMotorSpeed(joint_id, (float)hinge_params[PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY]);
					b3RevoluteJoint_SetMaxMotorTorque(joint_id, (float)hinge_params[PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE]);
				}
			}
		} break;
		case PS3DE::JOINT_TYPE_SLIDER: {
			b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
			fill_base(def.base);
			joint_id = b3CreatePrismaticJoint(world, &def);
			if (joint_id.index1 > 0) {
				b3PrismaticJoint_EnableLimit(joint_id, true);
				b3PrismaticJoint_SetLimits(joint_id, (float)slider_params[PS3DE::SLIDER_JOINT_LINEAR_LIMIT_LOWER], (float)slider_params[PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER]);
			}
		} break;
		case PS3DE::JOINT_TYPE_CONE_TWIST: {
			b3SphericalJointDef def = b3DefaultSphericalJointDef();
			fill_base(def.base);
			joint_id = b3CreateSphericalJoint(world, &def);
			if (joint_id.index1 > 0) {
				const real_t swing_span = cone_twist_params[PS3DE::CONE_TWIST_JOINT_SWING_SPAN];
				const real_t twist_span = cone_twist_params[PS3DE::CONE_TWIST_JOINT_TWIST_SPAN];
				if (swing_span > 0.0) {
					b3SphericalJoint_EnableConeLimit(joint_id, true);
					b3SphericalJoint_SetConeLimit(joint_id, (float)swing_span);
				}
				if (twist_span > 0.0) {
					b3SphericalJoint_EnableTwistLimit(joint_id, true);
					b3SphericalJoint_SetTwistLimits(joint_id, (float)(-twist_span * 0.5), (float)(twist_span * 0.5));
				}
			}
		} break;
		case PS3DE::JOINT_TYPE_6DOF: {
			// Box3D has no direct equivalent of Godot's generic 6DOF joint. A free spherical
			// joint is the closest usable approximation; the linear/angular limits and
			// motors are reported as unsupported.
			b3SphericalJointDef def = b3DefaultSphericalJointDef();
			fill_base(def.base);
			joint_id = b3CreateSphericalJoint(world, &def);
		} break;
		default:
			break;
	}

	if (joint_id.index1 > 0) {
		b3Joint_SetCollideConnected(joint_id, !disabled_collisions);
		if (body_a != nullptr) {
			body_a->joints.push_back(this);
		}
		if (body_b != nullptr && body_b != body_a) {
			body_b->joints.push_back(this);
		}
	}
}
