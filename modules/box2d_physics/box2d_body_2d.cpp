/**************************************************************************/
/*  box2d_body_2d.cpp                                                     */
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

#include "box2d_body_2d.h"

#include "box2d_direct_body_state_2d.h"
#include "box2d_space_2d.h"

#include "core/error/error_macros.h"
#include "servers/physics_2d/physics_server_2d_constants.h"

Box2DBody2D::Box2DBody2D() {
	type = TYPE_BODY;
	collision_layer = 1;
	collision_mask = 1;
	can_sleep = true;
}

Box2DBody2D::~Box2DBody2D() {
	if (direct_state != nullptr) {
		memdelete(direct_state);
		direct_state = nullptr;
	}
}

b2BodyType Box2DBody2D::get_body_type() const {
	switch (mode) {
		case PS2DE::BODY_MODE_STATIC:
			return b2_staticBody;
		case PS2DE::BODY_MODE_KINEMATIC:
			return b2_kinematicBody;
		default:
			return b2_dynamicBody;
	}
}

b2SurfaceMaterial Box2DBody2D::get_surface_material() const {
	b2SurfaceMaterial material = b2DefaultSurfaceMaterial();
	material.friction = (float)friction;
	material.restitution = (float)bounce;
	return material;
}

void Box2DBody2D::_configure_body_def(b2BodyDef &p_def) {
	p_def.type = get_body_type();
	p_def.linearDamping = (float)linear_damp;
	p_def.angularDamping = (float)angular_damp;
	p_def.gravityScale = (float)gravity_scale;
	p_def.fixedRotation = mode == PS2DE::BODY_MODE_RIGID_LINEAR;
	p_def.enableSleep = can_sleep;
	p_def.isAwake = !sleeping;
	p_def.isBullet = ccd_mode != PS2DE::CCD_MODE_DISABLED;
	p_def.isEnabled = true;
}

void Box2DBody2D::_on_body_created() {
	_apply_native_state();
	update_mass_properties();
	_update_surface_materials();
}

void Box2DBody2D::_apply_native_state() {
	if (!b2Body_IsValid(body_id)) {
		return;
	}

	if (mode == PS2DE::BODY_MODE_RIGID || mode == PS2DE::BODY_MODE_RIGID_LINEAR) {
		b2Body_SetAwake(body_id, !sleeping);
		b2Body_SetLinearVelocity(body_id, Box2DTypes::to_vec2(linear_velocity));
		b2Body_SetAngularVelocity(body_id, (float)angular_velocity);
		b2Body_SetFixedRotation(body_id, mode == PS2DE::BODY_MODE_RIGID_LINEAR);
		b2Body_SetBullet(body_id, ccd_mode != PS2DE::CCD_MODE_DISABLED);
		b2Body_EnableSleeping(body_id, can_sleep);
	}

	b2Body_SetGravityScale(body_id, (float)gravity_scale);
	b2Body_SetLinearDamping(body_id, (float)linear_damp);
	b2Body_SetAngularDamping(body_id, (float)angular_damp);
}

void Box2DBody2D::_read_native_state() {
	if (!b2Body_IsValid(body_id)) {
		return;
	}

	const Transform2D new_transform = Box2DTypes::from_world_transform(b2Body_GetTransform(body_id));
	if (new_transform != transform) {
		transform = new_transform;
		state_changed = true;
	}

	linear_velocity = Box2DTypes::from_vec2(b2Body_GetLinearVelocity(body_id));
	angular_velocity = (real_t)b2Body_GetAngularVelocity(body_id);

	const bool awake = b2Body_IsAwake(body_id);
	if (awake == sleeping) {
		sleeping = !awake;
		state_changed = true;
	}
}

void Box2DBody2D::_update_surface_materials() {
	if (!b2Body_IsValid(body_id)) {
		return;
	}
	const b2SurfaceMaterial material = get_surface_material();
	for (Box2DShapeInstance *instance : shape_instances) {
		for (const b2ShapeId &shape_id : instance->native_ids) {
			if (b2Shape_IsValid(shape_id)) {
				b2Shape_SetSurfaceMaterial(shape_id, &material);
			}
		}
	}
}

void Box2DBody2D::update_mass_properties() {
	if (!b2Body_IsValid(body_id) || mode == PS2DE::BODY_MODE_STATIC || mode == PS2DE::BODY_MODE_KINEMATIC) {
		return;
	}

	b2Body_UpdateMassFromShapes(body_id);
	b2MassData mass_data = b2Body_GetMassData(body_id);

	if (mass_data.mass <= 0.0f) {
		return;
	}

	const real_t target_mass = mass > 0.0 ? mass : mass_data.mass;
	const real_t scale = target_mass / (real_t)mass_data.mass;

	mass_data.mass = (float)target_mass;
	mass_data.rotationalInertia = (float)(mass_data.rotationalInertia * scale);

	if (inertia > 0.0) {
		mass_data.rotationalInertia = (float)inertia;
	}

	if (!center_of_mass.is_zero_approx()) {
		mass_data.center = Box2DTypes::to_vec2(center_of_mass);
	}

	b2Body_SetMassData(body_id, mass_data);
}

void Box2DBody2D::reset_mass_properties() {
	mass = 0.0;
	inertia = 0.0;
	center_of_mass = Vector2();
	update_mass_properties();
}

real_t Box2DBody2D::get_inverse_mass() const {
	if (!b2Body_IsValid(body_id)) {
		return 0.0;
	}
	const real_t m = b2Body_GetMass(body_id);
	return m > 0.0 ? 1.0 / m : 0.0;
}

real_t Box2DBody2D::get_inverse_inertia() const {
	if (!b2Body_IsValid(body_id)) {
		return 0.0;
	}
	const real_t i = b2Body_GetRotationalInertia(body_id);
	return i > 0.0 ? 1.0 / i : 0.0;
}

Vector2 Box2DBody2D::get_velocity_in_local_point(const Vector2 &p_local_point) const {
	if (!b2Body_IsValid(body_id)) {
		return linear_velocity + Vector2(-angular_velocity * p_local_point.y, angular_velocity * p_local_point.x);
	}
	return Box2DTypes::from_vec2(b2Body_GetLocalPointVelocity(body_id, Box2DTypes::to_vec2(p_local_point)));
}

void Box2DBody2D::set_mode(PS2DE::BodyMode p_mode) {
	if (mode == p_mode) {
		return;
	}

	mode = p_mode;

	if (mode == PS2DE::BODY_MODE_STATIC || mode == PS2DE::BODY_MODE_KINEMATIC) {
		linear_velocity = Vector2();
		angular_velocity = 0.0;
		sleeping = true;
	}

	if (b2Body_IsValid(body_id)) {
		b2Body_SetType(body_id, get_body_type());
		b2Body_SetFixedRotation(body_id, mode == PS2DE::BODY_MODE_RIGID_LINEAR);
		_apply_native_state();
		update_mass_properties();
	}

	state_changed = true;
}

void Box2DBody2D::set_param(PS2DE::BodyParameter p_param, const Variant &p_value) {
	switch (p_param) {
		case PS2DE::BODY_PARAM_BOUNCE: {
			bounce = p_value;
			_update_surface_materials();
		} break;
		case PS2DE::BODY_PARAM_FRICTION: {
			friction = p_value;
			_update_surface_materials();
		} break;
		case PS2DE::BODY_PARAM_MASS: {
			const real_t new_mass = p_value;
			mass = new_mass > 0.0 ? new_mass : 0.0;
			update_mass_properties();
		} break;
		case PS2DE::BODY_PARAM_INERTIA: {
			inertia = p_value;
			update_mass_properties();
		} break;
		case PS2DE::BODY_PARAM_CENTER_OF_MASS: {
			center_of_mass = p_value;
			update_mass_properties();
		} break;
		case PS2DE::BODY_PARAM_GRAVITY_SCALE: {
			gravity_scale = p_value;
			if (b2Body_IsValid(body_id)) {
				b2Body_SetGravityScale(body_id, (float)gravity_scale);
			}
		} break;
		case PS2DE::BODY_PARAM_LINEAR_DAMP_MODE: {
			linear_damp_mode = (PS2DE::BodyDampMode)(int)p_value;
		} break;
		case PS2DE::BODY_PARAM_ANGULAR_DAMP_MODE: {
			angular_damp_mode = (PS2DE::BodyDampMode)(int)p_value;
		} break;
		case PS2DE::BODY_PARAM_LINEAR_DAMP: {
			linear_damp = p_value;
			if (b2Body_IsValid(body_id)) {
				b2Body_SetLinearDamping(body_id, (float)linear_damp);
			}
		} break;
		case PS2DE::BODY_PARAM_ANGULAR_DAMP: {
			angular_damp = p_value;
			if (b2Body_IsValid(body_id)) {
				b2Body_SetAngularDamping(body_id, (float)angular_damp);
			}
		} break;
		default: {
			ERR_FAIL_MSG(vformat("Box2D physics: unhandled body parameter '%d'.", (int)p_param));
		} break;
	}
}

Variant Box2DBody2D::get_param(PS2DE::BodyParameter p_param) const {
	switch (p_param) {
		case PS2DE::BODY_PARAM_BOUNCE:
			return bounce;
		case PS2DE::BODY_PARAM_FRICTION:
			return friction;
		case PS2DE::BODY_PARAM_MASS:
			return mass > 0.0 ? mass : real_t(1.0);
		case PS2DE::BODY_PARAM_INERTIA:
			return inertia;
		case PS2DE::BODY_PARAM_CENTER_OF_MASS:
			return center_of_mass;
		case PS2DE::BODY_PARAM_GRAVITY_SCALE:
			return gravity_scale;
		case PS2DE::BODY_PARAM_LINEAR_DAMP_MODE:
			return (int)linear_damp_mode;
		case PS2DE::BODY_PARAM_ANGULAR_DAMP_MODE:
			return (int)angular_damp_mode;
		case PS2DE::BODY_PARAM_LINEAR_DAMP:
			return linear_damp;
		case PS2DE::BODY_PARAM_ANGULAR_DAMP:
			return angular_damp;
		default:
			ERR_FAIL_V_MSG(Variant(), vformat("Box2D physics: unhandled body parameter '%d'.", (int)p_param));
	}
}

void Box2DBody2D::set_state(PS2DE::BodyState p_state, const Variant &p_value) {
	switch (p_state) {
		case PS2DE::BODY_STATE_TRANSFORM: {
			const Transform2D new_transform = p_value;
			transform = new_transform;
			if (b2Body_IsValid(body_id)) {
				if (mode == PS2DE::BODY_MODE_KINEMATIC) {
					b2Body_SetTargetTransform(body_id, Box2DTypes::to_world_transform(new_transform), (float)last_step, true);
				} else {
					b2Body_SetTransform(body_id, Box2DTypes::to_pos(new_transform.get_origin()), Box2DTypes::to_rot(new_transform.get_rotation()));
				}
				if (mode == PS2DE::BODY_MODE_RIGID || mode == PS2DE::BODY_MODE_RIGID_LINEAR) {
					b2Body_SetAwake(body_id, true);
					sleeping = false;
				}
			}
			state_changed = true;
		} break;
		case PS2DE::BODY_STATE_LINEAR_VELOCITY: {
			linear_velocity = p_value;
			if (b2Body_IsValid(body_id) && (mode == PS2DE::BODY_MODE_RIGID || mode == PS2DE::BODY_MODE_RIGID_LINEAR)) {
				b2Body_SetLinearVelocity(body_id, Box2DTypes::to_vec2(linear_velocity));
			}
		} break;
		case PS2DE::BODY_STATE_ANGULAR_VELOCITY: {
			angular_velocity = p_value;
			if (b2Body_IsValid(body_id) && (mode == PS2DE::BODY_MODE_RIGID || mode == PS2DE::BODY_MODE_RIGID_LINEAR)) {
				b2Body_SetAngularVelocity(body_id, (float)angular_velocity);
			}
		} break;
		case PS2DE::BODY_STATE_SLEEPING: {
			set_sleeping(p_value);
		} break;
		case PS2DE::BODY_STATE_CAN_SLEEP: {
			set_can_sleep(p_value);
		} break;
	}
}

Variant Box2DBody2D::get_state(PS2DE::BodyState p_state) const {
	switch (p_state) {
		case PS2DE::BODY_STATE_TRANSFORM:
			return transform;
		case PS2DE::BODY_STATE_LINEAR_VELOCITY:
			return linear_velocity;
		case PS2DE::BODY_STATE_ANGULAR_VELOCITY:
			return angular_velocity;
		case PS2DE::BODY_STATE_SLEEPING:
			return sleeping;
		case PS2DE::BODY_STATE_CAN_SLEEP:
			return can_sleep;
		default:
			ERR_FAIL_V(Variant());
	}
}

void Box2DBody2D::set_sleeping(bool p_sleeping) {
	sleeping = p_sleeping;
	if (b2Body_IsValid(body_id)) {
		b2Body_SetAwake(body_id, !p_sleeping);
	}
	state_changed = true;
}

void Box2DBody2D::set_can_sleep(bool p_can_sleep) {
	can_sleep = p_can_sleep;
	if (b2Body_IsValid(body_id)) {
		b2Body_EnableSleeping(body_id, can_sleep);
	}
}

void Box2DBody2D::apply_central_impulse(const Vector2 &p_impulse) {
	if (!b2Body_IsValid(body_id) || (mode != PS2DE::BODY_MODE_RIGID && mode != PS2DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	b2Body_ApplyLinearImpulseToCenter(body_id, Box2DTypes::to_vec2(p_impulse), true);
	linear_velocity = Box2DTypes::from_vec2(b2Body_GetLinearVelocity(body_id));
	sleeping = false;
}

void Box2DBody2D::apply_impulse(const Vector2 &p_impulse, const Vector2 &p_position) {
	if (!b2Body_IsValid(body_id) || (mode != PS2DE::BODY_MODE_RIGID && mode != PS2DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	const Vector2 world_position = transform.get_origin() + p_position;
	b2Body_ApplyLinearImpulse(body_id, Box2DTypes::to_vec2(p_impulse), Box2DTypes::to_pos(world_position), true);
	linear_velocity = Box2DTypes::from_vec2(b2Body_GetLinearVelocity(body_id));
	angular_velocity = (real_t)b2Body_GetAngularVelocity(body_id);
	sleeping = false;
}

void Box2DBody2D::apply_torque_impulse(real_t p_impulse) {
	if (!b2Body_IsValid(body_id) || (mode != PS2DE::BODY_MODE_RIGID && mode != PS2DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	b2Body_ApplyAngularImpulse(body_id, (float)p_impulse, true);
	angular_velocity = (real_t)b2Body_GetAngularVelocity(body_id);
	sleeping = false;
}

void Box2DBody2D::apply_central_force(const Vector2 &p_force) {
	if (!b2Body_IsValid(body_id) || (mode != PS2DE::BODY_MODE_RIGID && mode != PS2DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	b2Body_ApplyForceToCenter(body_id, Box2DTypes::to_vec2(p_force), true);
	sleeping = false;
}

void Box2DBody2D::apply_force(const Vector2 &p_force, const Vector2 &p_position) {
	if (!b2Body_IsValid(body_id) || (mode != PS2DE::BODY_MODE_RIGID && mode != PS2DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	const Vector2 world_position = transform.get_origin() + p_position;
	b2Body_ApplyForce(body_id, Box2DTypes::to_vec2(p_force), Box2DTypes::to_pos(world_position), true);
	sleeping = false;
}

void Box2DBody2D::apply_torque(real_t p_torque) {
	if (!b2Body_IsValid(body_id) || (mode != PS2DE::BODY_MODE_RIGID && mode != PS2DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	b2Body_ApplyTorque(body_id, (float)p_torque, true);
	sleeping = false;
}

void Box2DBody2D::set_axis_velocity(const Vector2 &p_axis_velocity) {
	const Vector2 axis = p_axis_velocity.normalized();
	linear_velocity -= axis * axis.dot(linear_velocity);
	linear_velocity += axis * axis.dot(p_axis_velocity);
	if (b2Body_IsValid(body_id)) {
		b2Body_SetLinearVelocity(body_id, Box2DTypes::to_vec2(linear_velocity));
	}
}

Box2DPhysicsDirectBodyState2D *Box2DBody2D::get_direct_state() {
	if (direct_state == nullptr) {
		direct_state = memnew(Box2DPhysicsDirectBodyState2D);
		direct_state->set_body(this);
	}
	return direct_state;
}

void Box2DBody2D::pre_step(real_t p_step) {
	last_step = p_step;

	if (!b2Body_IsValid(body_id)) {
		return;
	}

	if ((mode == PS2DE::BODY_MODE_RIGID || mode == PS2DE::BODY_MODE_RIGID_LINEAR) && !omit_force_integration) {
		if (!constant_force.is_zero_approx()) {
			b2Body_ApplyForceToCenter(body_id, Box2DTypes::to_vec2(constant_force), true);
		}
		if (!Math::is_zero_approx(constant_torque)) {
			b2Body_ApplyTorque(body_id, (float)constant_torque, true);
		}
	}

	applied_force = Vector2();
	applied_torque = 0.0;
}

void Box2DBody2D::post_step() {
	if (!b2Body_IsValid(body_id)) {
		return;
	}

	const bool was_sleeping = sleeping;
	_read_native_state();

	if (max_contacts_reported > 0) {
		_collect_contacts();
	} else if (!contacts.is_empty()) {
		contacts.clear();
	}

	if (state_changed || was_sleeping != sleeping || !sleeping) {
		query_pending = true;
	} else if (force_integration_callback.is_valid()) {
		query_pending = true;
	}

	state_changed = false;
}

void Box2DBody2D::_collect_contacts() {
	contacts.clear();

	if (!b2Body_IsValid(body_id)) {
		return;
	}

	const int capacity = b2Body_GetContactCapacity(body_id);
	if (capacity <= 0) {
		return;
	}

	LocalVector<b2ContactData> contact_data;
	contact_data.resize(capacity);
	const int count = b2Body_GetContactData(body_id, contact_data.ptr(), capacity);
	if (count <= 0) {
		return;
	}

	const int max_contacts = MIN(max_contacts_reported, PS2DC::MAX_CONTACTS_REPORTED_2D_MAX);

	for (int i = 0; i < count && (int)contacts.size() < max_contacts; i++) {
		const b2ContactData &data = contact_data[i];
		const bool own_is_a = b2Shape_GetBody(data.shapeIdA).index1 == body_id.index1;
		const b2ShapeId own_shape = own_is_a ? data.shapeIdA : data.shapeIdB;
		const b2ShapeId other_shape = own_is_a ? data.shapeIdB : data.shapeIdA;

		Box2DShapeInstance *own_instance = find_shape_instance(own_shape);
		if (own_instance == nullptr) {
			continue;
		}

		const b2BodyId other_body_id = b2Shape_GetBody(other_shape);
		Box2DCollisionObject2D *other = (Box2DCollisionObject2D *)b2Body_GetUserData(other_body_id);
		if (other == nullptr) {
			continue;
		}
		Box2DShapeInstance *other_instance = other->find_shape_instance(other_shape);

		const Vector2 center_a = Box2DTypes::from_pos(b2Body_GetWorldCenter(b2Shape_GetBody(data.shapeIdA)));
		const Vector2 center_b = Box2DTypes::from_pos(b2Body_GetWorldCenter(b2Shape_GetBody(data.shapeIdB)));

		const b2Manifold &manifold = data.manifold;
		const Vector2 world_normal = Box2DTypes::from_vec2(manifold.normal);
		const Vector2 own_normal = own_is_a ? -world_normal : world_normal;

		for (int p = 0; p < manifold.pointCount && (int)contacts.size() < max_contacts; p++) {
			const b2ManifoldPoint &point = manifold.points[p];

			const Vector2 world_a = center_a + Box2DTypes::from_vec2(point.anchorA);
			const Vector2 world_b = center_b + Box2DTypes::from_vec2(point.anchorB);

			const real_t depth = -(real_t)point.separation;
			if (depth < contacts_reported_depth_threshold) {
				continue;
			}

			Contact contact;
			contact.position = own_is_a ? world_a : world_b;
			contact.collider_position = own_is_a ? world_b : world_a;
			contact.normal = own_normal;
			contact.impulse = own_normal * (real_t)point.totalNormalImpulse;
			contact.local_shape = own_instance->index;
			contact.collider_shape = other_instance != nullptr ? other_instance->index : 0;
			contact.collider_id = other->instance_id;
			contact.collider_rid = other->rid;
			contact.depth = depth;
			contact.linear_velocity_at_position = Box2DTypes::from_vec2(b2Body_GetWorldPointVelocity(body_id, Box2DTypes::to_pos(contact.position)));
			contact.collider_linear_velocity_at_position = Box2DTypes::from_vec2(b2Body_GetWorldPointVelocity(other_body_id, Box2DTypes::to_pos(contact.position)));

			contacts.push_back(contact);
		}
	}
}

void Box2DBody2D::call_queries() {
	if (!query_pending) {
		return;
	}
	query_pending = false;

	Variant direct_state_variant = get_direct_state();

	if (force_integration_callback.is_valid()) {
		const Variant *argv[2] = { &direct_state_variant, &force_integration_userdata };
		const int argc = force_integration_userdata.get_type() == Variant::NIL ? 1 : 2;
		Callable::CallError ce;
		Variant result;
		force_integration_callback.callp(argv, argc, result, ce);
		if (ce.error != Callable::CallError::CALL_OK && ce.error != Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL) {
			ERR_PRINT_ONCE(vformat("Box2D physics: failed to call the force integration callback: %s", Variant::get_callable_error_text(force_integration_callback, argv, argc, ce)));
		}
	}

	if (state_sync_callback.is_valid()) {
		const Variant *argv[1] = { &direct_state_variant };
		Callable::CallError ce;
		Variant result;
		state_sync_callback.callp(argv, 1, result, ce);
		if (ce.error != Callable::CallError::CALL_OK && ce.error != Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL) {
			ERR_PRINT_ONCE(vformat("Box2D physics: failed to call the state sync callback: %s", Variant::get_callable_error_text(state_sync_callback, argv, 1, ce)));
		}
	}
}

void Box2DBody2D::_on_shapes_changed() {
	update_mass_properties();
	_update_surface_materials();
}
