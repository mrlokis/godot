/**************************************************************************/
/*  box3d_body_3d.cpp                                                     */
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

#include "box3d_body_3d.h"

#include "box3d_direct_body_state_3d.h"
#include "box3d_space_3d.h"

#include "core/error/error_macros.h"
#include "servers/physics_3d/physics_server_3d_constants.h"

#include <cfloat>

Box3DBody3D::Box3DBody3D() {
	type = TYPE_BODY;
	collision_layer = 1;
	collision_mask = 1;
	can_sleep = true;
}

Box3DBody3D::~Box3DBody3D() {
	if (direct_state != nullptr) {
		memdelete(direct_state);
		direct_state = nullptr;
	}
}

b3BodyType Box3DBody3D::get_body_type() const {
	switch (mode) {
		case PS3DE::BODY_MODE_STATIC:
			return b3_staticBody;
		case PS3DE::BODY_MODE_KINEMATIC:
			return b3_kinematicBody;
		default:
			return b3_dynamicBody;
	}
}

b3SurfaceMaterial Box3DBody3D::get_surface_material() const {
	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	material.friction = (float)friction;
	material.restitution = (float)bounce;
	return material;
}

void Box3DBody3D::_configure_body_def(b3BodyDef &p_def) {
	p_def.type = get_body_type();
	p_def.linearDamping = (float)linear_damp;
	p_def.angularDamping = (float)angular_damp;
	p_def.gravityScale = (float)gravity_scale;
	p_def.fixedRotation = (mode == PS3DE::BODY_MODE_RIGID_LINEAR) || ((locked_axes & 0x38) == 0x38);
	p_def.enableSleep = can_sleep;
	p_def.isAwake = !sleeping;
	p_def.isBullet = ccd;
	p_def.isEnabled = true;
}

void Box3DBody3D::_on_body_created() {
	_apply_native_state();
	update_mass_properties();
	_update_surface_materials();
}

void Box3DBody3D::_apply_native_state() {
	if (body_id.index1 <= 0) {
		return;
	}

	if (mode == PS3DE::BODY_MODE_RIGID || mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
		b3Body_SetAwake(body_id, !sleeping);
		b3Body_SetLinearVelocity(body_id, Box3DTypes::to_vec3(linear_velocity));
		b3Body_SetAngularVelocity(body_id, Box3DTypes::to_vec3(angular_velocity));
		b3Body_SetFixedRotation(body_id, (mode == PS3DE::BODY_MODE_RIGID_LINEAR) || ((locked_axes & 0x38) == 0x38));
		b3Body_SetBullet(body_id, ccd);
		b3Body_EnableSleep(body_id, can_sleep);
	}

	b3Body_SetGravityScale(body_id, (float)gravity_scale);
	b3Body_SetLinearDamping(body_id, (float)linear_damp);
	b3Body_SetAngularDamping(body_id, (float)angular_damp);
}

void Box3DBody3D::_read_native_state() {
	if (body_id.index1 <= 0) {
		return;
	}

	const b3WorldTransform native_transform = b3Body_GetTransform(body_id);
	const Transform3D new_transform = Box3DTypes::from_world_transform(native_transform);

	if (new_transform != transform) {
		transform = new_transform;
		state_changed = true;
	}

	linear_velocity = Box3DTypes::from_vec3(b3Body_GetLinearVelocity(body_id));
	angular_velocity = Box3DTypes::from_vec3(b3Body_GetAngularVelocity(body_id));

	const bool awake = b3Body_IsAwake(body_id);
	if (awake == sleeping) {
		sleeping = !awake;
		state_changed = true;
	}
}

void Box3DBody3D::_update_surface_materials() {
	if (body_id.index1 <= 0) {
		return;
	}
	const b3SurfaceMaterial material = get_surface_material();
	for (Box3DShapeInstance *instance : shape_instances) {
		if (instance->has_native_shape()) {
			b3Shape_SetSurfaceMaterial(instance->native_id, material);
		}
	}
}

void Box3DBody3D::update_mass_properties() {
	if (body_id.index1 <= 0 || mode == PS3DE::BODY_MODE_STATIC || mode == PS3DE::BODY_MODE_KINEMATIC) {
		return;
	}

	b3Body_ApplyMassFromShapes(body_id);
	b3MassData mass_data = b3Body_GetMassData(body_id);

	if (mass_data.mass <= 0.0f) {
		return;
	}

	const real_t target_mass = mass > 0.0 ? mass : mass_data.mass;
	const real_t scale = target_mass / (real_t)mass_data.mass;

	mass_data.mass = (float)target_mass;
	mass_data.inertia.cx = b3MulSV((float)scale, mass_data.inertia.cx);
	mass_data.inertia.cy = b3MulSV((float)scale, mass_data.inertia.cy);
	mass_data.inertia.cz = b3MulSV((float)scale, mass_data.inertia.cz);

	if (!inertia.is_zero_approx()) {
		mass_data.inertia.cx.x = (float)inertia.x;
		mass_data.inertia.cy.y = (float)inertia.y;
		mass_data.inertia.cz.z = (float)inertia.z;
	}

	if (!center_of_mass.is_zero_approx()) {
		mass_data.center = Box3DTypes::to_vec3(center_of_mass);
	}

	b3Body_SetMassData(body_id, mass_data);
}

void Box3DBody3D::reset_mass_properties() {
	mass = 0.0;
	inertia = Vector3();
	center_of_mass = Vector3();
	update_mass_properties();
}

real_t Box3DBody3D::get_inverse_mass() const {
	if (body_id.index1 <= 0) {
		return 0.0;
	}
	return b3Body_GetInverseMass(body_id);
}

Basis Box3DBody3D::get_inverse_inertia_tensor() const {
	if (body_id.index1 <= 0) {
		return Basis();
	}
	const b3Matrix3 matrix = b3Body_GetWorldInverseRotationalInertia(body_id);
	return Box3DTypes::from_matrix3(matrix);
}

Vector3 Box3DBody3D::get_velocity_in_local_point(const Vector3 &p_local_point) const {
	if (body_id.index1 <= 0) {
		return linear_velocity + angular_velocity.cross(p_local_point);
	}
	return Box3DTypes::from_vec3(b3Body_GetLocalPointVelocity(body_id, Box3DTypes::to_vec3(p_local_point)));
}

void Box3DBody3D::set_mode(PS3DE::BodyMode p_mode) {
	if (mode == p_mode) {
		return;
	}

	if (p_mode != PS3DE::BODY_MODE_STATIC) {
		for (const Box3DShapeInstance *instance : shape_instances) {
			if (instance->shape != nullptr && instance->shape->type == PS3DE::SHAPE_HEIGHTMAP) {
				// Box3D can deadlock its world when a height-field body changes type, and
				// height fields are static-only anyway.
				WARN_PRINT_ONCE("Box3D physics: heightmap shapes are only supported on static bodies, so the body mode is not changed.");
				return;
			}
		}
	}

	mode = p_mode;

	if (mode == PS3DE::BODY_MODE_STATIC || mode == PS3DE::BODY_MODE_KINEMATIC) {
		linear_velocity = Vector3();
		angular_velocity = Vector3();
		sleeping = true;
	}

	if (body_id.index1 > 0) {
		b3Body_SetType(body_id, get_body_type());
		b3Body_SetFixedRotation(body_id, (mode == PS3DE::BODY_MODE_RIGID_LINEAR) || ((locked_axes & 0x38) == 0x38));
		_apply_native_state();
		update_mass_properties();
	}

	state_changed = true;
}

void Box3DBody3D::set_param(PS3DE::BodyParameter p_param, const Variant &p_value) {
	switch (p_param) {
		case PS3DE::BODY_PARAM_BOUNCE: {
			bounce = p_value;
			_update_surface_materials();
		} break;
		case PS3DE::BODY_PARAM_FRICTION: {
			friction = p_value;
			_update_surface_materials();
		} break;
		case PS3DE::BODY_PARAM_MASS: {
			const real_t new_mass = p_value;
			mass = new_mass > 0.0 ? new_mass : 0.0;
			update_mass_properties();
		} break;
		case PS3DE::BODY_PARAM_INERTIA: {
			inertia = p_value;
			update_mass_properties();
		} break;
		case PS3DE::BODY_PARAM_CENTER_OF_MASS: {
			center_of_mass = p_value;
			update_mass_properties();
		} break;
		case PS3DE::BODY_PARAM_GRAVITY_SCALE: {
			gravity_scale = p_value;
			if (body_id.index1 > 0) {
				b3Body_SetGravityScale(body_id, (float)gravity_scale);
			}
		} break;
		case PS3DE::BODY_PARAM_LINEAR_DAMP_MODE: {
			linear_damp_mode = (PS3DE::BodyDampMode)(int)p_value;
		} break;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP_MODE: {
			angular_damp_mode = (PS3DE::BodyDampMode)(int)p_value;
		} break;
		case PS3DE::BODY_PARAM_LINEAR_DAMP: {
			linear_damp = p_value;
			if (body_id.index1 > 0) {
				b3Body_SetLinearDamping(body_id, (float)linear_damp);
			}
		} break;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP: {
			angular_damp = p_value;
			if (body_id.index1 > 0) {
				b3Body_SetAngularDamping(body_id, (float)angular_damp);
			}
		} break;
		case PS3DE::BODY_PARAM_MAX: {
			ERR_FAIL_MSG("Box3D physics: invalid body parameter.");
		} break;
		default: {
			ERR_FAIL_MSG(vformat("Box3D physics: unhandled body parameter '%d'.", (int)p_param));
		} break;
	}
}

Variant Box3DBody3D::get_param(PS3DE::BodyParameter p_param) const {
	switch (p_param) {
		case PS3DE::BODY_PARAM_BOUNCE:
			return bounce;
		case PS3DE::BODY_PARAM_FRICTION:
			return friction;
		case PS3DE::BODY_PARAM_MASS:
			return mass > 0.0 ? mass : real_t(1.0);
		case PS3DE::BODY_PARAM_INERTIA:
			return inertia;
		case PS3DE::BODY_PARAM_CENTER_OF_MASS:
			return center_of_mass;
		case PS3DE::BODY_PARAM_GRAVITY_SCALE:
			return gravity_scale;
		case PS3DE::BODY_PARAM_LINEAR_DAMP_MODE:
			return (int)linear_damp_mode;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP_MODE:
			return (int)angular_damp_mode;
		case PS3DE::BODY_PARAM_LINEAR_DAMP:
			return linear_damp;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP:
			return angular_damp;
		default:
			ERR_FAIL_V_MSG(Variant(), vformat("Box3D physics: unhandled body parameter '%d'.", (int)p_param));
	}
}

void Box3DBody3D::set_state(PS3DE::BodyState p_state, const Variant &p_value) {
	switch (p_state) {
		case PS3DE::BODY_STATE_TRANSFORM: {
			const Transform3D new_transform = p_value;
			transform = new_transform;
			if (body_id.index1 > 0) {
				if (mode == PS3DE::BODY_MODE_KINEMATIC) {
					b3Body_SetTargetTransform(body_id, Box3DTypes::to_world_transform(new_transform), (float)last_step, true);
				} else {
					b3Body_SetTransform(body_id, Box3DTypes::to_pos(new_transform.origin), Box3DTypes::to_quat(new_transform.basis.get_rotation_quaternion()));
				}
				if (mode == PS3DE::BODY_MODE_RIGID || mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
					b3Body_SetAwake(body_id, true);
					sleeping = false;
				}
			}
			state_changed = true;
		} break;
		case PS3DE::BODY_STATE_LINEAR_VELOCITY: {
			linear_velocity = p_value;
			if (body_id.index1 > 0 && (mode == PS3DE::BODY_MODE_RIGID || mode == PS3DE::BODY_MODE_RIGID_LINEAR)) {
				b3Body_SetLinearVelocity(body_id, Box3DTypes::to_vec3(linear_velocity));
			}
		} break;
		case PS3DE::BODY_STATE_ANGULAR_VELOCITY: {
			angular_velocity = p_value;
			if (body_id.index1 > 0 && (mode == PS3DE::BODY_MODE_RIGID || mode == PS3DE::BODY_MODE_RIGID_LINEAR)) {
				b3Body_SetAngularVelocity(body_id, Box3DTypes::to_vec3(angular_velocity));
			}
		} break;
		case PS3DE::BODY_STATE_SLEEPING: {
			set_sleeping(p_value);
		} break;
		case PS3DE::BODY_STATE_CAN_SLEEP: {
			set_can_sleep(p_value);
		} break;
	}
}

Variant Box3DBody3D::get_state(PS3DE::BodyState p_state) const {
	switch (p_state) {
		case PS3DE::BODY_STATE_TRANSFORM:
			return transform;
		case PS3DE::BODY_STATE_LINEAR_VELOCITY:
			return linear_velocity;
		case PS3DE::BODY_STATE_ANGULAR_VELOCITY:
			return angular_velocity;
		case PS3DE::BODY_STATE_SLEEPING:
			return sleeping;
		case PS3DE::BODY_STATE_CAN_SLEEP:
			return can_sleep;
		default:
			ERR_FAIL_V(Variant());
	}
}

void Box3DBody3D::set_sleeping(bool p_sleeping) {
	sleeping = p_sleeping;
	if (body_id.index1 > 0) {
		b3Body_SetAwake(body_id, !p_sleeping);
	}
	state_changed = true;
}

void Box3DBody3D::set_can_sleep(bool p_can_sleep) {
	can_sleep = p_can_sleep;
	if (body_id.index1 > 0) {
		b3Body_EnableSleep(body_id, can_sleep);
	}
}

void Box3DBody3D::apply_central_impulse(const Vector3 &p_impulse) {
	if (body_id.index1 <= 0 || (mode != PS3DE::BODY_MODE_RIGID && mode != PS3DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	b3Body_ApplyLinearImpulseToCenter(body_id, Box3DTypes::to_vec3(p_impulse), true);
	linear_velocity = Box3DTypes::from_vec3(b3Body_GetLinearVelocity(body_id));
	sleeping = false;
}

void Box3DBody3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	if (body_id.index1 <= 0 || (mode != PS3DE::BODY_MODE_RIGID && mode != PS3DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	const Vector3 world_position = transform.origin + p_position;
	b3Body_ApplyLinearImpulse(body_id, Box3DTypes::to_vec3(p_impulse), Box3DTypes::to_pos(world_position), true);
	linear_velocity = Box3DTypes::from_vec3(b3Body_GetLinearVelocity(body_id));
	angular_velocity = Box3DTypes::from_vec3(b3Body_GetAngularVelocity(body_id));
	sleeping = false;
}

void Box3DBody3D::apply_torque_impulse(const Vector3 &p_impulse) {
	if (body_id.index1 <= 0 || (mode != PS3DE::BODY_MODE_RIGID && mode != PS3DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	b3Body_ApplyAngularImpulse(body_id, Box3DTypes::to_vec3(p_impulse), true);
	angular_velocity = Box3DTypes::from_vec3(b3Body_GetAngularVelocity(body_id));
	sleeping = false;
}

void Box3DBody3D::apply_central_force(const Vector3 &p_force) {
	if (body_id.index1 <= 0 || (mode != PS3DE::BODY_MODE_RIGID && mode != PS3DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	b3Body_ApplyForceToCenter(body_id, Box3DTypes::to_vec3(p_force), true);
	sleeping = false;
}

void Box3DBody3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	if (body_id.index1 <= 0 || (mode != PS3DE::BODY_MODE_RIGID && mode != PS3DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	const Vector3 world_position = transform.origin + p_position;
	b3Body_ApplyForce(body_id, Box3DTypes::to_vec3(p_force), Box3DTypes::to_pos(world_position), true);
	sleeping = false;
}

void Box3DBody3D::apply_torque(const Vector3 &p_torque) {
	if (body_id.index1 <= 0 || (mode != PS3DE::BODY_MODE_RIGID && mode != PS3DE::BODY_MODE_RIGID_LINEAR) || omit_force_integration) {
		return;
	}
	b3Body_ApplyTorque(body_id, Box3DTypes::to_vec3(p_torque), true);
	sleeping = false;
}

void Box3DBody3D::set_axis_velocity(const Vector3 &p_axis_velocity) {
	const Vector3 axis = p_axis_velocity.normalized();
	linear_velocity -= axis * axis.dot(linear_velocity);
	linear_velocity += axis * axis.dot(p_axis_velocity);
	if (body_id.index1 > 0) {
		b3Body_SetLinearVelocity(body_id, Box3DTypes::to_vec3(linear_velocity));
	}
}

void Box3DBody3D::set_axis_lock(PS3DE::BodyAxis p_axis, bool p_lock) {
	const uint32_t bit = (uint32_t)p_axis;
	if (p_lock) {
		locked_axes |= bit;
	} else {
		locked_axes &= ~bit;
	}

	if (body_id.index1 > 0) {
		b3Body_SetFixedRotation(body_id, (mode == PS3DE::BODY_MODE_RIGID_LINEAR) || ((locked_axes & 0x38) == 0x38));
	}

	if ((locked_axes & 0x07) != 0) {
		WARN_PRINT_ONCE("Box3D physics: partial linear axis locks are not supported yet and will be ignored.");
	}
}

bool Box3DBody3D::is_axis_locked(PS3DE::BodyAxis p_axis) const {
	return (locked_axes & (uint32_t)p_axis) != 0;
}

Box3DPhysicsDirectBodyState3D *Box3DBody3D::get_direct_state() {
	if (direct_state == nullptr) {
		direct_state = memnew(Box3DPhysicsDirectBodyState3D);
		direct_state->set_body(this);
	}
	return direct_state;
}

void Box3DBody3D::pre_step(real_t p_step) {
	last_step = p_step;

	if (body_id.index1 <= 0) {
		return;
	}

	if ((mode == PS3DE::BODY_MODE_RIGID || mode == PS3DE::BODY_MODE_RIGID_LINEAR) && !omit_force_integration) {
		if (!constant_force.is_zero_approx()) {
			b3Body_ApplyForceToCenter(body_id, Box3DTypes::to_vec3(constant_force), true);
		}
		if (!constant_torque.is_zero_approx()) {
			b3Body_ApplyTorque(body_id, Box3DTypes::to_vec3(constant_torque), true);
		}
	}

	applied_force = Vector3();
	applied_torque = Vector3();
}

void Box3DBody3D::post_step() {
	if (body_id.index1 <= 0) {
		return;
	}

	const bool was_sleeping = sleeping;
	_read_native_state();

	if (max_contacts_reported > 0) {
		_collect_contacts();
	} else if (!contacts.is_empty()) {
		contacts.clear();
	}

	// Awake bodies are queried every step (like the reference servers), sleeping bodies only
	// when their state actually changed, e.g. on the transition itself.
	if (state_changed || was_sleeping != sleeping || !sleeping) {
		query_pending = true;
	} else if (force_integration_callback.is_valid()) {
		query_pending = true;
	}

	state_changed = false;
}

void Box3DBody3D::_collect_contacts() {
	contacts.clear();

	if (body_id.index1 <= 0) {
		return;
	}

	const int capacity = b3Body_GetContactCapacity(body_id);
	if (capacity <= 0) {
		return;
	}

	LocalVector<b3ContactData> contact_data;
	contact_data.resize(capacity);
	const int count = b3Body_GetContactData(body_id, contact_data.ptr(), capacity);
	if (count <= 0) {
		return;
	}

	const int max_contacts = MIN(max_contacts_reported, PS3DC::MAX_CONTACTS_REPORTED_3D_MAX);

	for (int i = 0; i < count && (int)contacts.size() < max_contacts; i++) {
		const b3ContactData &data = contact_data[i];

		const bool own_is_a = b3Shape_GetBody(data.shapeIdA).index1 == body_id.index1;
		const b3ShapeId own_shape = own_is_a ? data.shapeIdA : data.shapeIdB;
		const b3ShapeId other_shape = own_is_a ? data.shapeIdB : data.shapeIdA;

		Box3DShapeInstance *own_instance = find_shape_instance(own_shape);
		if (own_instance == nullptr) {
			continue;
		}

		const b3BodyId other_body_id = b3Shape_GetBody(other_shape);
		Box3DCollisionObject3D *other = (Box3DCollisionObject3D *)b3Body_GetUserData(other_body_id);
		if (other == nullptr) {
			continue;
		}
		Box3DShapeInstance *other_instance = other->find_shape_instance(other_shape);

		// Manifold anchors are world-space vectors from each body's center of mass to the
		// contact point (not body-local offsets).
		const Vector3 center_a = Box3DTypes::from_pos(b3Body_GetWorldCenter(b3Shape_GetBody(data.shapeIdA)));
		const Vector3 center_b = Box3DTypes::from_pos(b3Body_GetWorldCenter(b3Shape_GetBody(data.shapeIdB)));

		for (int m = 0; m < data.manifoldCount; m++) {
			const b3Manifold *manifold = &data.manifolds[m];
			// The manifold normal points from A towards B.
			const Vector3 world_normal = Box3DTypes::from_vec3(manifold->normal);
			const Vector3 own_normal = own_is_a ? -world_normal : world_normal;

			for (int p = 0; p < manifold->pointCount && (int)contacts.size() < max_contacts; p++) {
				const b3ManifoldPoint &point = manifold->points[p];

				const Vector3 world_a = center_a + Box3DTypes::from_vec3(point.anchorA);
				const Vector3 world_b = center_b + Box3DTypes::from_vec3(point.anchorB);

				const real_t depth = -(real_t)point.separation;
				if (depth < contacts_reported_depth_threshold) {
					continue;
				}

				Contact contact;
				contact.position = own_is_a ? world_a : world_b;
				contact.collider_position = own_is_a ? world_b : world_a;
				contact.normal = own_normal;
				contact.impulse = contact.normal * (real_t)point.totalNormalImpulse;
				contact.local_shape = own_instance->index;
				contact.collider_shape = other_instance != nullptr ? other_instance->index : 0;
				contact.collider_id = other->instance_id;
				contact.collider_rid = other->rid;
				contact.depth = depth;
				contact.linear_velocity_at_position = Box3DTypes::from_vec3(b3Body_GetWorldPointVelocity(body_id, Box3DTypes::to_pos(contact.position)));
				contact.collider_linear_velocity_at_position = Box3DTypes::from_vec3(b3Body_GetWorldPointVelocity(other_body_id, Box3DTypes::to_pos(contact.position)));

				contacts.push_back(contact);
			}
		}
	}
}

void Box3DBody3D::call_queries() {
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
			ERR_PRINT_ONCE(vformat("Box3D physics: failed to call the force integration callback: %s", Variant::get_callable_error_text(force_integration_callback, argv, argc, ce)));
		}
	}

	if (state_sync_callback.is_valid()) {
		const Variant *argv[1] = { &direct_state_variant };
		Callable::CallError ce;
		Variant result;
		state_sync_callback.callp(argv, 1, result, ce);
		if (ce.error != Callable::CallError::CALL_OK && ce.error != Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL) {
			ERR_PRINT_ONCE(vformat("Box3D physics: failed to call the state sync callback: %s", Variant::get_callable_error_text(state_sync_callback, argv, 1, ce)));
		}
	}
}

void Box3DBody3D::_on_shapes_changed() {
	update_mass_properties();
	_update_surface_materials();
}
