/**************************************************************************/
/*  box3d_direct_body_state_3d.cpp                                        */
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

#include "box3d_direct_body_state_3d.h"

#include "box3d_body_3d.h"
#include "box3d_direct_space_state_3d.h"
#include "box3d_space_3d.h"

#include "core/error/error_macros.h"

Vector3 Box3DPhysicsDirectBodyState3D::get_total_gravity() const {
	ERR_FAIL_NULL_V(body, Vector3());
	if (body->get_space() == nullptr) {
		return Vector3();
	}
	return body->get_space()->get_gravity() * body->gravity_scale;
}

real_t Box3DPhysicsDirectBodyState3D::get_total_angular_damp() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->angular_damp;
}

real_t Box3DPhysicsDirectBodyState3D::get_total_linear_damp() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->linear_damp;
}

Vector3 Box3DPhysicsDirectBodyState3D::get_center_of_mass() const {
	ERR_FAIL_NULL_V(body, Vector3());
	if (body->body_id.index1 <= 0) {
		return body->get_transform().origin + body->center_of_mass;
	}
	return Box3DTypes::from_pos(b3Body_GetWorldCenter(body->body_id));
}

Vector3 Box3DPhysicsDirectBodyState3D::get_center_of_mass_local() const {
	ERR_FAIL_NULL_V(body, Vector3());
	if (body->body_id.index1 <= 0) {
		return body->center_of_mass;
	}
	return Box3DTypes::from_vec3(b3Body_GetLocalCenter(body->body_id));
}

Basis Box3DPhysicsDirectBodyState3D::get_principal_inertia_axes() const {
	return Basis();
}

real_t Box3DPhysicsDirectBodyState3D::get_inverse_mass() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_inverse_mass();
}

Vector3 Box3DPhysicsDirectBodyState3D::get_inverse_inertia() const {
	ERR_FAIL_NULL_V(body, Vector3());
	if (body->body_id.index1 <= 0) {
		return Vector3();
	}
	const b3Matrix3 matrix = b3Body_GetLocalRotationalInertia(body->body_id);
	Vector3 diagonal(matrix.cx.x, matrix.cy.y, matrix.cz.z);
	for (int i = 0; i < 3; i++) {
		diagonal[i] = diagonal[i] > 0.0 ? 1.0 / diagonal[i] : 0.0;
	}
	return diagonal;
}

Basis Box3DPhysicsDirectBodyState3D::get_inverse_inertia_tensor() const {
	ERR_FAIL_NULL_V(body, Basis());
	return body->get_inverse_inertia_tensor();
}

void Box3DPhysicsDirectBodyState3D::set_linear_velocity(const Vector3 &p_velocity) {
	ERR_FAIL_NULL(body);
	body->set_state(PS3DE::BODY_STATE_LINEAR_VELOCITY, p_velocity);
}

Vector3 Box3DPhysicsDirectBodyState3D::get_linear_velocity() const {
	ERR_FAIL_NULL_V(body, Vector3());
	return body->linear_velocity;
}

void Box3DPhysicsDirectBodyState3D::set_angular_velocity(const Vector3 &p_velocity) {
	ERR_FAIL_NULL(body);
	body->set_state(PS3DE::BODY_STATE_ANGULAR_VELOCITY, p_velocity);
}

Vector3 Box3DPhysicsDirectBodyState3D::get_angular_velocity() const {
	ERR_FAIL_NULL_V(body, Vector3());
	return body->angular_velocity;
}

void Box3DPhysicsDirectBodyState3D::set_transform(const Transform3D &p_transform) {
	ERR_FAIL_NULL(body);
	body->set_state(PS3DE::BODY_STATE_TRANSFORM, p_transform);
}

Transform3D Box3DPhysicsDirectBodyState3D::get_transform() const {
	ERR_FAIL_NULL_V(body, Transform3D());
	return body->get_transform();
}

Vector3 Box3DPhysicsDirectBodyState3D::get_velocity_at_local_position(const Vector3 &p_position) const {
	ERR_FAIL_NULL_V(body, Vector3());
	return body->get_velocity_in_local_point(p_position);
}

void Box3DPhysicsDirectBodyState3D::apply_central_impulse(const Vector3 &p_impulse) {
	ERR_FAIL_NULL(body);
	body->apply_central_impulse(p_impulse);
}

void Box3DPhysicsDirectBodyState3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	ERR_FAIL_NULL(body);
	body->apply_impulse(p_impulse, p_position);
}

void Box3DPhysicsDirectBodyState3D::apply_torque_impulse(const Vector3 &p_impulse) {
	ERR_FAIL_NULL(body);
	body->apply_torque_impulse(p_impulse);
}

void Box3DPhysicsDirectBodyState3D::apply_central_force(const Vector3 &p_force) {
	ERR_FAIL_NULL(body);
	body->apply_central_force(p_force);
}

void Box3DPhysicsDirectBodyState3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	ERR_FAIL_NULL(body);
	body->apply_force(p_force, p_position);
}

void Box3DPhysicsDirectBodyState3D::apply_torque(const Vector3 &p_torque) {
	ERR_FAIL_NULL(body);
	body->apply_torque(p_torque);
}

void Box3DPhysicsDirectBodyState3D::add_constant_central_force(const Vector3 &p_force) {
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
}

void Box3DPhysicsDirectBodyState3D::add_constant_force(const Vector3 &p_force, const Vector3 &p_position) {
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
	body->constant_torque += p_position.cross(p_force);
}

void Box3DPhysicsDirectBodyState3D::add_constant_torque(const Vector3 &p_torque) {
	ERR_FAIL_NULL(body);
	body->constant_torque += p_torque;
}

void Box3DPhysicsDirectBodyState3D::set_constant_force(const Vector3 &p_force) {
	ERR_FAIL_NULL(body);
	body->constant_force = p_force;
}

Vector3 Box3DPhysicsDirectBodyState3D::get_constant_force() const {
	ERR_FAIL_NULL_V(body, Vector3());
	return body->constant_force;
}

void Box3DPhysicsDirectBodyState3D::set_constant_torque(const Vector3 &p_torque) {
	ERR_FAIL_NULL(body);
	body->constant_torque = p_torque;
}

Vector3 Box3DPhysicsDirectBodyState3D::get_constant_torque() const {
	ERR_FAIL_NULL_V(body, Vector3());
	return body->constant_torque;
}

void Box3DPhysicsDirectBodyState3D::set_sleep_state(bool p_sleep) {
	ERR_FAIL_NULL(body);
	body->set_sleeping(p_sleep);
}

bool Box3DPhysicsDirectBodyState3D::is_sleeping() const {
	ERR_FAIL_NULL_V(body, true);
	return body->is_sleeping();
}

void Box3DPhysicsDirectBodyState3D::set_collision_layer(uint32_t p_layer) {
	ERR_FAIL_NULL(body);
	body->set_collision_layer(p_layer);
}

uint32_t Box3DPhysicsDirectBodyState3D::get_collision_layer() const {
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_layer;
}

void Box3DPhysicsDirectBodyState3D::set_collision_mask(uint32_t p_mask) {
	ERR_FAIL_NULL(body);
	body->set_collision_mask(p_mask);
}

uint32_t Box3DPhysicsDirectBodyState3D::get_collision_mask() const {
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_mask;
}

int Box3DPhysicsDirectBodyState3D::get_contact_count() const {
	ERR_FAIL_NULL_V(body, 0);
	return body->contacts.size();
}

Vector3 Box3DPhysicsDirectBodyState3D::get_contact_local_position(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector3());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].position;
}

Vector3 Box3DPhysicsDirectBodyState3D::get_contact_local_normal(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector3());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].normal;
}

Vector3 Box3DPhysicsDirectBodyState3D::get_contact_impulse(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector3());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].impulse;
}

int Box3DPhysicsDirectBodyState3D::get_contact_local_shape(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, -1);
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), -1);
	return body->contacts[p_contact_idx].local_shape;
}

Vector3 Box3DPhysicsDirectBodyState3D::get_contact_local_velocity_at_position(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector3());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].linear_velocity_at_position;
}

RID Box3DPhysicsDirectBodyState3D::get_contact_collider(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, RID());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), RID());
	return body->contacts[p_contact_idx].collider_rid;
}

Vector3 Box3DPhysicsDirectBodyState3D::get_contact_collider_position(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector3());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].collider_position;
}

ObjectID Box3DPhysicsDirectBodyState3D::get_contact_collider_id(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, ObjectID());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), ObjectID());
	return body->contacts[p_contact_idx].collider_id;
}

int Box3DPhysicsDirectBodyState3D::get_contact_collider_shape(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, 0);
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), 0);
	return body->contacts[p_contact_idx].collider_shape;
}

Vector3 Box3DPhysicsDirectBodyState3D::get_contact_collider_velocity_at_position(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector3());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].collider_linear_velocity_at_position;
}

real_t Box3DPhysicsDirectBodyState3D::get_step() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->last_step;
}

void Box3DPhysicsDirectBodyState3D::integrate_forces() {
	ERR_FAIL_NULL(body);

	const real_t step = body->last_step;
	Vector3 linear_velocity = body->linear_velocity;
	Vector3 angular_velocity = body->angular_velocity;

	linear_velocity *= MAX(real_t(0.0), 1.0 - step * body->linear_damp);
	angular_velocity *= MAX(real_t(0.0), 1.0 - step * body->angular_damp);

	linear_velocity += get_total_gravity() * step;

	body->set_state(PS3DE::BODY_STATE_LINEAR_VELOCITY, linear_velocity);
	body->set_state(PS3DE::BODY_STATE_ANGULAR_VELOCITY, angular_velocity);
}

RequiredResult<PhysicsDirectSpaceState3D> Box3DPhysicsDirectBodyState3D::get_space_state() {
	ERR_FAIL_NULL_V(body, nullptr);
	ERR_FAIL_NULL_V(body->get_space(), nullptr);
	return body->get_space()->get_direct_state();
}
