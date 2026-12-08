/**************************************************************************/
/*  box2d_direct_body_state_2d.cpp                                        */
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

#include "box2d_direct_body_state_2d.h"

#include "box2d_body_2d.h"
#include "box2d_direct_space_state_2d.h"
#include "box2d_space_2d.h"

#include "core/error/error_macros.h"

Vector2 Box2DPhysicsDirectBodyState2D::get_total_gravity() const {
	ERR_FAIL_NULL_V(body, Vector2());
	if (body->get_space() == nullptr) {
		return Vector2();
	}
	return body->get_space()->get_gravity() * body->gravity_scale;
}

real_t Box2DPhysicsDirectBodyState2D::get_total_linear_damp() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->linear_damp;
}

real_t Box2DPhysicsDirectBodyState2D::get_total_angular_damp() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->angular_damp;
}

Vector2 Box2DPhysicsDirectBodyState2D::get_center_of_mass() const {
	ERR_FAIL_NULL_V(body, Vector2());
	if (!b2Body_IsValid(body->body_id)) {
		return body->get_transform().get_origin() + body->center_of_mass;
	}
	return Box2DTypes::from_pos(b2Body_GetWorldCenter(body->body_id));
}

Vector2 Box2DPhysicsDirectBodyState2D::get_center_of_mass_local() const {
	ERR_FAIL_NULL_V(body, Vector2());
	if (!b2Body_IsValid(body->body_id)) {
		return body->center_of_mass;
	}
	return Box2DTypes::from_vec2(b2Body_GetLocalCenter(body->body_id));
}

real_t Box2DPhysicsDirectBodyState2D::get_inverse_mass() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_inverse_mass();
}

real_t Box2DPhysicsDirectBodyState2D::get_inverse_inertia() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_inverse_inertia();
}

void Box2DPhysicsDirectBodyState2D::set_linear_velocity(const Vector2 &p_velocity) {
	ERR_FAIL_NULL(body);
	body->set_state(PS2DE::BODY_STATE_LINEAR_VELOCITY, p_velocity);
}

Vector2 Box2DPhysicsDirectBodyState2D::get_linear_velocity() const {
	ERR_FAIL_NULL_V(body, Vector2());
	return body->linear_velocity;
}

void Box2DPhysicsDirectBodyState2D::set_angular_velocity(real_t p_velocity) {
	ERR_FAIL_NULL(body);
	body->set_state(PS2DE::BODY_STATE_ANGULAR_VELOCITY, p_velocity);
}

real_t Box2DPhysicsDirectBodyState2D::get_angular_velocity() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->angular_velocity;
}

void Box2DPhysicsDirectBodyState2D::set_transform(const Transform2D &p_transform) {
	ERR_FAIL_NULL(body);
	body->set_state(PS2DE::BODY_STATE_TRANSFORM, p_transform);
}

Transform2D Box2DPhysicsDirectBodyState2D::get_transform() const {
	ERR_FAIL_NULL_V(body, Transform2D());
	return body->get_transform();
}

Vector2 Box2DPhysicsDirectBodyState2D::get_velocity_at_local_position(const Vector2 &p_position) const {
	ERR_FAIL_NULL_V(body, Vector2());
	return body->get_velocity_in_local_point(p_position);
}

void Box2DPhysicsDirectBodyState2D::apply_central_impulse(const Vector2 &p_impulse) {
	ERR_FAIL_NULL(body);
	body->apply_central_impulse(p_impulse);
}

void Box2DPhysicsDirectBodyState2D::apply_torque_impulse(real_t p_torque) {
	ERR_FAIL_NULL(body);
	body->apply_torque_impulse(p_torque);
}

void Box2DPhysicsDirectBodyState2D::apply_impulse(const Vector2 &p_impulse, const Vector2 &p_position) {
	ERR_FAIL_NULL(body);
	body->apply_impulse(p_impulse, p_position);
}

void Box2DPhysicsDirectBodyState2D::apply_central_force(const Vector2 &p_force) {
	ERR_FAIL_NULL(body);
	body->apply_central_force(p_force);
}

void Box2DPhysicsDirectBodyState2D::apply_force(const Vector2 &p_force, const Vector2 &p_position) {
	ERR_FAIL_NULL(body);
	body->apply_force(p_force, p_position);
}

void Box2DPhysicsDirectBodyState2D::apply_torque(real_t p_torque) {
	ERR_FAIL_NULL(body);
	body->apply_torque(p_torque);
}

void Box2DPhysicsDirectBodyState2D::add_constant_central_force(const Vector2 &p_force) {
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
}

void Box2DPhysicsDirectBodyState2D::add_constant_force(const Vector2 &p_force, const Vector2 &p_position) {
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
	body->constant_torque += p_position.cross(p_force);
}

void Box2DPhysicsDirectBodyState2D::add_constant_torque(real_t p_torque) {
	ERR_FAIL_NULL(body);
	body->constant_torque += p_torque;
}

void Box2DPhysicsDirectBodyState2D::set_constant_force(const Vector2 &p_force) {
	ERR_FAIL_NULL(body);
	body->constant_force = p_force;
}

Vector2 Box2DPhysicsDirectBodyState2D::get_constant_force() const {
	ERR_FAIL_NULL_V(body, Vector2());
	return body->constant_force;
}

void Box2DPhysicsDirectBodyState2D::set_constant_torque(real_t p_torque) {
	ERR_FAIL_NULL(body);
	body->constant_torque = p_torque;
}

real_t Box2DPhysicsDirectBodyState2D::get_constant_torque() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->constant_torque;
}

void Box2DPhysicsDirectBodyState2D::set_sleep_state(bool p_enable) {
	ERR_FAIL_NULL(body);
	body->set_sleeping(p_enable);
}

bool Box2DPhysicsDirectBodyState2D::is_sleeping() const {
	ERR_FAIL_NULL_V(body, true);
	return body->is_sleeping();
}

void Box2DPhysicsDirectBodyState2D::set_collision_layer(uint32_t p_layer) {
	ERR_FAIL_NULL(body);
	body->set_collision_layer(p_layer);
}

uint32_t Box2DPhysicsDirectBodyState2D::get_collision_layer() const {
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_layer;
}

void Box2DPhysicsDirectBodyState2D::set_collision_mask(uint32_t p_mask) {
	ERR_FAIL_NULL(body);
	body->set_collision_mask(p_mask);
}

uint32_t Box2DPhysicsDirectBodyState2D::get_collision_mask() const {
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_mask;
}

int Box2DPhysicsDirectBodyState2D::get_contact_count() const {
	ERR_FAIL_NULL_V(body, 0);
	return body->contacts.size();
}

Vector2 Box2DPhysicsDirectBodyState2D::get_contact_local_position(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector2());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector2());
	return body->contacts[p_contact_idx].position;
}

Vector2 Box2DPhysicsDirectBodyState2D::get_contact_local_normal(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector2());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector2());
	return body->contacts[p_contact_idx].normal;
}

int Box2DPhysicsDirectBodyState2D::get_contact_local_shape(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, -1);
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), -1);
	return body->contacts[p_contact_idx].local_shape;
}

Vector2 Box2DPhysicsDirectBodyState2D::get_contact_local_velocity_at_position(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector2());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector2());
	return body->contacts[p_contact_idx].linear_velocity_at_position;
}

RID Box2DPhysicsDirectBodyState2D::get_contact_collider(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, RID());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), RID());
	return body->contacts[p_contact_idx].collider_rid;
}

Vector2 Box2DPhysicsDirectBodyState2D::get_contact_collider_position(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector2());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector2());
	return body->contacts[p_contact_idx].collider_position;
}

ObjectID Box2DPhysicsDirectBodyState2D::get_contact_collider_id(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, ObjectID());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), ObjectID());
	return body->contacts[p_contact_idx].collider_id;
}

int Box2DPhysicsDirectBodyState2D::get_contact_collider_shape(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, 0);
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), 0);
	return body->contacts[p_contact_idx].collider_shape;
}

Vector2 Box2DPhysicsDirectBodyState2D::get_contact_collider_velocity_at_position(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector2());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector2());
	return body->contacts[p_contact_idx].collider_linear_velocity_at_position;
}

Vector2 Box2DPhysicsDirectBodyState2D::get_contact_impulse(int p_contact_idx) const {
	ERR_FAIL_NULL_V(body, Vector2());
	ERR_FAIL_INDEX_V(p_contact_idx, (int)body->contacts.size(), Vector2());
	return body->contacts[p_contact_idx].impulse;
}

real_t Box2DPhysicsDirectBodyState2D::get_step() const {
	ERR_FAIL_NULL_V(body, 0.0);
	return body->last_step;
}

void Box2DPhysicsDirectBodyState2D::integrate_forces() {
	ERR_FAIL_NULL(body);

	const real_t step = body->last_step;
	Vector2 linear_velocity = body->linear_velocity;
	real_t angular_velocity = body->angular_velocity;

	linear_velocity *= MAX(real_t(0.0), 1.0 - step * body->linear_damp);
	angular_velocity *= MAX(real_t(0.0), 1.0 - step * body->angular_damp);

	linear_velocity += get_total_gravity() * step;

	body->set_state(PS2DE::BODY_STATE_LINEAR_VELOCITY, linear_velocity);
	body->set_state(PS2DE::BODY_STATE_ANGULAR_VELOCITY, angular_velocity);
}

RequiredResult<PhysicsDirectSpaceState2D> Box2DPhysicsDirectBodyState2D::get_space_state() {
	ERR_FAIL_NULL_V(body, nullptr);
	ERR_FAIL_NULL_V(body->get_space(), nullptr);
	return body->get_space()->get_direct_state();
}
