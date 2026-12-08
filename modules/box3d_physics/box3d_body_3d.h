/**************************************************************************/
/*  box3d_body_3d.h                                                       */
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

#pragma once

#include "box3d_collision_object_3d.h"

#include "core/variant/callable.h"

class Box3DPhysicsDirectBodyState3D;
class Box3DJoint3D;

class Box3DBody3D : public Box3DCollisionObject3D {
public:
	struct Contact {
		Vector3 position;
		Vector3 normal;
		Vector3 impulse;
		Vector3 collider_position;
		Vector3 linear_velocity_at_position;
		Vector3 collider_linear_velocity_at_position;
		ObjectID collider_id;
		RID collider_rid;
		int local_shape = 0;
		int collider_shape = 0;
		real_t depth = 0.0;
	};

	Box3DBody3D();
	virtual ~Box3DBody3D();

	PS3DE::BodyMode mode = PS3DE::BODY_MODE_STATIC;

	// Parameters that are applied by this backend rather than by the native body.
	real_t bounce = 0.0;
	real_t friction = 1.0;
	real_t mass = 0.0;
	Vector3 inertia;
	Vector3 center_of_mass;
	real_t gravity_scale = 1.0;
	PS3DE::BodyDampMode linear_damp_mode = PS3DE::BODY_DAMP_MODE_COMBINE;
	PS3DE::BodyDampMode angular_damp_mode = PS3DE::BODY_DAMP_MODE_COMBINE;
	real_t linear_damp = 0.0;
	real_t angular_damp = 0.0;
	real_t collision_priority = 1.0;
	bool ccd = false;
	bool omit_force_integration = false;
	int max_contacts_reported = 0;
	real_t contacts_reported_depth_threshold = 0.0;
	uint32_t locked_axes = 0;

	// State mirrored from the native body so it survives native body recreation.
	Vector3 linear_velocity;
	Vector3 angular_velocity;
	bool sleeping = false;
	bool can_sleep = true;

	Vector3 constant_force;
	Vector3 constant_torque;
	Vector3 applied_force;
	Vector3 applied_torque;

	LocalVector<Contact> contacts;
	LocalVector<Box3DJoint3D *> joints;

	Callable state_sync_callback;
	Callable force_integration_callback;
	Variant force_integration_userdata;

	bool state_changed = false;
	bool query_pending = false;
	real_t last_step = 1.0 / 60.0;

	Box3DPhysicsDirectBodyState3D *direct_state = nullptr;

	void set_mode(PS3DE::BodyMode p_mode);
	void set_param(PS3DE::BodyParameter p_param, const Variant &p_value);
	Variant get_param(PS3DE::BodyParameter p_param) const;
	void set_state(PS3DE::BodyState p_state, const Variant &p_value);
	Variant get_state(PS3DE::BodyState p_state) const;

	void apply_central_impulse(const Vector3 &p_impulse);
	void apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position);
	void apply_torque_impulse(const Vector3 &p_impulse);
	void apply_central_force(const Vector3 &p_force);
	void apply_force(const Vector3 &p_force, const Vector3 &p_position);
	void apply_torque(const Vector3 &p_torque);

	void set_axis_velocity(const Vector3 &p_axis_velocity);
	void set_axis_lock(PS3DE::BodyAxis p_axis, bool p_lock);
	bool is_axis_locked(PS3DE::BodyAxis p_axis) const;

	void set_sleeping(bool p_sleeping);
	bool is_sleeping() const { return sleeping; }
	void set_can_sleep(bool p_can_sleep);
	bool can_sleep_now() const { return can_sleep; }

	real_t get_inverse_mass() const;
	Basis get_inverse_inertia_tensor() const;
	Vector3 get_velocity_in_local_point(const Vector3 &p_local_point) const;

	void reset_mass_properties();
	void update_mass_properties();

	Box3DPhysicsDirectBodyState3D *get_direct_state();

	// Called by the owning space.
	void pre_step(real_t p_step);
	void post_step();
	void call_queries();

	// Box3DCollisionObject3D.
	virtual b3BodyType get_body_type() const override;
	virtual bool is_sensor() const override { return false; }
	virtual b3SurfaceMaterial get_surface_material() const override;

protected:
	virtual void _configure_body_def(b3BodyDef &p_def) override;
	virtual void _on_body_created() override;
	virtual void _on_shapes_changed() override;

private:
	void _apply_native_state();
	void _read_native_state();
	void _update_surface_materials();
	void _collect_contacts();
};
