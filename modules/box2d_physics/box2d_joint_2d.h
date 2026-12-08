/**************************************************************************/
/*  box2d_joint_2d.h                                                      */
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

#include "box2d_body_2d.h"

class Box2DJoint2D {
public:
	RID rid;
	PS2DE::JointType type = PS2DE::JOINT_TYPE_MAX;

	Box2DBody2D *body_a = nullptr;
	Box2DBody2D *body_b = nullptr;

	b2JointId joint_id = b2_nullJointId;
	b2BodyId anchor_body_id = b2_nullBodyId;

	// Pin.
	Vector2 pin_anchor;

	// Groove.
	Vector2 groove_a1;
	Vector2 groove_a2;
	Vector2 groove_b_anchor;

	// Damped spring.
	Vector2 spring_anchor_a;
	Vector2 spring_anchor_b;

	bool disabled_collisions = false;

	real_t joint_params[3] = {};
	real_t pin_softness = 0.0;
	real_t pin_limit_upper = 0.0;
	real_t pin_limit_lower = 0.0;
	real_t pin_motor_target_velocity = 0.0;
	bool pin_angular_limit = false;
	bool pin_motor = false;

	real_t spring_rest_length = 0.0;
	real_t spring_stiffness = 20.0;
	real_t spring_damping = 1.0;

	void rebuild();
	void destroy();

	bool can_rebuild() const;
};
