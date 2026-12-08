/**************************************************************************/
/*  box3d_joint_3d.h                                                      */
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

#include "box3d_body_3d.h"

class Box3DJoint3D {
public:
	RID rid;
	PS3DE::JointType type = PS3DE::JOINT_TYPE_MAX;

	Box3DBody3D *body_a = nullptr;
	Box3DBody3D *body_b = nullptr;

	b3JointId joint_id = { -1, 0, 0 };
	// A hidden static body at the world origin used as the anchor when one side of the
	// joint is attached to the world instead of another body.
	b3BodyId anchor_body_id = { -1, 0, 0 };

	Transform3D frame_a;
	Transform3D frame_b;
	Vector3 pin_a;
	Vector3 pin_b;

	bool disabled_collisions = false;
	int solver_priority = 0;

	real_t hinge_params[PS3DE::HINGE_JOINT_MAX] = {};
	bool hinge_flags[PS3DE::HINGE_JOINT_FLAG_MAX] = {};

	real_t slider_params[PS3DE::SLIDER_JOINT_MAX] = {};

	real_t cone_twist_params[PS3DE::CONE_TWIST_MAX] = {};

	real_t generic_6dof_params[3][PS3DE::G6DOF_JOINT_MAX] = {};
	bool generic_6dof_flags[3][PS3DE::G6DOF_JOINT_FLAG_MAX] = {};
	Quaternion generic_6dof_target;

	void rebuild();
	void destroy();

	bool can_rebuild() const;
};
