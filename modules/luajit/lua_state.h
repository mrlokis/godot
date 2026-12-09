/**************************************************************************/
/*  lua_state.h                                                           */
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

#include "core/object/ref_counted.h"
#include "core/templates/hash_map.h"
#include "core/variant/variant.h"

struct lua_State;

class LuaState : public RefCounted {
	GDCLASS(LuaState, RefCounted);

	lua_State *state = nullptr;
	String last_error;
	HashMap<int, Callable> callables;
	int next_callable_id = 1;
	bool jit_enabled = true;
	bool libs_opened = false;

protected:
	static void _bind_methods();
	void _notification(int p_what);

public:
	LuaState();
	virtual ~LuaState();

	bool open();
	void close();
	bool is_open() const;
	void open_libs();

	Variant do_string(const String &p_code, const String &p_chunk_name = String());
	Variant do_file(const String &p_path);
	Variant call_function(const String &p_function, const Array &p_args = Array());

	Variant get_global(const String &p_name) const;
	bool set_global(const String &p_name, const Variant &p_value);
	void register_function(const String &p_name, const Callable &p_callable);

	String get_last_error() const { return last_error; }
	void clear_last_error() { last_error = String(); }
	String get_version() const;

	void set_jit_enabled(bool p_enabled);
	bool is_jit_enabled() const { return jit_enabled; }

private:
	bool _check_open();
	bool _push_variant(const Variant &p_value, int p_depth = 0);
	Variant _get_variant(int p_index, int p_depth = 0) const;
	void _set_error_from_stack();
	void _register_callable(int p_id, const Callable &p_callable);
	Callable _get_callable(int p_id) const;
	static int _callable_trampoline(lua_State *p_state);
};
