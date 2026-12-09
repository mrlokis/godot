/**************************************************************************/
/*  lua_state.cpp                                                         */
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

#include "lua_state.h"

#include "core/error/error_macros.h"
#include "core/config/project_settings.h"
#include "core/io/file_access.h"
#include "core/object/class_db.h"

extern "C" {
#include "lauxlib.h"
#include "lua.h"
#include "luajit.h"
#include "lualib.h"
}

namespace {
constexpr int MAX_CONVERSION_DEPTH = 16;
constexpr const char *LUA_STATE_REGISTRY_KEY = "__godot_lua_state";

String _lua_type_name(lua_State *p_state, int p_index) {
	return String::utf8(lua_typename(p_state, lua_type(p_state, p_index)));
}
} //namespace

LuaState::LuaState() {
	jit_enabled = GLOBAL_GET("luajit/enable_jit");
}

LuaState::~LuaState() {
	close();
}

void LuaState::_notification(int p_what) {
	if (p_what == NOTIFICATION_PREDELETE) {
		close();
	}
}

void LuaState::_bind_methods() {
	ClassDB::bind_method(D_METHOD("open"), &LuaState::open);
	ClassDB::bind_method(D_METHOD("close"), &LuaState::close);
	ClassDB::bind_method(D_METHOD("is_open"), &LuaState::is_open);
	ClassDB::bind_method(D_METHOD("open_libs"), &LuaState::open_libs);

	ClassDB::bind_method(D_METHOD("do_string", "code", "chunk_name"), &LuaState::do_string, DEFVAL(String()));
	ClassDB::bind_method(D_METHOD("do_file", "path"), &LuaState::do_file);
	ClassDB::bind_method(D_METHOD("call_function", "function", "args"), &LuaState::call_function, DEFVAL(Array()));

	ClassDB::bind_method(D_METHOD("get_global", "name"), &LuaState::get_global);
	ClassDB::bind_method(D_METHOD("set_global", "name", "value"), &LuaState::set_global);
	ClassDB::bind_method(D_METHOD("register_function", "name", "callable"), &LuaState::register_function);

	ClassDB::bind_method(D_METHOD("get_last_error"), &LuaState::get_last_error);
	ClassDB::bind_method(D_METHOD("clear_last_error"), &LuaState::clear_last_error);
	ClassDB::bind_method(D_METHOD("get_version"), &LuaState::get_version);

	ClassDB::bind_method(D_METHOD("set_jit_enabled", "enabled"), &LuaState::set_jit_enabled);
	ClassDB::bind_method(D_METHOD("is_jit_enabled"), &LuaState::is_jit_enabled);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "jit_enabled"), "set_jit_enabled", "is_jit_enabled");
}

bool LuaState::_check_open() {
	if (state != nullptr) {
		return true;
	}
	last_error = "Lua state is not open. Call open() first.";
	return false;
}

bool LuaState::open() {
	if (state != nullptr) {
		return true;
	}

	state = luaL_newstate();
	if (state == nullptr) {
		last_error = "Failed to create a Lua state (out of memory).";
		return false;
	}

	lua_pushlightuserdata(state, this);
	lua_setfield(state, LUA_REGISTRYINDEX, LUA_STATE_REGISTRY_KEY);

	luaL_openlibs(state);
	libs_opened = true;

	if (!jit_enabled) {
		luaJIT_setmode(state, 0, LUAJIT_MODE_ENGINE | LUAJIT_MODE_OFF);
	}

	last_error = String();
	return true;
}

void LuaState::close() {
	if (state != nullptr) {
		lua_close(state);
		state = nullptr;
	}
	callables.clear();
	libs_opened = false;
}

bool LuaState::is_open() const {
	return state != nullptr;
}

void LuaState::open_libs() {
	if (state == nullptr) {
		last_error = "Lua state is not open. Call open() first.";
		return;
	}
	if (libs_opened) {
		return;
	}
	luaL_openlibs(state);
	libs_opened = true;
}

String LuaState::get_version() const {
	return String::utf8(LUAJIT_VERSION);
}

void LuaState::set_jit_enabled(bool p_enabled) {
	jit_enabled = p_enabled;
	if (state != nullptr) {
		luaJIT_setmode(state, 0, LUAJIT_MODE_ENGINE | (p_enabled ? LUAJIT_MODE_ON : LUAJIT_MODE_OFF));
	}
}

void LuaState::_set_error_from_stack() {
	const char *message = lua_tostring(state, -1);
	if (message != nullptr) {
		last_error = String::utf8(message);
	} else {
		last_error = "Unknown Lua error.";
	}
	lua_pop(state, 1);
}

Variant LuaState::do_string(const String &p_code, const String &p_chunk_name) {
	if (!_check_open()) {
		return Variant();
	}

	last_error = String();
	const CharString code = p_code.utf8();
	const String chunk = p_chunk_name.is_empty() ? String("chunk") : p_chunk_name;
	const CharString chunk_name = chunk.utf8();

	const int base = lua_gettop(state);

	if (luaL_loadbuffer(state, code.get_data(), code.length(), chunk_name.get_data()) != 0) {
		_set_error_from_stack();
		lua_settop(state, base);
		return Variant();
	}

	if (lua_pcall(state, 0, LUA_MULTRET, 0) != 0) {
		_set_error_from_stack();
		lua_settop(state, base);
		return Variant();
	}

	const int result_count = lua_gettop(state) - base;
	Variant result;
	if (result_count == 1) {
		result = _get_variant(base + 1);
	} else if (result_count > 1) {
		Array results;
		results.resize(result_count);
		for (int i = 0; i < result_count; i++) {
			results[i] = _get_variant(base + i + 1);
		}
		result = results;
	}

	lua_settop(state, base);
	return result;
}

Variant LuaState::do_file(const String &p_path) {
	if (!_check_open()) {
		return Variant();
	}

	const String path = p_path.strip_edges();
	if (path.is_empty()) {
		last_error = "Lua script path is empty.";
		return Variant();
	}

	const Vector<uint8_t> bytes = FileAccess::get_file_as_bytes(path);
	if (bytes.is_empty()) {
		last_error = vformat("Could not read Lua script: %s", path);
		return Variant();
	}

	const String source = String::utf8((const char *)bytes.ptr(), bytes.size());
	if (source.is_empty() && bytes.size() > 0) {
		last_error = vformat("Lua script is not valid UTF-8: %s", path);
		return Variant();
	}

	return do_string(source, path);
}

Variant LuaState::call_function(const String &p_function, const Array &p_args) {
	if (!_check_open()) {
		return Variant();
	}

	last_error = String();
	const int base = lua_gettop(state);
	const CharString function_name = p_function.utf8();
	lua_getglobal(state, function_name.get_data());
	if (!lua_isfunction(state, -1)) {
		last_error = vformat("Lua global '%s' is not a function (got %s).", p_function, _lua_type_name(state, -1));
		lua_settop(state, base);
		return Variant();
	}

	for (int i = 0; i < p_args.size(); i++) {
		if (!_push_variant(p_args[i])) {
			last_error = vformat("Could not convert argument %d to Lua.", i);
			lua_settop(state, base);
			return Variant();
		}
	}

	if (lua_pcall(state, p_args.size(), LUA_MULTRET, 0) != 0) {
		_set_error_from_stack();
		lua_settop(state, base);
		return Variant();
	}

	const int result_count = lua_gettop(state) - base;
	Variant result;
	if (result_count == 1) {
		result = _get_variant(base + 1);
	} else if (result_count > 1) {
		Array results;
		results.resize(result_count);
		for (int i = 0; i < result_count; i++) {
			results[i] = _get_variant(base + i + 1);
		}
		result = results;
	}

	lua_settop(state, base);
	return result;
}

Variant LuaState::get_global(const String &p_name) const {
	if (state == nullptr) {
		return Variant();
	}

	const CharString name = p_name.utf8();
	lua_getglobal(state, name.get_data());
	const Variant result = _get_variant(-1);
	lua_pop(state, 1);
	return result;
}

bool LuaState::set_global(const String &p_name, const Variant &p_value) {
	if (!_check_open()) {
		return false;
	}

	if (!_push_variant(p_value)) {
		last_error = vformat("Could not convert value for Lua global '%s'.", p_name);
		return false;
	}

	const CharString name = p_name.utf8();
	lua_setglobal(state, name.get_data());
	return true;
}

void LuaState::register_function(const String &p_name, const Callable &p_callable) {
	if (!_check_open()) {
		return;
	}

	if (!p_callable.is_valid()) {
		last_error = vformat("Cannot register Lua function '%s': callable is invalid.", p_name);
		return;
	}

	const int id = next_callable_id++;
	_register_callable(id, p_callable);

	lua_pushinteger(state, id);
	lua_pushcclosure(state, LuaState::_callable_trampoline, 1);

	const CharString name = p_name.utf8();
	lua_setglobal(state, name.get_data());
}

void LuaState::_register_callable(int p_id, const Callable &p_callable) {
	callables[p_id] = p_callable;
}

Callable LuaState::_get_callable(int p_id) const {
	const Callable *callable = callables.getptr(p_id);
	return callable != nullptr ? *callable : Callable();
}

int LuaState::_callable_trampoline(lua_State *p_state) {
	lua_getfield(p_state, LUA_REGISTRYINDEX, LUA_STATE_REGISTRY_KEY);
	LuaState *self = (LuaState *)lua_touserdata(p_state, -1);
	lua_pop(p_state, 1);

	if (self == nullptr) {
		lua_pushliteral(p_state, "Godot LuaState is no longer alive.");
		return lua_error(p_state);
	}

	const int id = (int)lua_tointeger(p_state, lua_upvalueindex(1));
	const Callable callable = self->_get_callable(id);
	if (!callable.is_valid()) {
		lua_pushliteral(p_state, "Godot callable is no longer registered.");
		return lua_error(p_state);
	}

	Array args;
	const int argument_count = lua_gettop(p_state);
	args.resize(argument_count);
	for (int i = 1; i <= argument_count; i++) {
		args[i - 1] = self->_get_variant(i);
	}

	Vector<const Variant *> argv;
	argv.resize(argument_count);
	for (int i = 0; i < argument_count; i++) {
		argv.write[i] = &args[i];
	}

	Callable::CallError call_error;
	Variant result;
	callable.callp(argv.ptrw(), argument_count, result, call_error);
	if (call_error.error != Callable::CallError::CALL_OK) {
		const String message = vformat("Godot callable error: %s", Variant::get_callable_error_text(callable, argv.ptrw(), argument_count, call_error));
		lua_pushlstring(p_state, message.utf8().get_data(), message.utf8().length());
		return lua_error(p_state);
	}

	if (!self->_push_variant(result)) {
		lua_pushnil(p_state);
	}
	return 1;
}

bool LuaState::_push_variant(const Variant &p_value, int p_depth) {
	if (p_depth > MAX_CONVERSION_DEPTH) {
		lua_pushnil(state);
		return true;
	}

	switch (p_value.get_type()) {
		case Variant::NIL:
			lua_pushnil(state);
			return true;
		case Variant::BOOL:
			lua_pushboolean(state, p_value.operator bool() ? 1 : 0);
			return true;
		case Variant::INT:
			lua_pushinteger(state, (lua_Integer)p_value.operator int64_t());
			return true;
		case Variant::FLOAT:
			lua_pushnumber(state, (lua_Number)p_value.operator double());
			return true;
		case Variant::STRING:
		case Variant::STRING_NAME: {
			const String string = p_value;
			const CharString utf8 = string.utf8();
			lua_pushlstring(state, utf8.get_data(), utf8.length());
			return true;
		}
		case Variant::ARRAY: {
			const Array array = p_value;
			lua_createtable(state, array.size(), 0);
			for (int i = 0; i < array.size(); i++) {
				if (!_push_variant(array[i], p_depth + 1)) {
					lua_pop(state, 1);
					return false;
				}
				lua_rawseti(state, -2, i + 1);
			}
			return true;
		}
		case Variant::DICTIONARY: {
			const Dictionary dictionary = p_value;
			lua_createtable(state, 0, dictionary.size());
			const Array keys = dictionary.keys();
			for (int i = 0; i < keys.size(); i++) {
				const Variant key = keys[i];
				const Variant::Type key_type = key.get_type();
				if (key_type != Variant::STRING && key_type != Variant::INT && key_type != Variant::FLOAT && key_type != Variant::BOOL) {
					continue;
				}
				if (!_push_variant(key, p_depth + 1)) {
					lua_pop(state, 1);
					return false;
				}
				if (!_push_variant(dictionary[key], p_depth + 1)) {
					lua_pop(state, 2);
					return false;
				}
				lua_settable(state, -3);
			}
			return true;
		}
		case Variant::CALLABLE: {
			const Callable callable = p_value;
			if (!callable.is_valid()) {
				lua_pushnil(state);
				return true;
			}
			const int id = next_callable_id++;
			_register_callable(id, callable);
			lua_pushinteger(state, id);
			lua_pushcclosure(state, LuaState::_callable_trampoline, 1);
			return true;
		}
		default:
			return false;
	}
}

Variant LuaState::_get_variant(int p_index, int p_depth) const {
	if (state == nullptr || p_depth > MAX_CONVERSION_DEPTH) {
		return Variant();
	}

	const int index = p_index > 0 || p_index <= LUA_REGISTRYINDEX ? p_index : lua_gettop(state) + p_index + 1;

	switch (lua_type(state, index)) {
		case LUA_TNIL:
			return Variant();
		case LUA_TBOOLEAN:
			return lua_toboolean(state, index) != 0;
		case LUA_TNUMBER: {
			const lua_Number number = lua_tonumber(state, index);
			const lua_Integer integer = lua_tointeger(state, index);
			if ((lua_Number)integer == number) {
				return (int64_t)integer;
			}
			return (double)number;
		}
		case LUA_TSTRING: {
			size_t length = 0;
			const char *string = lua_tolstring(state, index, &length);
			return String::utf8(string, (int)length);
		}
		case LUA_TTABLE: {
			const size_t length = lua_objlen(state, index);

			int key_count = 0;
			lua_pushnil(state);
			while (lua_next(state, index) != 0) {
				key_count++;
				lua_pop(state, 1);
			}
			const bool is_array = length > 0 ? key_count == (int)length : key_count == 0;

			if (is_array) {
				Array array;
				array.resize(length);
				for (size_t i = 0; i < length; i++) {
					lua_rawgeti(state, index, (int)i + 1);
					array[i] = _get_variant(-1, p_depth + 1);
					lua_pop(state, 1);
				}
				return array;
			}

			Dictionary dictionary;
			lua_pushnil(state);
			while (lua_next(state, index) != 0) {
				const Variant key = _get_variant(-2, p_depth + 1);
				const Variant value = _get_variant(-1, p_depth + 1);
				lua_pop(state, 1);
				if (key.get_type() != Variant::NIL) {
					dictionary[key] = value;
				}
			}
			return dictionary;
		}
		default:
			return Variant();
	}
}
