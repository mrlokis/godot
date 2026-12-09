extends Node

var failures := 0
var checks := 0

func _check(condition: bool, label: String) -> void:
	checks += 1
	if condition:
		print("PASS ", label)
	else:
		failures += 1
		print("FAIL ", label)


func _ready() -> void:
	var lua := LuaState.new()

	print("VERSION ", lua.get_version())
	_check(lua.get_version().contains("LuaJIT"), "engine reports a LuaJIT version")
	_check(not lua.is_open(), "new state starts closed")
	_check(lua.open(), "open()")
	_check(lua.is_open(), "is_open()")

	_check(lua.do_string("return 1 + 2") == 3, "Lua arithmetic")
	_check(lua.do_string("return 'hello'") == "hello", "Lua string return")

	var array_result = lua.do_string("return {1, 2, 3}")
	print("ARRAY ", array_result)
	_check(array_result is Array and array_result.size() == 3 and array_result[2] == 3, "Lua array table converts to Array")

	var dict_result = lua.do_string("return {a = 1, b = 'x'}")
	print("DICT ", dict_result)
	_check(dict_result is Dictionary and dict_result.get("a") == 1 and dict_result.get("b") == "x", "Lua map table converts to Dictionary")

	var multi = lua.do_string("return 10, 20")
	print("MULTI ", multi)
	_check(multi is Array and multi.size() == 2 and multi[0] == 10 and multi[1] == 20, "multiple Lua results convert to Array")

	_check(lua.set_global("answer", 42), "set_global()")
	_check(lua.get_global("answer") == 42, "get_global()")
	_check(lua.do_string("return answer * 2") == 84, "Lua sees Godot global")

	lua.register_function("godot_add", func(a, b): return a + b)
	_check(lua.do_string("return godot_add(20, 22)") == 42, "Lua calls a Godot Callable")

	lua.register_function("godot_upper", func(text): return String(text).to_upper())
	_check(lua.do_string("return godot_upper('lua')") == "LUA", "string argument/return conversion with Godot")

	lua.set_global("godot_double", func(value): return value * 2)
	_check(lua.do_string("return godot_double(21)") == 42, "Godot Callable passed as a global value")

	lua.do_string("function mul(a, b) return a * b end")
	_check(lua.call_function("mul", [6, 7]) == 42, "call_function()")
	_check(lua.call_function("greet", []) == null, "missing global function reports an error")
	_check(lua.get_last_error().contains("not a function"), "error message for a non-function global")

	var file_result = lua.do_file("res://script.lua")
	print("FILE ", file_result)
	_check(file_result == "file-ok", "do_file()")
	_check(lua.call_function("greet", ["Lua"]) == "Hello, Lua", "function defined by do_file()")

	_check(lua.do_string("do string return end") == null, "syntax errors return null")
	_check(not lua.get_last_error().is_empty(), "syntax error is recorded")

	_check(lua.do_string("error('boom')") == null, "runtime errors return null")
	print("LUA ERROR ", lua.get_last_error())
	_check(lua.get_last_error().contains("boom"), "runtime error message is recorded")

	var jit_status = lua.do_string("return jit.status()")
	print("JIT ", jit_status)
	# LuaJIT returns `true` plus feature strings from jit.status(), so the result is an Array.
	_check(jit_status is Array and jit_status.size() > 0 and jit_status[0] == true, "JIT is enabled by default")
	lua.set_jit_enabled(false)
	_check(lua.is_jit_enabled() == false, "JIT can be disabled from Godot")
	var disabled_status = lua.do_string("return jit.status()")
	print("JIT OFF ", disabled_status)
	_check(disabled_status is Array and disabled_status[0] == false, "Lua sees the disabled JIT")

	lua.close()
	_check(not lua.is_open(), "close()")
	_check(lua.do_string("return 1") == null, "calls after close() fail safely")

	print("FAILURES ", failures)
	get_tree().quit(0 if failures == 0 else 1)
