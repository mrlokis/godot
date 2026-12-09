# luajit module

Embeds [LuaJIT](https://luajit.org/) (LuaJIT 2.1 rolling, Lua 5.1 API) into the engine and
exposes a `LuaState` class for running Lua scripts and exchanging values with Godot.

The vendored library lives in `thirdparty/luajit`. It is built statically and linked into the
engine; no extra runtime library is shipped.

## Building

- **Windows (MSVC):** the module SCsub runs LuaJIT's `msvcbuild.bat static`. A Visual Studio
  developer environment is detected automatically; if `INCLUDE` is not set, `vswhere.exe` is
  used to locate `vcvars64.bat`. The static library uses the same CRT as Godot (`/MT` by
  default, `/MD` when `use_static_cpp=no`).
- **Linux/macOS:** the SCsub runs `make -C thirdparty/luajit/src libluajit.a`.
- Other platforms (and MinGW) disable the module.

The library is built once per build configuration into `thirdparty/luajit/src` and ignored by
git.

## Usage

```gdscript
var lua := LuaState.new()
lua.open() # creates the state and opens the standard libraries

lua.set_global("player_name", "Cato")
lua.register_function("log", func(message): print("[lua] ", message))

var value = lua.do_string("""
	log("hello from Lua, " .. player_name)
	return 6 * 7
""")
print(value) # 42

lua.do_string("function add(a, b) return a + b end")
print(lua.call_function("add", [20, 22])) # 42

lua.do_file("res://scripts/gameplay.lua")
lua.close()
```

### API

| Method | Description |
| --- | --- |
| `open()` | Creates the Lua state, opens all standard libraries (including `jit` and `ffi`), and enables the JIT according to the `luajit/enable_jit` project setting. |
| `close()` | Closes the state and releases all registered Godot callables. |
| `is_open()` | Whether the state is open. |
| `open_libs()` | Opens the standard libraries if they were not opened yet. |
| `do_string(code, chunk_name = "")` | Loads and runs a chunk; returns its result. |
| `do_file(path)` | Reads `res://`, `user://` or a filesystem path and runs it. |
| `call_function(name, args = [])` | Calls a global Lua function and returns its result. |
| `get_global(name)` / `set_global(name, value)` | Reads/writes a global value. |
| `register_function(name, callable)` | Registers a Godot `Callable` as a Lua global function. |
| `get_last_error()` / `clear_last_error()` | Last Lua or conversion error. |
| `get_version()` | LuaJIT version string. |
| `jit_enabled` property | Turns the JIT on/off at runtime. |

Project setting: `luajit/enable_jit` (default `true`).

### Value conversion

| Lua | Godot |
| --- | --- |
| `nil` | `null` |
| boolean | `bool` |
| number (integral) | `int` |
| number (fractional) | `float` |
| string | `String` |
| sequence table (`{1, 2, 3}`) | `Array` |
| map table (`{a = 1}`) | `Dictionary` |
| Lua function | not converted (returns `null`), use `call_function()` |
| Godot `Callable` | Lua C closure calling the callable |

Tables are converted recursively with a depth limit of 16; nested cycles become `nil`.
Unsupported Variant types (objects, packed arrays, vectors) are converted to `nil`; return
them from Lua as tables of primitives instead.

`do_string()` returning multiple values yields an `Array`; no return value yields `null`.
Lua errors (syntax and runtime) return `null` and store a message in `get_last_error()`.

## Security

`open()` opens all standard LuaJIT libraries, including `io`, `os`, `package` and `ffi`.
Treat Lua code as trusted, or open a restricted set of libraries yourself with the Lua C API
before loading untrusted scripts. There is no built-in sandbox yet.

## Limitations

- A `LuaState` must be used from the main thread; LuaJIT states are not thread-safe.
- Lua functions cannot be converted to Godot `Callable` objects.
- No `Script` resource integration yet: scripts are executed explicitly through `LuaState`.
- LuaJIT is a Lua 5.1 implementation (with selected 5.2 extensions), not Lua 5.4.

## Testing

```sh
godot --headless --path modules/luajit/tests/smoke_test --quit-after 2000
```

## License

LuaJIT is MIT licensed, and the Lua 5.1 parts are MIT licensed by Lua.org / PUC-Rio. See
`thirdparty/luajit/COPYRIGHT`; the license is also recorded in `COPYRIGHT.txt`.
