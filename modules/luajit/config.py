def can_build(env, platform):
    if platform == "windows":
        return env.msvc
    if platform in ("linuxbsd", "macos"):
        return True
    return False


def configure(env):
    pass
