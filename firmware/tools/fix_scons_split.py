"""恢复 SCons `Split()` 对嵌套序列的递归展开能力。

问题现象
--------
在本工程（platform espressif32 8.0.0 / Arduino core 3.3.12 / SCons 4.11.1）下，
`pio run` 和 `pio project init` 都会崩溃：

    File ".../micro_ros_platformio/extra_script.py", line 93
        "{} {} ...".format(' '.join(env['CFLAGS']), ' '.join(env['CCFLAGS']))
    TypeError: sequence item 0: expected str instance, list found

根因
----
Arduino core 的 `tools/platformio-build.py` 这样写：

    env.Append(
        CFLAGS=[load_flags(os.path.join(TARGET_LIBS_DIR, "flags", "c_flags"))],
        ...
    )

`load_flags()` 返回的是 **list**，所以传进去的是「列表套列表」。SCons 的
`CLVar` 依赖 `SCons.Util.Split()` 来规范化内容，而 `Split()` 的文档行为是
「已经是 list 就原样返回，不做递归展开」：

    >>> Split([['-a', '-b']])
    [['-a', '-b']]          # 期望 [-a, -b]

于是 `env['CFLAGS']` 里会残留一个 list 元素，任何 `' '.join(env['CFLAGS'])`
都会抛 TypeError。这不是本工程的配置错误，而是上游库之间的不兼容。

修复
----
把 `SCons.Util.Split()` 包一层，让它在原有结果上再做一次递归展开。只在
「元素本身还是 list/tuple」时才展开，因此对普通字符串参数零影响。

必须用 `pre:` 阶段注册：micro_ros_platformio 的 extra_script.py 在
`ProcessProjectDeps` 期间就会执行，`post:` 阶段来不及；而 `pre:` 阶段
DefaultEnvironment 已存在、框架 flags 尚未注入，正是打补丁的时候。
"""

Import("env")  # noqa: F821  (SCons 注入)

import SCons.Util as _scons_util

_original_split = _scons_util.Split


def _flatten(items):
    out = []
    stack = list(items)
    while stack:
        item = stack.pop(0)
        if isinstance(item, (list, tuple)):
            stack = list(item) + stack
        else:
            out.append(item)
    return out


def _split_with_flatten(arg=None, **kwargs):
    result = _original_split(arg, **kwargs)
    if isinstance(result, (list, tuple)) and any(
        isinstance(item, (list, tuple)) for item in result
    ):
        return _flatten(result)
    return result


if _scons_util.Split is not _split_with_flatten:
    _scons_util.Split = _split_with_flatten
