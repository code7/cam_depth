# -*- coding: utf-8 -*-
"""运行目录解析：源码运行与 Nuitka / PyInstaller / Cython 打包后行为一致。

源码运行时，``common/`` 的上一级就是仓库根目录；
打包后 ``__file__`` 可能位于临时解压目录或已变成 ``.so``/``.pyd`` 扩展，
不能再用来推安装目录，应改用启动入口所在目录。

打包检测 ``is_compiled()`` 同时覆盖：
- Nuitka：模块全局有 ``__compiled__``；
- PyInstaller：``sys.frozen`` 为真；
- Cython 编译：本模块自身文件以 ``.so`` / ``.pyd`` 结尾。
"""

import os
import sys


def is_compiled(module_file=None) -> bool:
    """当前代码是否运行在打包产物里（Nuitka / PyInstaller / Cython）。"""
    if "__compiled__" in globals() or bool(getattr(sys, "frozen", False)):
        return True
    path = globals().get("__file__", "") if module_file is None else module_file
    return str(path).lower().endswith((".so", ".pyd"))


def bundle_root(compiled=None, argv0=None):
    """返回程序安装目录（放 config/、license.lic 的那一层）。

    ``compiled`` / ``argv0`` 仅用于测试，正常调用不用传。
    """
    if compiled is None:
        compiled = is_compiled()
    if compiled:
        exe = argv0 or (sys.argv[0] if sys.argv else "") or sys.executable
        return os.path.dirname(os.path.abspath(os.path.expanduser(exe)))
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
