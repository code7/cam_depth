# -*- coding: utf-8 -*-
"""运行目录解析：源码运行与 Nuitka/PyInstaller 打包后行为一致。

源码运行时，``common/`` 的上一级就是仓库根目录；
打包后 ``__file__`` 位于临时解压目录，不能再用来推安装目录，
应改用可执行文件所在目录。
"""

import os
import sys


def is_compiled() -> bool:
    """当前代码是否运行在打包产物里（Nuitka 等）。"""
    return ("__compiled__" in globals()
            or bool(getattr(sys, "frozen", False)))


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
