# -*- coding: utf-8 -*-
"""测量核心门禁：所有算法入口都必须经过这里。

为什么需要单独一层：
- 授权检查不能写在明文的 camera_service 里，否则改一行就绕过；
- 算法模块可能在后续构建中被 Cython/Nuitka 编译，门禁必须和算法编在一起；
- 探测（probe）、自动 ROI、基准面拟合同样会暴露深度数据，必须一起挡住。
"""

from . import measure

__all__ = ["MeasureGate", "LicenseError"]


class LicenseError(RuntimeError):
    """运算被拒绝。"""


class MeasureGate:
    def __init__(self, license_manager):
        self.license = license_manager

    # -------------------------------------------------- 门禁
    def require(self):
        try:
            self.license.require()
        except Exception as e:
            raise LicenseError(str(e)) from e

    # -------------------------------------------------- 受保护入口
    def solve_panel_detail(self, panel_snapshot, default_a_max=500.0):
        self.require()
        return measure.solve_panel_detail(panel_snapshot, default_a_max)

    def solve_panel(self, panel_snapshot, default_a_max=500.0):
        self.require()
        return measure.solve_panel(panel_snapshot, default_a_max)

    def compute_measure(self, a, b, a_max_mm2=500.0):
        self.require()
        return measure.compute_measure(a, b, a_max_mm2)

    def calibrate_pair(self, a, b):
        self.require()
        return measure.calibrate_pair(a, b)

    def fit_plane_ransac(self, depth_data, roi, **kwargs):
        self.require()
        return measure.fit_plane_ransac(depth_data, roi, **kwargs)

    def auto_roi_bbox(self, depth, plane=None):
        self.require()
        return measure.auto_roi_bbox(depth, plane)

    def plane_center(self, plane, shape):
        self.require()
        return measure.plane_center(plane, shape)

    # -------------------------------------------------- 非算法工具
    # 这些只是坐标/类型处理，不产生测量结果，不设门禁。
    def clamp_roi(self, roi, shape):
        return measure.clamp_roi(roi, shape)

    def value_to_python(self, value):
        return measure.value_to_python(value)
