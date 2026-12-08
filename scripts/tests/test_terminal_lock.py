#!/usr/bin/env python3
"""终帧锁单测：_lock_terminal 幂等 + 尾录延伸帧不进主指标。

nav_test_runner 顶部 import rclpy，所以运行前须 source ROS：
    source /opt/ros/humble/setup.bash
    cd /home/hmj/humanoid_ws/F1/scripts
    python3 tests/test_terminal_lock.py -v      # 或 python3 -m unittest tests.test_terminal_lock -v
"""
import os
import sys
import time
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from nav_test_runner import MetricsCalculator, NavTestNode  # noqa: E402


def _gt(sim_t, x, y=0.0, z=0.8, cum=0.0, collisions=0):
    """GT 帧: (sim_time, x, y, z, roll, pitch, yaw, rtf, collisions, cum_dist)"""
    return [sim_t, x, y, z, 0.0, 0.0, 0.0, 40.0, collisions, cum]


def _make_calc(with_tail: bool) -> MetricsCalculator:
    """基准 9 帧 GT/cmd/odom；可选在锁帧之后追加 4s 尾录（含摔倒帧）。"""
    m = MetricsCalculator()
    m.start_time = 1.0
    for i in range(9):
        t = float(i)
        m.add_ground_truth(_gt(t, i * 0.1, cum=i * 0.1))
        # 逐帧配对需先有 GT（add_odom 内部按时间找最近帧）
        m.add_odom(t, i * 0.1 + 0.02, 0.0)
        m.add_cmd_vel(1.0 + i * 0.1, 0.5, 0.0, 0.0)

    m.terminal_gt_idx = len(m.gt_data)
    m.end_time = 2.0  # 锁帧时刻：基准 cmd 全在窗内

    if with_tail:
        # 结果后 4s 尾录：位置远走 + z 塌落（摔倒）+ 反向速度
        m.add_ground_truth(_gt(12.0, 3.0, z=0.1, cum=1.2))
        m.add_odom(12.0, 3.1, 0.0)
        m.add_cmd_vel(10.0, -1.0, 0.0, 1.0)
    return m


class TestTerminalLock(unittest.TestCase):

    def test_lock_terminal_idempotent(self):
        node = object.__new__(NavTestNode)  # 不 init rclpy，只测锁逻辑
        node.metrics = MetricsCalculator()
        node.metrics.gt_data = [_gt(0.0, 0.0), _gt(1.0, 0.1)]

        NavTestNode._lock_terminal(node)
        idx, end_t = node.metrics.terminal_gt_idx, node.metrics.end_time
        self.assertEqual(idx, 2)
        self.assertIsNotNone(end_t)

        # 尾录继续进 GT；再锁一次不得移动边界
        node.metrics.gt_data.append(_gt(5.0, 0.5))
        time.sleep(0.01)
        NavTestNode._lock_terminal(node)
        self.assertEqual(node.metrics.terminal_gt_idx, idx)
        self.assertEqual(node.metrics.end_time, end_t)

    def test_tail_frames_excluded_from_metrics(self):
        base = _make_calc(with_tail=False).compute_metrics(0.9, 0.0, 60)
        tail = _make_calc(with_tail=True).compute_metrics(0.9, 0.0, 60)

        # 主指标按锁帧切片，与不尾录完全同口径
        # （success 例外：摔倒检测按设计含尾录窗，result 后摔仍判失败）
        for key in ("position_error_m", "completion_time_s",
                    "path_efficiency", "drift_mean_m", "drift_max_m",
                    "rtf_mean", "linear_jerk_rms", "angular_jerk_rms",
                    "direction_reversals_per_sec", "turning_radius_min_m"):
            self.assertEqual(base[key], tail[key], msg=key)

        self.assertEqual(tail["completion_time_s"], 8.0)
        self.assertEqual(tail["position_error_m"], 0.1)
        self.assertTrue(base["success"])
        self.assertFalse(tail["success"])  # 尾录窗内摔倒仍判失败（既有语义）

        # 尾录专属字段：摔倒归到 result 之后，位置误差仍锁终帧
        self.assertTrue(tail["fall"])
        self.assertTrue(tail["fall_after_result"])
        self.assertFalse(base["fall_after_result"])
        self.assertEqual(tail["tail_record_s"], 4.0)
        self.assertAlmostEqual(tail["settled_pos_err_m"], 2.1)


if __name__ == "__main__":
    unittest.main()