#!/usr/bin/env python3
"""
nav_test_runner.py — 导航仿真自动化测试 + 指标计算

用法:
  # 前提: run_mujoco_nav.sh 已启动, 机器人已切到 walk_mode
  python3 nav_test_runner.py --goal-x 5.0 --goal-y 0.0 --timeout 120

  # 批量跑多个场景
  python3 nav_test_runner.py --batch

输出 (每次试验一个子目录):
  reports/<scenario>_<timestamp>/
    result.json       — 汇总指标
    report.md         — 可读报告
    timeseries.json   — 逐帧 GT/odom/cmd_vel
    gt.csv / odom.csv / odom_gt_paired.csv / loc_gt_paired.csv / cmd_vel.csv /
    confidence.csv / odom2map.csv / baselink2map.csv
    pidstat.log       — 可选
  reports/latest → 最近一次试验目录

Ctrl+C: 中断后仍会把已采集数据写入上述目录 (result_status=INTERRUPTED)。

尾录 (--tail-record-s, 默认 5s): Nav2 结果到达后继续采集, 捕获停后摔倒等
  延伸事件 (family① stop→lunge)。指标按锁终帧 (terminal_gt_idx) 切片计算,
  与不尾录时口径一致、批次可比; 摔倒/碰撞故意跨尾录窗延伸 (尾录内摔倒会
  把 fall 置 True / success 置 False — 这就是本功能的目的)。
  尾录专属字段: tail_record_s (实际尾录时长), settled_pos_err_m (尾录末帧
  落点误差), fall_after_result (摔倒发生在结果到达之后)。

指标:
  P0: 摔倒率, 碰撞次数
  P1: 导航成功率, 位置精度,
      定位误差 drift_* (= loc_drift_*, /baselink2map vs GT, ICP 纠正后的真实定位;
       仅当 /baselink2map 零样本时降级为 /Odometry vs GT, 见 drift_source),
      里程计漂移 fastlio2_drift_* (= odom_drift_*, /Odometry vs GT, FastLIO2 原始输出, 不含 ICP)
  P2: 速度jerk, 路径效率, 完成时间
  性能: RTF, CPU/内存 (可选 pidstat)
"""

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections import deque
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from std_msgs.msg import Float64MultiArray, Float32
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


# ═══════════════════════════════════════════════════════════
#  指标计算
# ═══════════════════════════════════════════════════════════

class MetricsCalculator:
    """收集原始数据 + 计算所有指标"""

    # 摔倒检测阈值
    FALL_Z_THRESHOLD = 0.35      # base_z < 0.35m → 摔倒
    FALL_ANGLE_THRESHOLD = math.radians(45)  # pitch/roll > 45° → 摔倒

    # 导航成功判据: GT 端点到目标 < 0.45m。
    # 0.35 是 nav2 goal checker 自身的容差, 但 nav2 用的是自身定位估计判定; 与 MuJoCo
    # GT 同刻残余中位 6cm / p95 11cm, 一两厘米的差不该翻转成败 → 加 0.10m 余量。
    # 摔倒/碰撞仍一票否决, 不受此余量影响。
    SUCCESS_GOAL_DIST_M = 0.45

    def __init__(self):
        # ground truth 数据
        self.gt_data = []        # [(sim_time, x, y, z, roll, pitch, yaw, rtf, collisions, cum_dist)]
        # cmd_vel 数据
        self.cmd_vel_data = []   # [(wall_time, vx, vy, wz)]
        # SLAM odom 数据
        self.odom_data = []      # [(sim_time, x, y)]
        # odom-GT 逐帧配对数据 (用于漂移统计)
        self.odom_paired_data = []  # [(sim_t, gt_x, gt_y, odom_x, odom_y, drift_xy)]
        # ICP 置信度 loc_fitness_ 与 map→odom 修正量 (逐帧)
        self.confidence_data = []   # [(wall_t, loc_fitness)]
        self.odom2map_data = []     # [(sim_t, x, y)]
        self.baselink2map_data = [] # [(sim_t, x, y)] ICP 纠正后的 map 系位姿
        # 定位误差逐帧配对: ICP 纠正后的 map 系位姿 vs GT (真正的定位误差)
        self.loc_paired_data = []   # [(sim_t, gt_x, gt_y, loc_x, loc_y, err_xy)]

        self.start_time = None     # goal 发出时刻 (wall clock)
        self.goal_sent_time = None  # goal 发出时刻 (wall clock, 用于 plan_time)
        self.first_motion_time = None  # 首次检测到非零 cmd_vel 的时刻
        self.end_time = None
        self.fall_detected = False
        self.first_fall_idx = None   # 首个摔倒帧下标 (区分结果前/后摔倒)
        self.terminal_gt_idx = None  # 结果到达时锁定的 GT 帧数 (尾录延伸帧不进指标)
        self.collision_total = 0
        self.max_rtf = 0.0
        self.min_rtf = 1e9

    def add_ground_truth(self, data: list):
        """data = [sim_t, x, y, z, roll, pitch, yaw, rtf, collisions, cum_dist]"""
        self.gt_data.append(tuple(data))

        # 实时检测摔倒
        z = data[3]
        roll = abs(data[4])
        pitch = abs(data[5])
        if z < self.FALL_Z_THRESHOLD or roll > self.FALL_ANGLE_THRESHOLD or pitch > self.FALL_ANGLE_THRESHOLD:
            self.fall_detected = True
            if self.first_fall_idx is None:
                self.first_fall_idx = len(self.gt_data) - 1

        # 累计碰撞
        self.collision_total = max(self.collision_total, data[8])

        # RTF 统计
        rtf = data[7]
        if rtf > 0:
            self.max_rtf = max(self.max_rtf, rtf)
            self.min_rtf = min(self.min_rtf, rtf)

    def add_cmd_vel(self, wall_time: float, vx: float, vy: float, wz: float):
        self.cmd_vel_data.append((wall_time, vx, vy, wz))

    def check_first_motion(self, wall_time: float, vx: float, wz: float):
        """检测 goal 发出后首次有速度输出 (用于计算 plan_time)"""
        if self.goal_sent_time and self.first_motion_time is None:
            if abs(vx) > 0.01 or abs(wz) > 0.01:
                self.first_motion_time = wall_time

    def add_odom(self, sim_time: float, x: float, y: float):
        self.odom_data.append((sim_time, x, y))
        # 逐帧配对 GT vs odom (时间最近邻, 窗口 0.1s)
        if self.gt_data:
            best_gt = min(self.gt_data, key=lambda g: abs(g[0] - sim_time))
            if abs(best_gt[0] - sim_time) < 0.1:
                drift = math.sqrt((x - best_gt[1])**2 + (y - best_gt[2])**2)
                self.odom_paired_data.append(
                    (sim_time, best_gt[1], best_gt[2], x, y, drift))

    def add_confidence(self, wall_time: float, fitness: float):
        """ICP 置信度 loc_fitness_，用于判定该次 ICP 是否被接受"""
        self.confidence_data.append((wall_time, fitness))

    def add_odom2map(self, sim_time: float, x: float, y: float):
        """map→odom ICP 修正量，与 /Odometry 同源比对"""
        self.odom2map_data.append((sim_time, x, y))

    def add_baselink2map(self, sim_time: float, x: float, y: float):
        """ICP 纠正后的 map 系位姿 (map→odom ∘ odom→base)"""
        self.baselink2map_data.append((sim_time, x, y))
        # 与 GT 逐帧配对 (时间最近邻, 窗口 0.1s) → 定位误差
        if self.gt_data:
            best_gt = min(self.gt_data, key=lambda g: abs(g[0] - sim_time))
            if abs(best_gt[0] - sim_time) < 0.1:
                err = math.sqrt((x - best_gt[1])**2 + (y - best_gt[2])**2)
                self.loc_paired_data.append(
                    (sim_time, best_gt[1], best_gt[2], x, y, err))

    @staticmethod
    def _err_stats(errs: list) -> dict | None:
        """误差序列 → mean/rms/max/p95 (m)"""
        if not errs:
            return None
        import numpy as np
        a = np.array(errs)
        return {
            "mean": round(float(a.mean()), 4),
            "rms": round(float(np.sqrt((a**2).mean())), 4),
            "max": round(float(a.max()), 4),
            "p95": round(float(np.sort(a)[int(len(a)*0.95)]), 4),
        }

    def compute_metrics(self, goal_x: float, goal_y: float, timeout_sec: float) -> dict:
        """计算全部指标"""
        m = {}

        # ── 尾录锁帧: 结果到达 (terminal_gt_idx) 之后的延伸帧只参与摔倒/碰撞检测,
        #    完成时间/位置误差/路径效率/漂移/速度/RTF 一律按锁帧切片计算,
        #    与不尾录时口径一致 (批次可比) ──
        if self.terminal_gt_idx is not None and 0 < self.terminal_gt_idx <= len(self.gt_data):
            term_gt = self.gt_data[:self.terminal_gt_idx]
            term_sim_t = term_gt[-1][0]
            term_odom = [d for d in self.odom_paired_data if d[0] <= term_sim_t]
            term_loc = [d for d in self.loc_paired_data if d[0] <= term_sim_t]
            term_cmd = [d for d in self.cmd_vel_data
                        if self.end_time is None or d[0] <= self.end_time]
        else:
            term_gt = self.gt_data
            term_odom = self.odom_paired_data
            term_loc = self.loc_paired_data
            # 未锁终帧（如 NO_GT）也不能把尾录窗的命令算进主指标
            term_cmd = [d for d in self.cmd_vel_data
                        if self.end_time is None or d[0] <= self.end_time]

        # === P0: 摔倒 + 碰撞 ===
        m["fall"] = self.fall_detected
        m["collisions"] = int(self.collision_total)

        # === P1: 成功/精度/漂移 ===
        if len(self.gt_data) == 0:
            m["success"] = False
            m["error_reason"] = "no_ground_truth_data"
            return m

        final_gt = term_gt[-1]
        final_x, final_y = final_gt[1], final_gt[2]
        goal_dist = math.sqrt((final_x - goal_x)**2 + (final_y - goal_y)**2)

        m["position_error_m"] = round(goal_dist, 3)
        m["success"] = (not self.fall_detected) and (m["collisions"] == 0) and (goal_dist < self.SUCCESS_GOAL_DIST_M)

        # === 规划时间: goal发出 → 首次有速度输出 ===
        if self.goal_sent_time and self.first_motion_time:
            m["plan_time_s"] = round(self.first_motion_time - self.goal_sent_time, 2)
        else:
            m["plan_time_s"] = None

        # === 定位精度 ===
        # 两套口径, 逐帧配对 GT:
        #   drift_* = loc_drift_* : /baselink2map (ICP ∘ FastLIO2, map 系) ——
        #                          真正的定位误差; 沿用旧字段名, 下游 scorer/loop 直接看这个
        #   fastlio2_drift_* = odom_drift_* : /Odometry (FastLIO2 原始输出, 不含 ICP) ——
        #                          里程计漂移; 起点不在 map 原点 / 朝向不同时含初始坐标系偏置
        #                          (如 r2s spawn yaw=90°, 该值会被整段旋转污染)
        loc_stats = self._err_stats([d[5] for d in term_loc])
        odom_stats = self._err_stats([d[5] for d in term_odom])
        # drift_* 主口径 = /baselink2map。若它完全无样本 (open3d_loc 没起 / 节点中途死),
        # 导航实际完全靠里程计定位, 主指标降级为 /Odometry vs GT (即旧 drift 语义),
        # 并写 drift_source 让下游可判。部分样本不降级 (不做混合窗口, 防口径漂移)。
        if loc_stats is not None:
            drift_stats, m["drift_source"] = loc_stats, "loc"
        elif odom_stats is not None:
            drift_stats, m["drift_source"] = odom_stats, "odom_fallback"
            print("[warn] /baselink2map 零样本 (ICP/定位节点未起?), "
                  "drift_* 降级为 /Odometry vs GT —— 纯里程计定位口径, 跨版本不可比")
        else:
            drift_stats, m["drift_source"] = None, None
        for prefix, stats in (
            ("loc_drift", loc_stats), ("drift", drift_stats),
            ("fastlio2_drift", odom_stats), ("odom_drift", odom_stats),
        ):
            for k in ("mean", "rms", "max", "p95"):
                m[f"{prefix}_{k}_m"] = stats[k] if stats else None
        m["slam_drift_m"] = m["drift_max_m"]  # 兼容旧字段名 (仅末帧)

        m["loc_drift_samples"] = len(term_loc)
        m["fastlio2_drift_samples"] = len(term_odom)
        m["odom_drift_samples"] = len(term_odom)
        if self.confidence_data:
            m["loc_confidence_median"] = round(
                float(sorted(d[1] for d in self.confidence_data)[len(self.confidence_data)//2]), 4)
        else:
            m["loc_confidence_median"] = None

        # === P2: 完成时间/路径效率/jerk ===
        if self.start_time and self.end_time:
            sim_duration = term_gt[-1][0] - term_gt[0][0] if len(term_gt) > 1 else 0
            m["completion_time_s"] = round(sim_duration, 2)
        else:
            m["completion_time_s"] = None

        # 路径效率: 直线距离 / 本 trial 内累计位移(非仿真终身累计)
        if len(term_gt) >= 2:
            start_x, start_y = term_gt[0][1], term_gt[0][2]
            straight_dist = math.sqrt((goal_x - start_x)**2 + (goal_y - start_y)**2)
            first_cum = term_gt[0][9]
            trial_dist = final_gt[9] - first_cum  # BUG-1 修: 本 trial 窗口内的位移, 非终身累计
            if trial_dist > 0.01:
                eff = straight_dist / trial_dist
                m["path_efficiency"] = round(min(max(eff, 0.0), 1.0), 3)  # clip [0, 1]
            else:
                m["path_efficiency"] = None  # 没动, 不算
        else:
            m["path_efficiency"] = None

        # 速度 jerk
        jerk_stats = self._compute_jerk(term_cmd)
        m["linear_jerk_rms"] = jerk_stats["linear_rms"]
        m["angular_jerk_rms"] = jerk_stats["angular_rms"]
        m["direction_reversals_per_sec"] = jerk_stats["reversal_rate"]

        # === 速度统计: 从 GT 轨迹差分 ===
        v_stats = self._compute_velocity_stats(term_gt)
        m.update(v_stats)

        # === 转弯半径: 从 GT 轨迹曲率 ===
        m["turning_radius_min_m"] = self._compute_min_turning_radius(term_gt)

        # === 性能 ===
        if term_gt:
            rtfs = [g[7] for g in term_gt if g[7] > 0]
            if rtfs:
                m["rtf_mean"] = round(sum(rtfs) / len(rtfs), 3)
                m["rtf_min"] = round(min(rtfs), 3)
            else:
                m["rtf_mean"] = None
                m["rtf_min"] = None
        else:
            m["rtf_mean"] = None
            m["rtf_min"] = None

        m["timeout_s"] = timeout_sec
        m["timed_out"] = (m.get("completion_time_s") or 0) >= timeout_sec * 0.95

        # ── 尾录专属字段 (延伸窗数据, 不参与上方指标口径) ──
        m["fall_after_result"] = bool(
            self.first_fall_idx is not None
            and self.terminal_gt_idx is not None
            and self.first_fall_idx >= self.terminal_gt_idx)
        if self.terminal_gt_idx is not None and self.terminal_gt_idx < len(self.gt_data):
            m["tail_record_s"] = round(self.gt_data[-1][0] - term_gt[-1][0], 2)
            settled = self.gt_data[-1]
            m["settled_pos_err_m"] = round(
                math.sqrt((settled[1] - goal_x)**2 + (settled[2] - goal_y)**2), 3)
        else:
            m["tail_record_s"] = None
            m["settled_pos_err_m"] = None

        return m

    def extract_diagnostics(self, goal_x: float, goal_y: float,
                            result_status: str = None) -> dict:
        """提取降采样时序数据 + 事件时间线，供 Agent 诊断"""
        MAX_POINTS = 120  # 降采样到 ≤120 点，控制 JSON 体积

        def downsample(data, max_pts=MAX_POINTS):
            if len(data) <= max_pts:
                return data
            stride = len(data) / max_pts
            return [data[int(i * stride)] for i in range(max_pts)]

        diag = {}

        # ── 轨迹 (GT + odom) ──────────────────────────
        gt_traj = [[round(d[0], 2), round(d[1], 3), round(d[2], 3),
                     round(d[3], 3), round(math.degrees(d[4]), 1),
                     round(math.degrees(d[5]), 1), round(math.degrees(d[6]), 1)]
                    for d in downsample(self.gt_data)]
        diag["trajectory_gt"] = gt_traj

        odom_traj = [[round(d[0], 2), round(d[1], 3), round(d[2], 3)]
                      for d in downsample(self.odom_paired_data)]
        diag["trajectory_odom"] = [[d[0], d[3], d[4]] for d in downsample(self.odom_paired_data)]

        # ── 定位误差曲线 (ICP 纠正后 /baselink2map vs GT) —— 真正的 drift ──
        loc_curve = [[d[0], round(d[5], 3)] for d in downsample(self.loc_paired_data)]
        diag["drift_curve"] = loc_curve          # 旧字段名: 现在指向真实定位误差
        diag["loc_drift_curve"] = loc_curve
        # ── 里程计漂移曲线 (FastLIO2 /Odometry vs GT, 不含 ICP) ──
        odom_curve = [[d[0], round(d[5], 3)] for d in downsample(self.odom_paired_data)]
        diag["fastlio2_drift_curve"] = odom_curve
        diag["odom_drift_curve"] = odom_curve

        # ── cmd_vel 曲线 ──────────────────────────────
        if self.goal_sent_time:
            t0 = self.goal_sent_time
            cmd_curve = [[round(d[0] - t0, 2), round(d[1], 3), round(d[3], 3)]
                         for d in downsample(self.cmd_vel_data)]
        else:
            cmd_curve = [[round(d[0], 2), round(d[1], 3), round(d[3], 3)]
                         for d in downsample(self.cmd_vel_data)]
        diag["cmd_vel_curve"] = cmd_curve

        # ── 速度曲线 (GT 差分) ────────────────────────
        vel_curve = []
        ds_gt = downsample(self.gt_data)
        for i in range(1, len(ds_gt)):
            dt = ds_gt[i][0] - ds_gt[i-1][0]
            if dt < 1e-6:
                continue
            dx = ds_gt[i][1] - ds_gt[i-1][1]
            dy = ds_gt[i][2] - ds_gt[i-1][2]
            v = math.sqrt(dx*dx + dy*dy) / dt
            vel_curve.append([round(ds_gt[i][0], 2), round(v, 3)])
        diag["velocity_curve"] = vel_curve

        # ── 事件时间线 ────────────────────────────────
        events = []
        if self.gt_data:
            events.append({"t": round(self.gt_data[0][0], 2), "type": "test_start",
                           "desc": f"pos=({self.gt_data[0][1]:.2f},{self.gt_data[0][2]:.2f})"})
        if self.goal_sent_time and self.gt_data:
            # 找到最近的 GT 帧
            nearest = min(self.gt_data, key=lambda g: abs(g[0] - 0))  # sim_time ~0 at goal
            events.append({"t": round(nearest[0], 2), "type": "goal_sent",
                           "desc": f"goal=({goal_x:.1f},{goal_y:.1f})"})
        if self.first_motion_time and self.gt_data:
            events.append({"t": "plan_done", "type": "first_motion",
                           "desc": f"plan_time={self.first_motion_time - self.goal_sent_time:.2f}s"})
        # 摔倒时刻
        if self.fall_detected:
            for d in self.gt_data:
                z, roll, pitch = d[3], abs(d[4]), abs(d[5])
                if z < self.FALL_Z_THRESHOLD or roll > self.FALL_ANGLE_THRESHOLD or pitch > self.FALL_ANGLE_THRESHOLD:
                    events.append({"t": round(d[0], 2), "type": "fall",
                                   "desc": f"z={z:.2f}m roll={math.degrees(roll):.0f}° pitch={math.degrees(pitch):.0f}°"})
                    break
        # Nav2 结果
        if result_status:
            # 结果事件标在锁终帧 (尾录延伸帧不属于导航过程)
            if self.gt_data and self.terminal_gt_idx:
                end_t = self.gt_data[self.terminal_gt_idx - 1][0]
            elif self.gt_data:
                end_t = self.gt_data[-1][0]
            else:
                end_t = 0
            events.append({"t": round(end_t, 2), "type": "nav_result",
                           "desc": result_status})

        diag["events"] = events

        # ── 摔倒分析 ──────────────────────────────────
        if self.fall_detected and len(self.gt_data) > 2:
            fall_frame = None
            for d in self.gt_data:
                z, roll, pitch = d[3], abs(d[4]), abs(d[5])
                if z < self.FALL_Z_THRESHOLD or roll > self.FALL_ANGLE_THRESHOLD or pitch > self.FALL_ANGLE_THRESHOLD:
                    fall_frame = d
                    break
            if fall_frame:
                idx = self.gt_data.index(fall_frame)
                pre_fall = self.gt_data[max(0, idx-5):idx+1]
                vel_before = []
                for i in range(1, len(pre_fall)):
                    dt = pre_fall[i][0] - pre_fall[i-1][0]
                    if dt > 1e-6:
                        dx = pre_fall[i][1] - pre_fall[i-1][1]
                        dy = pre_fall[i][2] - pre_fall[i-1][2]
                        vel_before.append(round(math.sqrt(dx*dx + dy*dy) / dt, 3))
                diag["fall_analysis"] = {
                    "fall_time_s": round(fall_frame[0], 2),
                    "fall_pos": [round(fall_frame[1], 2), round(fall_frame[2], 2)],
                    "fall_z_m": round(fall_frame[3], 3),
                    "fall_pitch_deg": round(math.degrees(fall_frame[5]), 1),
                    "fall_roll_deg": round(math.degrees(fall_frame[4]), 1),
                    "velocity_before_fall": vel_before,  # 摔倒前 5 帧速度
                }

        return diag

    def _compute_velocity_stats(self, gt_data=None) -> dict:
        """从 GT 轨迹逐帧差分计算实际线速度统计 (gt_data=None 用全量, 供锁帧切片传入)"""
        gt = gt_data if gt_data is not None else self.gt_data
        if len(gt) < 3:
            return {"vmax_m_s": None, "vmin_m_s": None,
                    "vmean_m_s": None, "vstd_m_s": None}

        velocities = []
        for i in range(1, len(gt)):
            dt = gt[i][0] - gt[i-1][0]
            if dt < 1e-6:
                continue
            dx = gt[i][1] - gt[i-1][1]
            dy = gt[i][2] - gt[i-1][2]
            v = math.sqrt(dx*dx + dy*dy) / dt
            velocities.append(v)

        if not velocities:
            return {"vmax_m_s": None, "vmin_m_s": None,
                    "vmean_m_s": None, "vstd_m_s": None}

        import numpy as np
        v_arr = np.array(velocities)
        return {
            "vmax_m_s": round(float(v_arr.max()), 3),
            "vmin_m_s": round(float(v_arr.min()), 3),
            "vmean_m_s": round(float(v_arr.mean()), 3),
            "vstd_m_s": round(float(v_arr.std()), 3),
        }

    def _compute_min_turning_radius(self, gt_data=None):
        """从 GT 轨迹三点法计算最小转弯半径 (外接圆法; gt_data=None 用全量)"""
        gt = gt_data if gt_data is not None else self.gt_data
        if len(gt) < 3:
            return None

        min_radius = float('inf')
        for i in range(1, len(gt) - 1):
            x1, y1 = gt[i-1][1], gt[i-1][2]
            x2, y2 = gt[i][1],   gt[i][2]
            x3, y3 = gt[i+1][1], gt[i+1][2]

            # 三角形边长
            a = math.sqrt((x2-x3)**2 + (y2-y3)**2)
            b = math.sqrt((x1-x3)**2 + (y1-y3)**2)
            c = math.sqrt((x1-x2)**2 + (y1-y2)**2)

            # 半周长
            s = (a + b + c) / 2

            # 三角形面积 (海伦公式)
            area_sq = s * (s-a) * (s-b) * (s-c)
            if area_sq < 1e-8:  # 近似共线, 跳过
                continue

            area = math.sqrt(area_sq)

            # 外接圆半径: R = abc / (4 * Area)
            radius = (a * b * c) / (4 * area)

            if radius < min_radius:
                min_radius = radius

        return round(min_radius, 2) if min_radius != float('inf') else None

    def _compute_jerk(self, cmd_data=None) -> dict:
        """从 cmd_vel 时间序列计算 jerk (cmd_data=None 用全量, 供锁帧切片传入)"""
        cmd = cmd_data if cmd_data is not None else self.cmd_vel_data
        if len(cmd) < 3:
            return {"linear_rms": None, "angular_rms": None, "reversal_rate": None}

        times = [d[0] for d in cmd]
        vxs = [d[1] for d in cmd]
        wzs = [d[3] for d in cmd]

        # jerk = d(acceleration)/dt ≈ Δ(Δv/Δt)/Δt
        linear_jerks = []
        angular_jerks = []
        for i in range(2, len(times)):
            dt1 = times[i-1] - times[i-2]
            dt2 = times[i] - times[i-1]
            if dt1 < 1e-6 or dt2 < 1e-6:
                continue
            a1 = (vxs[i-1] - vxs[i-2]) / dt1
            a2 = (vxs[i] - vxs[i-1]) / dt2
            dt_mid = (times[i] - times[i-2]) / 2
            if dt_mid > 1e-6:
                linear_jerks.append((a2 - a1) / dt_mid)

            w1 = (wzs[i-1] - wzs[i-2]) / dt1
            w2 = (wzs[i] - wzs[i-1]) / dt2
            if dt_mid > 1e-6:
                angular_jerks.append((w2 - w1) / dt_mid)

        # 方向反转次数
        reversals = 0
        for i in range(1, len(wzs)):
            if wzs[i] * wzs[i-1] < 0 and abs(wzs[i]) > 0.05:
                reversals += 1

        duration = times[-1] - times[0] if len(times) > 1 else 1

        import numpy as np
        lin_rms = float(np.sqrt(np.mean(np.square(linear_jerks)))) if linear_jerks else 0.0
        ang_rms = float(np.sqrt(np.mean(np.square(angular_jerks)))) if angular_jerks else 0.0

        return {
            "linear_rms": round(lin_rms, 3),
            "angular_rms": round(ang_rms, 3),
            "reversal_rate": round(reversals / max(duration, 0.1), 2),
        }


# ═══════════════════════════════════════════════════════════
#  测试执行节点
# ═══════════════════════════════════════════════════════════

class NavTestNode(Node):
    """导航测试执行器: 发 goal + 收数据 + 超时控制"""

    def __init__(self, goal_x, goal_y, goal_yaw, timeout_sec):
        super().__init__("nav_test_runner")

        self.goal_x = goal_x
        self.goal_y = goal_y
        self.goal_yaw = goal_yaw
        self.timeout_sec = timeout_sec
        self.metrics = MetricsCalculator()
        self.finished = False
        self.stop_requested = False  # Ctrl+C/SIGTERM 置位: 尾录窗内也要能立即截断
        self.result_status = None
        self._cmd_vel_received = False

        # QoS
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=200,
        )

        # 订阅
        self.create_subscription(Float64MultiArray, "/mujoco/ground_truth",
                                  self._gt_cb, sensor_qos)
        self.create_subscription(Twist, "/cmd_vel_limiter",
                                  self._cmd_vel_cb, 10)
        self.create_subscription(Odometry, "/Odometry",
                                  self._odom_cb, sensor_qos)
        self.create_subscription(Odometry, "/odom2map",
                                  self._odom2map_cb, sensor_qos)
        self.create_subscription(Float32, "/localization_3d_confidence",
                                  self._confidence_cb, 10)
        self.create_subscription(Odometry, "/baselink2map",
                                  self._baselink2map_cb, sensor_qos)

        # Nav2 action client
        self._action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # 超时定时器
        self.create_timer(1.0, self._timeout_check)
        self._start_wall = time.monotonic()

        self.get_logger().info(
            f"NavTest 启动: goal=({goal_x:.1f}, {goal_y:.1f}, yaw={math.degrees(goal_yaw):.0f}°)  timeout={timeout_sec}s"
        )

    def _gt_cb(self, msg: Float64MultiArray):
        self.metrics.add_ground_truth(msg.data)

    def _cmd_vel_cb(self, msg: Twist):
        wall_t = time.monotonic()
        self.metrics.add_cmd_vel(wall_t, msg.linear.x, msg.linear.y, msg.angular.z)
        self.metrics.check_first_motion(wall_t, msg.linear.x, msg.angular.z)

    def _odom_cb(self, msg: Odometry):
        sim_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.metrics.add_odom(sim_t, msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _odom2map_cb(self, msg: Odometry):
        sim_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.metrics.add_odom2map(sim_t, msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _confidence_cb(self, msg: Float32):
        self.metrics.add_confidence(time.monotonic(), float(msg.data))

    def _baselink2map_cb(self, msg: Odometry):
        sim_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.metrics.add_baselink2map(sim_t, msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _lock_terminal(self):
        """幂等锁终帧：idx 未设则锁到当前 GT 长度，end_time 未设则取当前时刻。

        结果/超时/拒绝/人工中断任一终态都只写在途帧之后的边界，尾录延伸帧
        不参与 position/path/drift/completion 主指标（只留摔倒/碰撞检测）。
        """
        if self.metrics.terminal_gt_idx is None:
            self.metrics.terminal_gt_idx = len(self.metrics.gt_data)
        if self.metrics.end_time is None:
            self.metrics.end_time = time.monotonic()

    def _timeout_check(self):
        if self.finished:
            return
        elapsed = time.monotonic() - self._start_wall
        if elapsed >= self.timeout_sec:
            self.get_logger().warn(f"超时 ({self.timeout_sec}s)，终止测试")
            self.result_status = "TIMEOUT"
            self._lock_terminal()
            self.finished = True

    def send_goal(self):
        """发送 NavigateToPose goal"""
        if not self._action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 action server 不可用 (10s)")
            self.result_status = "NO_NAV2"
            self._lock_terminal()
            self.finished = True
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.pose.position.x = self.goal_x
        goal_msg.pose.pose.position.y = self.goal_y
        goal_msg.pose.pose.position.z = 0.0

        # yaw → quaternion
        cy = math.cos(self.goal_yaw * 0.5)
        sy = math.sin(self.goal_yaw * 0.5)
        goal_msg.pose.pose.orientation.w = cy
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = sy

        self.get_logger().info(f"发送导航目标: ({self.goal_x:.2f}, {self.goal_y:.2f})")
        self.metrics.start_time = time.monotonic()
        self.metrics.goal_sent_time = self.metrics.start_time

        send_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_cb
        )
        send_future.add_done_callback(self._goal_response_cb)

    def _feedback_cb(self, feedback_msg):
        pass  # 可加日志，但避免刷屏

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Nav2 拒绝了目标")
            self.result_status = "REJECTED"
            self._lock_terminal()
            self.finished = True
            return
        self.get_logger().info("Nav2 接受目标，导航中...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("✓ Nav2 报告导航成功")
            self.result_status = "SUCCEEDED"
        else:
            self.get_logger().warn(f"Nav2 报告失败 (status={status})")
            self.result_status = f"FAILED_{status}"
        # 锁终帧: 此刻的 GT 帧数即指标口径边界, 之后的尾录延伸帧只做摔倒/碰撞检测
        self._lock_terminal()
        self.finished = True


# ═══════════════════════════════════════════════════════════
#  场景定义
# ═══════════════════════════════════════════════════════════

SCENARIOS = {
    "A_straight_5m": {
        "desc": "直线通行 5m (基线)",
        "goal_x": 5.0, "goal_y": 0.0, "goal_yaw": 0.0,
        "timeout": 60,
    },
    "B_obstacle_bypass": {
        "desc": "绕障碍物到 5m 处",
        "goal_x": 5.0, "goal_y": 0.0, "goal_yaw": 0.0,
        "timeout": 60,
    },
    "C_narrow_passage": {
        "desc": "穿越狭窄通道A (0.8m) 到东侧",
        "goal_x": 5.0, "goal_y": -3.0, "goal_yaw": 0.0,
        "timeout": 90,
    },
    "D_impassable": {
        "desc": "不可通过通道B (应绕路)",
        "goal_x": 5.0, "goal_y": 3.2, "goal_yaw": 0.0,
        "timeout": 90,
    },
    "E_long_distance": {
        "desc": "长距离导航 (对角 ~12m)",
        "goal_x": 8.0, "goal_y": -3.0, "goal_yaw": 0.0,
        "timeout": 120,
    },
    "F_return_trip": {
        "desc": "往返导航 (去5m再回原点)",
        "goal_x": 0.0, "goal_y": 0.0, "goal_yaw": 3.14159,
        "timeout": 120,
    },
}


# ═══════════════════════════════════════════════════════════
#  报告生成
# ═══════════════════════════════════════════════════════════

PASS = "✅"
FAIL = "❌"
WARN = "⚠️"


def format_report(scenario_name: str, scenario_desc: str, params: dict,
                  metrics: dict, timestamp: str) -> str:
    """生成 Markdown 报告"""

    status_icon = PASS if metrics.get("success") else FAIL
    fall_icon = FAIL if metrics.get("fall") else PASS
    collision_icon = PASS if metrics.get("collisions", 1) == 0 else FAIL

    rtf = metrics.get("rtf_mean")
    rtf_icon = PASS if rtf and rtf >= 0.95 else (WARN if rtf and rtf >= 0.7 else FAIL)

    lines = [
        f"# 导航测试报告: {scenario_name}",
        f"",
        f"**场景**: {scenario_desc}",
        f"**时间**: {timestamp}",
        f"**结果**: {status_icon} {'成功' if metrics.get('success') else '失败'} ({metrics.get('result_status', 'N/A')})",
        f"",
        f"## 指标总览",
        f"",
        f"| 指标 | 值 | 判定 | 说明 |",
        f"|------|-----|------|------|",
        f"| **摔倒** | {'是' if metrics.get('fall') else '否'} | {fall_icon} | z<{0.35}m 或 pitch/roll >45° |",
        f"| **碰撞** | {metrics.get('collisions', '?')} 次 | {collision_icon} | robot vs environment (排除地面) |",
        f"| **导航成功** | {'是' if metrics.get('success') else '否'} | {status_icon} | 未摔未撞且距离<{MetricsCalculator.SUCCESS_GOAL_DIST_M}m |",
        f"| **位置误差** | {metrics.get('position_error_m', '?')} m | {PASS if (metrics.get('position_error_m') is not None and metrics['position_error_m'] < MetricsCalculator.SUCCESS_GOAL_DIST_M) else FAIL} | 真实位置 vs 目标 |",
        # 稳定后误差=尾录结束(result+尾录窗)时刻 GT 距离：与判成功距离对比可看
        # 缓降滑行/到达后摔倒的最终落点（102124/130205 系列），信息项不判定
        f"| **稳定后误差** | {metrics['settled_pos_err_m'] if metrics.get('settled_pos_err_m') is not None else 'N/A'} m | — | 尾录结束真实位置 vs 目标（result+{metrics.get('tail_record_s') or 5}s） |",
        f"| **定位误差** ({'ICP缺失, 降级里程计' if metrics.get('drift_source') == 'odom_fallback' else 'ICP纠正后, 真正的 drift'}) | mean={metrics.get('drift_mean_m', 'N/A')}m max={metrics.get('drift_max_m', 'N/A')}m p95={metrics.get('drift_p95_m', 'N/A')}m | {WARN if metrics.get('drift_mean_m') is not None and metrics['drift_mean_m'] > 0.3 else (PASS if metrics.get('drift_mean_m') is not None else '—')} | {'/Odometry 降级 (无 /baselink2map)' if metrics.get('drift_source') == 'odom_fallback' else '/baselink2map (ICP∘FastLIO2, map系)'} vs ground truth (逐帧) |",
        f"| **里程计漂移** (FastLIO2, 不含 ICP) | mean={metrics.get('fastlio2_drift_mean_m', 'N/A')}m max={metrics.get('fastlio2_drift_max_m', 'N/A')}m p95={metrics.get('fastlio2_drift_p95_m', 'N/A')}m | — | /Odometry vs ground truth (逐帧); 起点非 map 原点/朝向差时含初始偏置 |",
        f"| **规划时间** | {metrics.get('plan_time_s', 'N/A')} s | — | goal发出 → 首次有速度输出 |",
        f"| **完成时间** | {metrics.get('completion_time_s', '?')} s | — | sim_time |",
        f"| **路径效率** | {metrics.get('path_efficiency', 'N/A')} | {PASS if metrics.get('path_efficiency', 0) and metrics.get('path_efficiency', 0) > 0.6 else WARN} | 直线/实际 (1.0=完美) |",
        f"| **线速度Jerk** | {metrics.get('linear_jerk_rms', 'N/A')} m/s³ | {PASS if (metrics.get('linear_jerk_rms') is not None and metrics['linear_jerk_rms'] < 2.0) else WARN} | RMS, <2.0 为平滑 |",
        f"| **角速度Jerk** | {metrics.get('angular_jerk_rms', 'N/A')} rad/s³ | — | RMS |",
        f"| **方向反转** | {metrics.get('direction_reversals_per_sec', 'N/A')} /s | {PASS if (metrics.get('direction_reversals_per_sec') is not None and metrics['direction_reversals_per_sec'] < 2.0) else WARN} | <2.0/s 为稳定 |",
        f"| **速度范围** | vmax={metrics.get('vmax_m_s', 'N/A')} vmin={metrics.get('vmin_m_s', 'N/A')} vmean={metrics.get('vmean_m_s', 'N/A')} m/s | — | GT 轨迹差分 |",
        f"| **最小转弯半径** | {metrics.get('turning_radius_min_m', 'N/A')} m | — | GT 轨迹外接圆法 |",
        f"| **RTF** | {rtf} (min: {metrics.get('rtf_min', '?')}) | {rtf_icon} | ≥0.95 为实时 |",
        f"",
        f"## 测试参数",
        f"",
        f"- 目标: ({params['goal_x']:.1f}, {params['goal_y']:.1f}, yaw={math.degrees(params['goal_yaw']):.0f}°)",
        f"- 超时: {params['timeout']}s",
        f"- 超时触发: {'是' if metrics.get('timed_out') else '否'}",
        f"",
    ]

    return "\n".join(lines)


def export_timeseries(metrics: MetricsCalculator, trial_dir: str) -> dict:
    """将内存中的逐帧数据落盘到 trial_dir (JSON + CSV)。"""
    ts = {
        "ground_truth": {
            "columns": ["sim_t", "x", "y", "z", "roll", "pitch", "yaw", "rtf", "collisions", "cum_dist"],
            "count": len(metrics.gt_data),
            "rows": [list(r) for r in metrics.gt_data],
        },
        "odometry": {
            "columns": ["sim_t", "x", "y"],
            "count": len(metrics.odom_data),
            "rows": [list(r) for r in metrics.odom_data],
        },
        "odom_gt_paired": {
            "columns": ["sim_t", "gt_x", "gt_y", "odom_x", "odom_y", "drift_xy_m"],
            "count": len(metrics.odom_paired_data),
            "rows": [list(r) for r in metrics.odom_paired_data],
        },
        "loc_gt_paired": {
            "columns": ["sim_t", "gt_x", "gt_y", "loc_x", "loc_y", "err_xy_m"],
            "count": len(metrics.loc_paired_data),
            "rows": [list(r) for r in metrics.loc_paired_data],
        },
        "cmd_vel": {
            "columns": ["wall_t", "vx", "vy", "wz"],
            "count": len(metrics.cmd_vel_data),
            "rows": [list(r) for r in metrics.cmd_vel_data],
        },
        "confidence": {
            "columns": ["wall_t", "loc_fitness"],
            "count": len(metrics.confidence_data),
            "rows": [list(r) for r in metrics.confidence_data],
        },
        "odom2map": {
            "columns": ["sim_t", "x", "y"],
            "count": len(metrics.odom2map_data),
            "rows": [list(r) for r in metrics.odom2map_data],
        },
        "baselink2map": {
            "columns": ["sim_t", "x", "y"],
            "count": len(metrics.baselink2map_data),
            "rows": [list(r) for r in metrics.baselink2map_data],
        },
    }
    if metrics.goal_sent_time is not None:
        ts["meta"] = {
            "goal_sent_wall_t": metrics.goal_sent_time,
            "first_motion_wall_t": metrics.first_motion_time,
        }

    json_path = os.path.join(trial_dir, "timeseries.json")
    with open(json_path, "w") as f:
        json.dump(ts, f, indent=2, ensure_ascii=False)

    csv_map = {
        "ground_truth": "gt.csv",
        "odometry": "odom.csv",
        "odom_gt_paired": "odom_gt_paired.csv",
        "loc_gt_paired": "loc_gt_paired.csv",
        "cmd_vel": "cmd_vel.csv",
        "confidence": "confidence.csv",
        "odom2map": "odom2map.csv",
        "baselink2map": "baselink2map.csv",
    }
    csv_paths = []
    for key, filename in csv_map.items():
        section = ts[key]
        if section["count"] == 0:
            continue
        csv_path = os.path.join(trial_dir, filename)
        with open(csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(section["columns"])
            writer.writerows(section["rows"])
        csv_paths.append(csv_path)

    return {"json": json_path, "csv": csv_paths}


def update_latest_symlink(report_dir: str, trial_dir: str) -> None:
    """reports/latest → 本次试验目录。"""
    link_path = os.path.join(report_dir, "latest")
    if os.path.islink(link_path) or os.path.exists(link_path):
        os.remove(link_path)
    os.symlink(os.path.basename(trial_dir), link_path)


def write_trial_report(scenario_name: str, params: dict, metrics: dict,
                       metrics_calc: MetricsCalculator, trial_dir: str,
                       report_dir: str, timestamp: str,
                       diagnostics: dict | None = None) -> dict:
    """把单次试验的汇总 + 时序写入 trial_dir，并更新 latest 软链。

    diagnostics: main 侧 Agent/CI 用的降采样诊断（可选）。
    """
    os.makedirs(trial_dir, exist_ok=True)

    report_path = os.path.join(trial_dir, "report.md")
    json_path = os.path.join(trial_dir, "result.json")

    report_md = format_report(scenario_name, params["desc"], params, metrics, timestamp)
    with open(report_path, "w") as f:
        f.write(report_md)

    full_result = {
        "scenario": scenario_name,
        "description": params["desc"],
        "timestamp": timestamp,
        "trial_dir": trial_dir,
        "params": {
            "goal_x": params["goal_x"],
            "goal_y": params["goal_y"],
            "goal_yaw_deg": math.degrees(params["goal_yaw"]),
            "timeout": params["timeout"],
        },
        "metrics": metrics,
    }
    if diagnostics is not None:
        full_result["diagnostics"] = diagnostics
    with open(json_path, "w") as f:
        json.dump(full_result, f, indent=2, ensure_ascii=False)

    ts_paths = export_timeseries(metrics_calc, trial_dir)
    with open(report_path, "a") as f:
        f.write("\n## 原始时序数据\n\n")
        f.write(f"- `timeseries.json` — GT / Odometry / 里程计漂移配对 / 定位误差配对 / cmd_vel / ICP置信度 / map→odom / map→base\n")
        for csv_path in ts_paths["csv"]:
            f.write(f"- `{os.path.basename(csv_path)}`\n")
        f.write("\n")

    update_latest_symlink(report_dir, trial_dir)
    full_result["_paths"] = {
        "trial_dir": trial_dir,
        "report": report_path,
        "json": json_path,
        "timeseries": ts_paths["json"],
        "csv": ts_paths["csv"],
    }
    return full_result


# ═══════════════════════════════════════════════════════════
#  CPU/内存采样 (可选)
# ═══════════════════════════════════════════════════════════

def start_pidstat(output_path: str) -> subprocess.Popen:
    """启动 pidstat 后台采样"""
    try:
        proc = subprocess.Popen(
            ["pidstat", "-ru", "1", "-C",
             "aimrt_main|mujoco_lidar_bridge|fastlio|nav2|component_container"],
            stdout=open(output_path, "w"),
            stderr=subprocess.DEVNULL,
        )
        return proc
    except FileNotFoundError:
        return None


def parse_pidstat(filepath: str) -> dict:
    """解析 pidstat 输出, 取各进程平均 CPU% 和峰值 RSS"""
    result = {}
    try:
        with open(filepath) as f:
            lines = f.readlines()
    except FileNotFoundError:
        return result

    # pidstat 格式: 多段, 每段有 Average: 行
    proc_stats = {}  # proc_name → {"cpu": [], "rss": []}
    for line in lines:
        parts = line.split()
        if len(parts) < 8:
            continue
        # CPU 段: UID PID ... %CPU %MEM ... Command
        # MEM 段: UID PID ... minflt/s majflt/s ... %MEM RSS Command
        cmd = parts[-1]
        if cmd in ("Average:", ""):
            continue
        if cmd not in proc_stats:
            proc_stats[cmd] = {"cpu": [], "rss": []}

        # 尝试提取 CPU% (倒数第 5 列附近)
        try:
            # CPU 段 (含 %CPU %MEM)
            if "%CPU" in line or parts[-3].replace(".", "").replace("-", "").isdigit():
                cpu_val = float(parts[-5])
                rss_val = float(parts[-2])
                if "kB" not in parts[-1] and cpu_val < 200:
                    proc_stats[cmd]["cpu"].append(cpu_val)
                if rss_val < 10_000_000:
                    proc_stats[cmd]["rss"].append(rss_val)
        except (ValueError, IndexError):
            pass

    for cmd, stats in proc_stats.items():
        cpus = stats["cpu"]
        rsss = stats["rss"]
        result[cmd] = {
            "cpu_mean_pct": round(sum(cpus) / len(cpus), 1) if cpus else 0,
            "cpu_max_pct": round(max(cpus), 1) if cpus else 0,
            "rss_peak_mb": round(max(rsss) / 1024, 1) if rsss else 0,
        }

    return result


# ═══════════════════════════════════════════════════════════
#  主流程
# ═══════════════════════════════════════════════════════════

def run_single_test(scenario_name: str, params: dict, report_dir: str) -> dict:
    """执行单个测试场景；每次试验写入独立子目录。Ctrl+C 仍会落盘。"""
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    trial_dir = os.path.join(report_dir, f"{scenario_name}_{timestamp}")
    os.makedirs(trial_dir, exist_ok=True)

    print(f"\n{'='*60}")
    print(f"  场景: {scenario_name} — {params['desc']}")
    print(f"  目标: ({params['goal_x']:.1f}, {params['goal_y']:.1f}, yaw={math.degrees(params['goal_yaw']):.0f}°)")
    print(f"  超时: {params['timeout']}s")
    print(f"  输出: {trial_dir}")
    print(f"{'='*60}\n")

    rclpy.init()
    node = NavTestNode(
        params["goal_x"], params["goal_y"], params["goal_yaw"], params["timeout"]
    )

    # Ctrl+C / SIGTERM → 标记结束，走正常落盘路径 (不抛 KeyboardInterrupt 丢数据)
    def _request_stop(status: str):
        node.stop_requested = True  # 无条件置位 (即使已 finished, 也要能截断进行中的尾录)
        if not node.finished:
            print(f"\n  ⚠ {status} — 中断采集，正在保存已有数据...")
            node.result_status = status
            node._lock_terminal()
            node.finished = True

    def _on_signal(signum, _frame):
        name = "INTERRUPTED" if signum == signal.SIGINT else "TERMINATED"
        _request_stop(name)

    prev_sigint = signal.signal(signal.SIGINT, _on_signal)
    prev_sigterm = signal.signal(signal.SIGTERM, _on_signal)

    pidstat_path = os.path.join(trial_dir, "pidstat.log")
    pidstat_proc = start_pidstat(pidstat_path)
    spin_start = time.monotonic()
    early_error = None

    try:
        # 等待 ground truth 数据流
        print("[1/4] 等待 ground truth 数据流...")
        while len(node.metrics.gt_data) == 0 and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - spin_start > 10:
                print("  ❌ 10s 内未收到 /mujoco/ground_truth, 请确认 sim_module 已启动并切到 walk_mode")
                early_error = "no_gt_data"
                node.result_status = "NO_GT"
                node.finished = True
                break
        if early_error is None and not node.finished:
            print("  ✓ ground truth 数据流正常")

            print("[2/4] 发送导航目标...")
            node.send_goal()

            print(f"[3/4] 等待导航完成 (最长 {params['timeout']}s, Ctrl+C 可提前结束并保存)...")
            while not node.finished:
                rclpy.spin_once(node, timeout_sec=0.5)
                if len(node.metrics.gt_data) > 0:
                    latest = node.metrics.gt_data[-1]
                    sim_t = latest[0]
                    cx, cy = latest[1], latest[2]
                    dist = math.sqrt((cx - params["goal_x"])**2 + (cy - params["goal_y"])**2)
                    elapsed_wall = time.monotonic() - spin_start
                    print(f"\r  sim_t={sim_t:.1f}s  pos=({cx:.2f},{cy:.2f})  dist={dist:.2f}m  wall={elapsed_wall:.0f}s",
                          end="", flush=True)
            print()

            # 尾录: 结果已到, 继续采集 tail_record_s 秒, 捕获停后摔倒等延伸事件
            # (family① stop→lunge 在结果后 0.6~2s)。指标按锁终帧计算不受影响;
            # 摔倒/碰撞故意延伸 — 尾录内摔倒会把 fall 置 True / success 置 False。
            # Ctrl+C/SIGTERM (stop_requested) 立即截断尾录, 不吞中断。
            tail_s = params.get("tail_record_s", 0.0)
            if tail_s > 0 and not node.stop_requested and node.metrics.goal_sent_time is not None:
                print(f"[3.5/4] 结果已到 ({node.result_status}), 尾录 {tail_s:.0f}s (捕获停后摔倒等事件)...")
                tail_wall_end = time.monotonic() + tail_s
                while time.monotonic() < tail_wall_end and not node.stop_requested:
                    rclpy.spin_once(node, timeout_sec=0.5)
                print()
    except KeyboardInterrupt:
        # 极少情况: 信号处理器未接管时兜底
        _request_stop("INTERRUPTED")
    finally:
        signal.signal(signal.SIGINT, prev_sigint)
        signal.signal(signal.SIGTERM, prev_sigterm)
        if pidstat_proc:
            try:
                pidstat_proc.terminate()
                pidstat_proc.wait(timeout=3)
            except Exception:
                pass

    # 计算并落盘 (含 Ctrl+C / 无 GT 的提前结束)
    print("[4/4] 计算指标并保存...")
    if node.metrics.end_time is None:
        node.metrics.end_time = time.monotonic()
    metrics = node.metrics.compute_metrics(params["goal_x"], params["goal_y"], params["timeout"])
    metrics["result_status"] = node.result_status or ("INTERRUPTED" if early_error is None else "NO_GT")
    if early_error:
        metrics["error_reason"] = early_error

    # 提取诊断时序数据 (轨迹、漂移曲线、事件时间线) — 供 CI/Agent
    diagnostics = node.metrics.extract_diagnostics(
        params["goal_x"], params["goal_y"], node.result_status)

    cpu_mem = parse_pidstat(pidstat_path) if os.path.exists(pidstat_path) else {}
    metrics["cpu_mem"] = cpu_mem

    try:
        node.destroy_node()
    except Exception:
        pass
    try:
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass

    # 试验目录落盘（hmj）+ diagnostics 写入 result.json（main）
    full_result = write_trial_report(
        scenario_name, params, metrics, node.metrics, trial_dir, report_dir, timestamp,
        diagnostics=diagnostics,
    )
    paths = full_result.pop("_paths")

    # 控制台摘要
    print(f"\n{'─'*60}")
    print(f"  结果: {'✅ 成功' if metrics.get('success') else '❌ 失败'} ({metrics.get('result_status')})")
    print(f"  摔倒: {'是' if metrics.get('fall') else '否'}")
    print(f"  碰撞: {metrics.get('collisions', '?')} 次")
    print(f"  位置误差: {metrics.get('position_error_m', '?')} m")
    if metrics.get('settled_pos_err_m') is not None:
        print(f"  稳定后误差: {metrics['settled_pos_err_m']} m (尾录结束 result+{metrics.get('tail_record_s') or 5}s)")
    _loc_label = "ICP后, 真正drift" if metrics.get('drift_source') != 'odom_fallback' else "ICP缺失, 降级里程计"
    print(f"  定位误差({_loc_label}): mean={metrics.get('drift_mean_m', 'N/A')}m max={metrics.get('drift_max_m', 'N/A')}m")
    print(f"  里程计漂移(FastLIO2): mean={metrics.get('fastlio2_drift_mean_m', 'N/A')}m max={metrics.get('fastlio2_drift_max_m', 'N/A')}m")
    print(f"  规划时间: {metrics.get('plan_time_s', 'N/A')}s")
    print(f"  路径效率: {metrics.get('path_efficiency', 'N/A')}")
    print(f"  速度范围: vmax={metrics.get('vmax_m_s', 'N/A')} vmin={metrics.get('vmin_m_s', 'N/A')} vmean={metrics.get('vmean_m_s', 'N/A')} m/s")
    print(f"  最小转弯半径: {metrics.get('turning_radius_min_m', 'N/A')}m")
    print(f"  线Jerk: {metrics.get('linear_jerk_rms', 'N/A')} m/s³")
    print(f"  RTF: {metrics.get('rtf_mean', 'N/A')} (min: {metrics.get('rtf_min', 'N/A')})")
    print(f"  完成时间: {metrics.get('completion_time_s', '?')} s")
    if cpu_mem:
        print(f"  CPU/内存:")
        for proc, stats in cpu_mem.items():
            print(f"    {proc}: CPU {stats['cpu_mean_pct']}% (peak {stats['cpu_max_pct']}%), RSS {stats['rss_peak_mb']}MB")
    print(f"{'─'*60}")
    print(f"  试验目录: {paths['trial_dir']}")
    print(f"  报告: {paths['report']}")
    print(f"  JSON: {paths['json']}")
    print(f"  时序: {paths['timeseries']}")
    if paths["csv"]:
        print(f"  CSV:  {', '.join(os.path.basename(p) for p in paths['csv'])}")
    print()

    return full_result


def main():
    parser = argparse.ArgumentParser(description="导航仿真自动化测试")
    parser.add_argument("--goal-x", type=float, default=5.0, help="目标 X (m)")
    parser.add_argument("--goal-y", type=float, default=0.0, help="目标 Y (m)")
    parser.add_argument("--goal-yaw", type=float, default=0.0, help="目标朝向 (rad)")
    parser.add_argument("--timeout", type=float, default=120, help="超时 (s)")
    parser.add_argument("--tail-record-s", dest="tail_record_s", type=float, default=5.0,
                        help="结果到达后的尾录时长 (s), 捕获停后摔倒等延伸事件; 0 关闭")
    parser.add_argument("--scenario", type=str, default=None,
                        help="预定义场景名 (A_straight_5m, C_narrow_passage, ...)")
    parser.add_argument("--batch", action="store_true", help="批量运行所有场景")
    parser.add_argument("--report-dir", type=str, default="reports",
                        help="报告输出目录")
    args = parser.parse_args()

    report_dir = os.path.abspath(args.report_dir)
    os.makedirs(report_dir, exist_ok=True)

    if args.batch:
        # 批量运行
        all_results = []
        for name, params in SCENARIOS.items():
            print(f"\n{'#'*60}")
            print(f"# 批量测试: {name}")
            print(f"{'#'*60}")
            params["tail_record_s"] = args.tail_record_s

            result = run_single_test(name, params, report_dir)
            all_results.append(result)

            # 场景间等待
            print("\n  场景间等待 10s (确保系统稳定)...")
            time.sleep(10)

        # 汇总
        summary_path = os.path.join(report_dir, f"batch_summary_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json")
        with open(summary_path, "w") as f:
            json.dump(all_results, f, indent=2, ensure_ascii=False)

        # 控制台汇总表
        print(f"\n{'='*80}")
        print(f"  批量测试汇总 ({len(all_results)} 个场景)")
        print(f"{'='*80}")
        print(f"{'场景':<25} {'成功':<6} {'摔倒':<6} {'碰撞':<6} {'规划(s)':<8} {'定位误差(m)':<12} {'vmax':<8} {'vmin':<8} {'R_min':<8}")
        print(f"{'─'*90}")
        for r in all_results:
            m = r.get("metrics", {})
            name = r["scenario"]
            succ = "✅" if m.get("success") else "❌"
            fall = "是" if m.get("fall") else "否"
            col = str(m.get("collisions", "?"))
            pt = str(m.get("plan_time_s", "?"))
            drift = str(m.get("drift_mean_m", "?"))
            vmax = str(m.get("vmax_m_s", "?"))
            vmin = str(m.get("vmin_m_s", "?"))
            rmin = str(m.get("turning_radius_min_m", "?"))
            print(f"{name:<25} {succ:<6} {fall:<6} {col:<6} {pt:<8} {drift:<10} {vmax:<8} {vmin:<8} {rmin:<8}")
        print(f"{'─'*90}")
        print(f"  汇总: {summary_path}\n")

    elif args.scenario:
        # 预定义场景
        if args.scenario not in SCENARIOS:
            print(f"未知场景: {args.scenario}")
            print(f"可用: {', '.join(SCENARIOS.keys())}")
            sys.exit(1)
        params = SCENARIOS[args.scenario]
        params["tail_record_s"] = args.tail_record_s
        run_single_test(args.scenario, params, report_dir)

    else:
        # 自定义单次测试
        params = {
            "desc": f"自定义 ({args.goal_x:.1f}, {args.goal_y:.1f})",
            "goal_x": args.goal_x,
            "goal_y": args.goal_y,
            "goal_yaw": args.goal_yaw,
            "timeout": int(args.timeout),
            "tail_record_s": args.tail_record_s,
        }
        run_single_test("custom", params, report_dir)


if __name__ == "__main__":
    main()
