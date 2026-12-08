#!/usr/bin/env python3
# ============================================================
# real2sim 链式导航跑 — r2s_chain.py（人 / agent 双用，2026-11-24）
#
# 把 P3 链式协议固化为一个脚本：preflight 体检 → 链式腿(walk 接力、
# 腿间零空闲、防 P6 慢性站立熔断) → 每腿自动指标(落点误差/朝向残差/
# col/路径) → results.json + 退出码。等价于 /tmp/r2s_p3{,b}.sh 的升级版。
#
# ── 人手动用法（栈已起: tmux attach 看 pane）──
#   python3 r2s_chain.py preflight                 # 只体检（load/TF/GT 三门）
#   python3 r2s_chain.py leg A --x -3.22 --y 3.24  # 单腿冒烟（yaw 默认 0）
#   python3 r2s_chain.py leg B --x -2.68 --y -0.50 --yaw -90
#   python3 r2s_chain.py pass1                     # 全链 A→S1→B→S2→C (yaw=0)
#   python3 r2s_chain.py pass2                     # yaw 对齐真机协议链 6 腿
#   python3 r2s_chain.py goals '[{"name":"D","x":1.0,"y":2.0,"yaw_deg":90}]'
#   python3 r2s_chain.py leg A --x -3.22 --y 3.24 --yaw 180 --repeat 8
#                                    # 同点独立试次×8（腿间自动走回起点, A/B 用）
#   python3 r2s_chain.py leg A --x -3.22 --y 3.24 --yaw 180 --repeat 8 --fresh --boot
#                                    # 逐试次重启栈: spawn 即起点零偏差, 试次间零耦合
#                                    # （走回模式会串累积: 11-30 smoke 实锤试次2定位劣化）
#   python3 r2s_chain.py goalclient --x -3.22 --y 3.24 --yaw 180
#                                    # 裸 goal client（栈已在时）: send 看门狗单步调试
#
# ── agent 用法（同一条路，多三个机器接口）──
#   python3 r2s_chain.py pass2 --boot --kill-session --json /tmp/out.json
#   退出码: 0=全绿  2=preflight 拒跑(含 boot 未就绪)  3=有腿失败
#   results.json 默认落 <bagroot>/results.json（人跑也会写，无害）
#   --boot 会自己起 launcher(tmux 7 窗) + 等 TF 就绪；不带 --boot 则要求栈已在
#
# 纪律内置:
#   - 域未设置直接拒跑（防占人类域 0）；显式 --domain 0 会大声警告后放行
#   - load 1min ≥ max-load(默认 20, 81 40 核) 拒跑（11-24 fastlio 饥饿教训）
#   - TF camera_init→body stamp 落后 /clock >2s 拒跑（假死/饥饿签名）
#   - /mujoco/ground_truth 无数据拒跑（栈没起/域不对）
#   - 链中某腿失败不中断后续腿（抢占自愈），最后汇总+退出码 3
#   - 全程结束自动 stand_mode（walk 零令蠕漂教训）
#   - 每腿录包含 /plan、/tf_static、mode 与 costmap（与 record_nav_trial.sh 同
#     topic/QoS 口径, 见 TOPICS/QOS_OVERRIDE_YAML）; /tf_static 显式
#     transient_local（真机包里那 3 条是启动时序碰巧录到的, 不能依赖）
#   - Ctrl+C/SIGTERM: 腿内 finally 先 cancel_all_goals 停发令 → 停 recorder 收
#     metadata; main 收尾再 cancel_all_goals → stand_down, 在途腿
#     status=INTERRUPTED 落 results.json（interrupted=true, 退出码 130）。
#     stand 过渡发生在该腿 recorder 关闭之后, 故不进包（v2 订正, 已知）
#   - pane 留证: launcher tmux 各窗控制台输出 pipe-pane 全程落盘
#     <bagroot>/logs/<试次>/<窗口>.log（11-30 教训: TIMEOUT 后 kill_session
#     焚掉 nav2 pane, no-start 根因只剩 bag 旁证; 无条件全抓, 不做失败预判）;
#     收摊 kill 前 capture-pane 全窗扫尾——pipe 只留接上之后的输出, boot 头
#     几秒（早期崩溃栈/首条 mode 事件）在 scrollback 里, 12-01 A_r3 aimrt
#     0 行无法定「死 vs 聋」之痛（12-01 教训）
#   - 非到达腿链上定性两族（宁缺勿错, 签名外不定性只记帧数）:
#     no_start（启动竞态, 11-30 A/B 三例）=录包存活且全程零 /cmd_vel;
#     no_exec（mode-miss, 12-01 A_r3）=cmd 全程在流而 GT 零位移（小脑
#     未收 walk_mode 零执行）→ leg.no_start/no_exec=true, verdict 计数
#   - goal 发送默认走内置 goalclient（send 响应看门狗, 11-30 no-start 定谳修法）:
#     send 后 --send-timeout(15s) 无 Goal accepted → 重发 ×--max-attempts(3);
#     受理后 --cmd-watchdog(20s) 无 /cmd_vel 活动样本 → 取消重发; 总预算
#     goal-timeout 不变。状态经 R2S_GOALCLIENT json 终行回报, attempts/
#     send_lag_s/first_cmd_delay_s 落 results.json; 客户端崩溃自动回退 legacy CLI
#   - no_exec（聋）救援 ③（12-01 定谳聋非死）: 受理后首个活跃 cmd 计时满
#     rescue_window(6s) 而 GT 位移 <rescue_gt_drift(0.15m) → 单发重发一次
#     walk_mode burst（幂等状态事件; 34 腿实测健康腿 2.0s 内必过 0.15m,
#     6s=3× 裕度）; 武装窗 accept+30s 内才待命（不碰行走中段）。
#     rescued=true 落 json/verdict; 救活=SUCCEEDED+rescued, 救不活=TIMEOUT+
#     rescued（聋=永久卡死, 即 ④ 根因证据）; --no-rescue 关闭（攒原生态样本）
#   - --repeat 试次间自动走回 --start 起点（sim 无 teleport API 的诚实替代）；
#     每试次记 start_dev_m 落点起点偏差, verdict 汇总到达率
# ============================================================
import argparse
import json
import math
import os
import re
import shlex
import signal
import sqlite3
import subprocess
import sys
import time
from pathlib import Path

DEFAULT_WS = '/home/robot/hmj_projects/F1_r2s'   # 81; WSL 用 --ws /home/hmj/humanoid_ws/F1
DEFAULT_BAG_BASE = '/home/robot/bags'
DEFAULT_SESSION = 'f1_sim_nav_real'
DEFAULT_LOG = '/tmp/r2s_chain.log'
MAX_LOAD = 20.0          # 81 40 核机门槛（11-24 教训）
TF_LAG_GREEN = 0.5       # 绿：stamp 与 clock 差 ≤0.5s
TF_LAG_GATE = 2.0        # 闸：>2s 拒跑
GOAL_TIMEOUT = 200
# goalclient（send 响应看门狗 + no_exec 救援）默认参数 — main() 按命令行覆写
# rescue_*: 健康腿 34 试次实测受理后 2.0s 内 GT 位移必过 0.15m → window 6s
# =3× 裕度; 武装窗 30s 限定起步侧（no_exec=起步家族, 不碰行走中段）
GOAL_CLIENT_CFG = {'send_timeout': 15.0, 'cmd_watchdog': 20.0, 'max_attempts': 3,
                   'rescue_window': 6.0, 'rescue_gt_drift': 0.15,
                   'rescue_armed': 30.0, 'no_rescue': False}
# no_exec（mode-miss）链上定性闸门 — 12-01 A_r3 签名: /cmd_vel ≈20Hz×200s≈3900 帧
# 全程在流而 GT path 0.00m; 闸门留裕度防误标（真导航失败 GT path 会长大）
NO_EXEC_CMD_MIN = 1000    # /cmd_vel 帧 >1000 = 命令全程在流
NO_EXEC_PATH_MAX = 0.3    # GT 位移 <0.3m = 机体没动（no_start 蠕漂族 GT 也 ≤0.13m,
                          # 但其 cmd=0 先入 no_start 分支, 两族不重叠）

# /map boot 质检 — 12-01 A_r5 定谳: load_node 响应竞态 → map_server 编排脱钩 →
# /map 永不发布 → planner 必卡死（结构死, 链上重发 goal 无用）。签名=nav2 action
# 已在而 /map 迟迟不发 → BOOTFAIL(map_dead) 弃本腿（fresh 下试次自带整栈重启）。
MAP_ECHO_TIMEOUT = 6      # /map latched 消息等待（transient_local, 在则 <1s 返回）
MAP_GRACE_S = 30          # nav2 就绪后容忍 /map 缺席的窗（健康腿 nav2 active 前图已发）

# 与 record_nav_trial.sh 对齐（12.15 runbook 的 L1/plan 与 L4 costmap 取证需要）:
# /plan + costmap + voxel + /tf_static + mode 话题; QoS 见 QOS_OVERRIDE_YAML。
TOPICS = ['/mujoco/ground_truth', '/cmd_vel', '/cmd_vel_limiter', '/Odometry', '/tf',
          '/plan', '/tf_static', '/stand_mode', '/walk_mode',
          '/local_costmap/costmap', '/local_costmap/costmap_updates',
          '/global_costmap/costmap', '/global_costmap/costmap_updates',
          # 体素: 现栈实际话题是 voxel_grid (VoxelGrid, reliable+transient_local);
          # voxel_marked_cloud 是早期脚本里的名字, 现栈无此发布者, 录不到也不报错。
          '/local_costmap/voxel_grid',
          '/local_costmap/voxel_marked_cloud']

# 录包 QoS 覆盖（与 record_nav_trial.sh 同口径）:
#   costmap 整图 = reliable + transient_local (depth 1), *_updates = reliable + volatile
#   (depth 5); voxel_grid 与整图同 QoS (发布端 reliable+transient_local, volatile
#   订阅不兼容会零消息), 旧名 voxel_marked_cloud 保 best_effort 兜真机自定义插件;
#   /tf_static 必须显式 transient_local——真机包里那 3 条是启动时序碰巧录到的, 不能依赖。
QOS_OVERRIDE_YAML = """\
/Odometry:
  history: keep_last
  depth: 50
  reliability: best_effort
  durability: volatile
/tf_static:
  history: keep_last
  depth: 1
  reliability: reliable
  durability: transient_local
/local_costmap/costmap:
  history: keep_last
  depth: 1
  reliability: reliable
  durability: transient_local
/local_costmap/costmap_updates:
  history: keep_last
  depth: 5
  reliability: reliable
  durability: volatile
/global_costmap/costmap:
  history: keep_last
  depth: 1
  reliability: reliable
  durability: transient_local
/global_costmap/costmap_updates:
  history: keep_last
  depth: 5
  reliability: reliable
  durability: volatile
/local_costmap/voxel_grid:
  history: keep_last
  depth: 1
  reliability: reliable
  durability: transient_local
/local_costmap/voxel_marked_cloud:
  history: keep_last
  depth: 5
  reliability: best_effort
  durability: volatile
"""

_STOP = {'flag': False}          # 中断标志（handler 置位; 主流程靠 KeyboardInterrupt 退出）
_CURRENT_LEG = {'leg': None}     # 在途腿骨架: 中断时据此写 status=INTERRUPTED

# P3 定版目标（真机同协议）; S*=spawn 备用点
PASS1 = [('A', -3.22, 3.24, 0.0), ('S1', 0.14, 0.51, 0.0),
         ('B', -2.68, -0.50, 0.0), ('S2', 0.14, 0.51, 0.0),
         ('C', 1.15, 3.23, 0.0)]
PASS2 = [('S0', 0.14, 0.51, 0.0), ('A', -3.22, 3.24, 180.0),
         ('S1', 0.14, 0.51, 0.0), ('B', -2.68, -0.50, -90.0),
         ('S2', 0.14, 0.51, 0.0), ('C', 1.15, 3.23, 0.0)]

_LOGFH = None


def log(msg):
    global _LOGFH
    line = '[%s] %s' % (time.strftime('%H:%M:%S'), msg)
    print(line, flush=True)
    if _LOGFH:
        _LOGFH.write(line + '\n')
        _LOGFH.flush()


# ---------- 纯函数（无 ROS 依赖，可单测） ----------

def parse_gt_text(text):
    """GT 快照文本 → [simt,x,y,z,roll,pitch,yaw,rtf,col,dist] 或 None。
    容忍 DDS 'A message was lost' 噪声行。"""
    m = re.search(r"array\('d',\s*\[([^\]]*)\]", text)
    if not m:
        return None
    try:
        vals = [float(v) for v in m.group(1).replace(',', ' ').split()]
    except ValueError:
        return None
    return vals if len(vals) >= 10 else None


def goalclient_json(out):
    """goalclient 的 R2S_GOALCLIENT json 终行 → dict（无则 None）。"""
    m = re.search(r'R2S_GOALCLIENT\s*(\{.*\})', out)
    if not m:
        return None
    try:
        return json.loads(m.group(1))
    except Exception:
        return None


def status_from_output(out, rc):
    """goalclient json 终行（优先）/ ros2 action send_goal 输出 → 状态串。"""
    gc = goalclient_json(out)
    if gc and gc.get('status'):
        return gc['status']
    st = None
    for m in re.finditer(r'Goal finished with status: (\w+)', out):
        st = m.group(1)
    if st:
        return st
    if rc == 124:
        return 'TIMEOUT'   # 客户端盲等/孤儿 goal 家族
    return 'UNKNOWN(rc=%d)' % rc


def wrap_deg(d):
    """归一到 [-180,180)（取 abs 后无符号歧义）。"""
    return (d + 180.0) % 360.0 - 180.0


def yaw_err_deg(goal_yaw_rad, actual_yaw_rad):
    return wrap_deg(math.degrees(goal_yaw_rad - actual_yaw_rad))


# ---------- ROS 封装 ----------

def build_env(ws):
    """source ROS + 工作区后抓完整 env（PATH/AUCTION 等），后续子进程全用它。"""
    setup = Path(ws) / 'navigation' / 'install' / 'setup.bash'
    if not setup.is_file():
        sys.exit('[FATAL] 找不到 %s\n'
                 '  81 默认工作区不对？手动指定: --ws /path/to/F1_r2s' % setup)
    cmd = ('source /opt/ros/humble/setup.bash && source %s && env -0' % setup)
    r = subprocess.run(['bash', '-c', cmd], capture_output=True)
    env = {}
    for chunk in r.stdout.split(b'\0'):
        if b'=' in chunk:
            k, _, v = chunk.partition(b'=')
            env[k.decode()] = v.decode()
    return env


def sh(env, args, timeout=None):
    return subprocess.run(args, env=env, capture_output=True,
                          text=True, timeout=timeout)


def snap(env, bagroot, tag):
    """GT 单帧快照：追加落盘并返回解析值。"""
    r = sh(env, ['timeout', '4', 'ros2', 'topic', 'echo',
                 '/mujoco/ground_truth', '--once', '--field', 'data'], timeout=8)
    f = bagroot / ('%s_gt.txt' % tag)
    with f.open('a') as fh:
        fh.write(r.stdout)
    return parse_gt_text(r.stdout)


def tf_stamp_of(env, parent, child, tries=5):
    """从 /tf 抓 parent→child 最新 stamp（epoch 秒, sim 域）。"""
    pat = re.compile(
        r'sec:\s*(\d+)\s+nanosec:\s*(\d+)\s+frame_id:\s*%s\s+child_frame_id:\s*%s'
        % (re.escape(parent), re.escape(child)))
    for _ in range(tries):
        r = sh(env, ['timeout', '5', 'ros2', 'topic', 'echo', '/tf', '--once'],
               timeout=8)
        m = pat.search(r.stdout)
        if m:
            return int(m.group(1)) + int(m.group(2)) * 1e-9
    return None


def clock_now(env):
    r = sh(env, ['timeout', '5', 'ros2', 'topic', 'echo', '/clock', '--once'],
           timeout=8)
    m = re.search(r'sec:\s*(\d+)\s+nanosec:\s*(\d+)', r.stdout)
    return int(m.group(1)) + int(m.group(2)) * 1e-9 if m else None


def nav2_ready(env):
    r = sh(env, ['timeout', '6', 'ros2', 'action', 'list'], timeout=9)
    return '/navigate_to_pose' in r.stdout


def map_ready(env):
    """/map 已发布? map_server=transient_local latched, 晚订者也能收到保留消息;
    6s 收不到=没发布。--no-arr 省整图 data 数组（header+info 照印, resolution 在 info）。
    坑（12-01 探针误杀 4/4 两连定谳）: ① Humble CLI 只给 --qos-durability 不够
    ——latched 消息收不到（/tf_static 同症状）, 必须连 --qos-reliability reliable
    一起显式给; ② --field metadata 是无效字段——OccupancyGrid 只有 header/info/data
    （尺寸在 info）, 消息一到就 AttributeError 空 stdout, 单修① 照样 4/4 误杀。
    命令形态=12-01 健康调试栈活体实测秒收版, 勿再引入未实测变体。"""
    r = sh(env, ['timeout', str(MAP_ECHO_TIMEOUT), 'ros2', 'topic', 'echo',
                 '/map', '--once', '--no-arr',
                 '--qos-reliability', 'reliable',
                 '--qos-durability', 'transient_local'],
           timeout=MAP_ECHO_TIMEOUT + 3)
    return 'resolution' in r.stdout


# ---------- 证据留档（pane 留证 + no_start 定性） ----------

_PIPED = set()          # (session, window, logdir) 已接 pipe-pane（幂等跳过）
_PIPED_LATEST = {}      # (session, window) → logdir：同名 session 重启（fresh）后
                        # 指向最新接管点——收摊扫尾按它落文件


def capture_panes(session, logdir):
    """launcher tmux 各窗控制台输出全程落盘 → logdir/<窗口>.log（pipe-pane 流式）。
    幂等（已接跳过）；窗口未起跳过、下一轮补接；pane 死/收摊后流自然终止。
    pipe-pane 只留「接上之后」的输出——preflight 每轮补接, boot 头几秒可能缺。
    注意 -o: 已有 pipe 的 pane 不重复开（人侧手动 pipe 不被顶掉）。"""
    logdir = Path(logdir)
    r = subprocess.run(['tmux', 'list-windows', '-t', '=' + session,
                        '-F', '#{window_name}'], capture_output=True, text=True)
    if r.returncode != 0:
        return False          # session 不在（未 --boot / 人侧别名不同）——静默跳过
    logdir.mkdir(parents=True, exist_ok=True)   # pipe 先于首行写入建目录
    new = 0
    for w in [x for x in r.stdout.splitlines() if x]:
        key = (session, w, str(logdir))
        if key in _PIPED:
            continue
        f = logdir / (re.sub(r'[^A-Za-z0-9_.-]+', '_', w) + '.log')
        # stdbuf 行缓冲（cat 默认块缓冲, 证据要低延迟）; 窗名=launcher 显式 -n 命名稳定
        p = subprocess.run(['tmux', 'pipe-pane', '-o',
                            '-t', '%s:%s' % (session, w),
                            'stdbuf -oL cat >> %s 2>&1' % shlex.quote(str(f))],
                           capture_output=True)
        if p.returncode == 0:
            _PIPED.add(key)
            _PIPED_LATEST[(session, w)] = str(logdir)
            new += 1
    if new:
        log('pane 留证 +%d 窗 → %s' % (new, logdir))
    return True


def capture_panes_final(session):
    """收摊 kill 前 capture-pane 全窗扫尾: 把 scrollback 整段倒进各窗留证文件。
    pipe-pane 只留接上之后的输出, boot 头几秒（早期崩溃栈/首条 mode 事件）还
    留在 tmux scrollback 里——12-01 A_r3 aimrt 0 行无法定「死 vs 聋」即此洞。
    按 _PIPED_LATEST 落回各窗自己的留证文件, 追加+标记行（与 pipe 流重叠无害,
    文件内一段式读全）。从未留证过的窗跳过（不凭空造文件）。"""
    r = subprocess.run(['tmux', 'list-windows', '-t', '=' + session,
                        '-F', '#{window_name}'], capture_output=True, text=True)
    if r.returncode != 0:
        return
    n = 0
    for w in [x for x in r.stdout.splitlines() if x]:
        logdir = _PIPED_LATEST.get((session, w))
        if not logdir:
            continue
        p = subprocess.run(['tmux', 'capture-pane', '-p', '-S', '-100000',
                            '-t', '%s:%s' % (session, w)],
                           capture_output=True, text=True)
        if p.returncode != 0 or not p.stdout:
            continue
        f = Path(logdir) / (re.sub(r'[^A-Za-z0-9_.-]+', '_', w) + '.log')
        with f.open('a') as fh:
            fh.write('\n---- capture-pane 扫尾 (scrollback 全量, 补 boot 头) ----\n')
            fh.write(p.stdout)
        n += 1
    if n:
        log('pane 扫尾 +%d 窗（scrollback 全量, 补 boot 头）' % n)


def bag_topic_msg_count(bagdir, topic):
    """rosbag2 .db3 直查某 topic 消息数（零 ROS, sqlite3）。None=目录缺失/库坏。"""
    if not bagdir:
        return None
    dbs = list(Path(bagdir).glob('*.db3'))
    if not dbs:
        return None
    try:
        con = sqlite3.connect(str(dbs[0]))
        try:
            n = con.execute(
                'SELECT COUNT(*) FROM messages m JOIN topics t'
                ' ON m.topic_id = t.id WHERE t.name = ?', (topic,)).fetchone()[0]
        finally:
            con.close()
        return int(n)
    except Exception as e:
        log('bag 消息数查询失败 %s: %s' % (dbs[0], e))
        return None


def classify_failure_family(leg):
    """非到达腿链上自动定性（宁缺勿错, 录包死/库坏/签名外不定性——只记帧数旁证）:
    闸门含 NO_ACCEPT（goalclient attempts 耗尽, 12-01 A_r5 曾绕过致 verdict 漏计）。
    - no_start（启动竞态, 11-30 A/B 三例签名）: 录包存活（GT>0 帧）且全程零
      /cmd_vel → goal 受理后 nav2 零令, 原地蠕漂至超时。
    - no_exec（mode-miss, 12-01 A_r3 签名）: 录包存活 + /cmd_vel 帧
      >NO_EXEC_CMD_MIN（命令全程在流）+ GT path<NO_EXEC_PATH_MAX（机体零位移）
      → 命令有令而小脑未收 walk_mode 零执行（cmd_vel_limiter 帧数一并留证）。"""
    if leg.get('status') not in ('TIMEOUT', 'ABORTED', 'FAILED', 'NO_ACCEPT'):
        return
    gt_n = bag_topic_msg_count(leg.get('bag'), '/mujoco/ground_truth')
    cmd_n = bag_topic_msg_count(leg.get('bag'), '/cmd_vel')
    if cmd_n == 0 and (gt_n or 0) > 0:
        leg['no_start'] = True
        log('  %s 定性 no_start（启动竞态）: 录包存活 GT=%d 帧而 /cmd_vel 全程 0 帧'
            % (leg['name'], gt_n))
    elif ((gt_n or 0) > 0 and (cmd_n or 0) > NO_EXEC_CMD_MIN
          and leg.get('path_m') is not None
          and leg['path_m'] < NO_EXEC_PATH_MAX):
        lim_n = bag_topic_msg_count(leg.get('bag'), '/cmd_vel_limiter')
        leg.update(no_exec=True, cmd_vel_n=cmd_n)
        if lim_n is not None:
            leg['cmd_limiter_n'] = lim_n
        log('  %s 定性 no_exec（mode-miss）: 录包存活 GT=%d 帧、/cmd_vel %d 帧'
            '全程在流而 GT path %.2fm（命令有令机体零执行）'
            % (leg['name'], gt_n, cmd_n, leg['path_m']))
    elif gt_n:
        leg['cmd_vel_n'] = cmd_n   # 未定性仅记数, 供事后旁证


# ---------- preflight ----------

def preflight(env, max_load, boot_wait=False, need_nav2=True, session=None,
              logdir=None):
    """五门体检（load/TF/GT/nav2/map）。返回 (pass, detail)。
    boot_wait=True 时轮询等栈就绪；need_nav2=False 供采图等无 nav2 场景。
    session+logdir 给了就顺路 pane 留证（轮询每轮补接, 幂等）。"""
    load1 = os.getloadavg()[0]
    if load1 >= max_load:
        return False, {'load1': load1, 'reason': 'load 1min %.1f ≥ %.0f（11-24 fastlio 饥饿教训，拒跑）' % (load1, max_load)}
    detail = {'load1': load1}

    deadline = time.time() + (150 if boot_wait else 0)
    nav2_green_t = None
    while True:
        if session and logdir:
            capture_panes(session, logdir)   # 窗未起也无妨, 轮询每轮补接
        clock = clock_now(env)
        body = tf_stamp_of(env, 'camera_init', 'body')
        gt = snap(env, Path('/tmp'), 'preflight_probe') if clock else None
        nav2 = nav2_ready(env) if need_nav2 else True
        map_ok = True   # nav2 未就绪时不查（必缺, 记 nav2 即可）; 非 nav2 场景不查
        if need_nav2 and nav2:
            if nav2_green_t is None:
                nav2_green_t = time.time()
            map_ok = map_ready(env)
            if not map_ok and time.time() - nav2_green_t > MAP_GRACE_S:
                return False, dict(detail, reason=(
                    '/map nav2 就绪后 %ds 未发布（map_server 编排脱钩签名,'
                    ' planner 必卡; BOOTFAIL map_dead）' % MAP_GRACE_S))
        if clock and body and gt and nav2 and map_ok:
            lag = clock - body
            detail.update(tf_lag_s=round(lag, 2), clock=round(clock, 1))
            if lag > TF_LAG_GATE:
                if time.time() < deadline:
                    log('  TF lag %.1fs 未就绪，等栈起（preflight 轮询）...' % lag)
                    time.sleep(5)
                    continue
                return False, dict(detail, reason='camera_init→body stamp 落后 /clock %.1fs（fastlio 假死签名）' % lag)
            detail['tf_green'] = lag <= TF_LAG_GREEN
            return True, detail
        if time.time() < deadline:
            miss = [n for n, v in (('clock', clock), ('tf', body), ('gt', gt),
                                   ('nav2', nav2), ('map', map_ok)) if not v]
            log('  栈未就绪缺 %s，等 5s ...' % '/'.join(miss))
            time.sleep(5)
            continue
        miss = [n for n, v in (('clock', clock), ('tf', body), ('gt', gt),
                               ('nav2', nav2), ('map', map_ok)) if not v]
        return False, dict(detail, reason='栈未就绪: 缺 %s（栈没起或域不对）' % '/'.join(miss))


# ---------- 腿执行 ----------

def next_bag_dir(bagroot, name):
    d = bagroot / name
    i = 1
    while d.exists():          # record -o 不能指向已存在目录（rosbag2 坑）
        i += 1
        d = bagroot / ('%s_%d' % (name, i))
    return d


# ---------- goalclient（send 响应看门狗, 11-30 no-start 定谳修法） ----------

def goalclient_cmd(env, x, y, yaw_deg, goal_timeout):
    """以子进程跑内置 goalclient（继承已 source 的 env, rclpy 可导入）。
    返回 (out, rc)。rc: 0=终态 124=预算耗尽/未受理；崩溃无 json 终行, 调用方回退。"""
    cfg = GOAL_CLIENT_CFG
    argv = [sys.executable, os.path.abspath(__file__), 'goalclient',
            '--x', str(x), '--y', str(y), '--yaw', str(yaw_deg),
            '--goal-timeout', str(goal_timeout),
            '--send-timeout', str(cfg['send_timeout']),
            '--cmd-watchdog', str(cfg['cmd_watchdog']),
            '--max-attempts', str(cfg['max_attempts'])]
    if cfg.get('no_rescue'):
        argv.append('--no-rescue')
    try:
        p = subprocess.Popen(argv, env=env, stdout=subprocess.PIPE,
                             stderr=subprocess.PIPE, text=True)
    except OSError as e:   # 解释器/脚本本身起不来
        return 'goalclient Popen 失败: %s' % e, 127
    try:
        out, err = p.communicate(timeout=goal_timeout + 60)
        return (out or '') + (err or ''), p.returncode
    except subprocess.TimeoutExpired:   # 内部预算兜底, 理论不可达
        p.kill()
        out, err = p.communicate()
        return (out or '') + (err or ''), 124
    except BaseException:
        # KeyboardInterrupt/SIGTERM: 不能留 goalclient 孤儿继续等 goal
        p.terminate()
        try:
            p.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
            p.communicate()
        raise


def goalclient_main(a):
    """goalclient 子命令: 带 send 响应看门狗的小 action client。

    背景（11-30 no-start 定谳）: 一次性 `timeout N ros2 action send_goal` 把
    发/收/等结果捏在一起, 无法只对 send 段设超时——goal-response DDS 竞态下
    request 配对而 response 未配对, 客户端永远等不到 "Goal accepted", 卡死到
    外层 timeout（真机 11-26 172456 同签名）。看门狗:
      - send 后 send_timeout 秒无响应/被拒 → 重发（≤max_attempts; 迟到的旧
        响应即使让 BT 开跑, 重发的 goal 也会被 nav2 抢占语义接住, 无害）
      - 受理后 cmd_watchdog 秒无 /cmd_vel 活动样本（|v|>0.05, 同指纹口径）
        → 取消重发（兜底其余冷启动形态）
      - no_exec（聋）救援 ③: 受理后首个活跃 cmd 计时满 rescue_window 秒而
        GT 位移 <rescue_gt_drift → 单发重发一次 walk_mode burst（幂等;
        武装窗 accept_t+rescue_armed 内才待命）; rescued/rescue_at_s 落 json
      - 总预算 goal_timeout 秒（自首次 send 起算）
    终局打一行 R2S_GOALCLIENT {json}（status/attempts/send_lag_s/
    first_cmd_delay_s/cmd_samples）→ status_from_output 解析 + results.json 取证。
    退出码: 0=终态 124=预算耗尽/未受理；崩溃（无 json 行）上层回退 legacy CLI。
    """
    import rclpy
    from rclpy.action import ActionClient
    from nav2_msgs.action import NavigateToPose
    from geometry_msgs.msg import PoseStamped, Twist
    from std_msgs.msg import Float64MultiArray

    STATUS_MAP = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}  # GoalStatus 枚举值
    yaw = math.radians(a.yaw or 0.0)
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = float(a.x)
    goal.pose.pose.position.y = float(a.y)
    goal.pose.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.pose.orientation.w = math.cos(yaw / 2)

    info = {'status': 'NO_ACCEPT', 'attempts': 0, 'send_lag_s': None,
            'first_cmd_delay_s': None, 'cmd_samples': 0,
            'rescued': False, 'rescue_at_s': None, 'rescue_gt_drift_m': None}
    cmd = {'total': 0, 'active': 0, 'first_delay': None, 'accept_t': None,
           'first_t': None, 'gt_path0': None}
    gt = {'last_path': None}
    accepted = {'gh': None}   # 在途已受理 goal: 中断时 finally 里取消, 不留孤儿

    def on_cmd(m):
        if abs(m.linear.x) > 0.05 or abs(m.angular.z) > 0.05:   # 同指纹口径
            cmd['total'] += 1
            cmd['active'] += 1
            if cmd['first_delay'] is None and cmd['accept_t'] is not None:
                cmd['first_delay'] = time.monotonic() - cmd['accept_t']
                cmd['first_t'] = time.monotonic()   # 救援计时基准=首个活跃 cmd
                cmd['gt_path0'] = gt['last_path']   # 位移闸门基准（订阅流新鲜值）

    def on_gt(m):
        d = m.data
        if len(d) >= 10:   # [simt,x,y,z,roll,pitch,yaw,rtf,col,dist] 同 snap 口径
            gt['last_path'] = d[9]

    rclpy.init()
    node = rclpy.create_node('r2s_goalclient_%d' % os.getpid())
    node.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    node.create_subscription(Float64MultiArray, '/mujoco/ground_truth', on_gt, 10)
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')

    def cancel(gh):
        try:
            cf = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cf, timeout_sec=5.0)
        except Exception:
            pass

    def maybe_rescue():
        """no_exec（聋）救援 ③: cmd 在流而机体 GT 零位移 → 单发重发 walk_mode。
        三重门（宁缺勿错）: 首个活跃 cmd 起 ≥rescue_window、GT 位移
        <rescue_gt_drift、武装窗 accept_t+rescue_armed 内; 单发守卫。
        救活→SUCCEEDED+rescued; 救不活→照旧 TIMEOUT+rescued（聋=永久卡死,
        ④ 根因证据）。no_start 族 cmd=0 → first_t 恒空, 永不触发（结构免疫,
        非靠 0.15m 闸门）。GT 口径同 run_leg（dist=索引 9, 无蠕漂污染）。"""
        if (a.no_rescue or info['rescued'] or cmd['first_t'] is None
                or gt['last_path'] is None or cmd['gt_path0'] is None):
            return
        now = time.monotonic()
        if (now - cmd['first_t'] < GOAL_CLIENT_CFG['rescue_window']
                or now > cmd['accept_t'] + GOAL_CLIENT_CFG['rescue_armed']):
            return
        drift = gt['last_path'] - cmd['gt_path0']
        if drift >= GOAL_CLIENT_CFG['rescue_gt_drift']:
            return
        info['rescued'] = True
        info['rescue_at_s'] = round(now - cmd['accept_t'], 1)
        info['rescue_gt_drift_m'] = round(drift, 3)
        log('goalclient: cmd 在流 %.0fs 而 GT 位移仅 %.3fm < %.2fm'
            '（no_exec 聋疑似）→ 单发重发 walk_mode'
            % (now - cmd['first_t'], drift, GOAL_CLIENT_CFG['rescue_gt_drift']))
        # 非阻塞子进程自限 2.5s（控制端 1s 节流, 发 2.5s 保险）; 输出走 DEVNULL
        # 不污染 R2S_GOALCLIENT 解析流; start_new_session 独立进程组
        subprocess.Popen(
            ['timeout', '2.5', 'ros2', 'topic', 'pub', '-r', '5',
             '/walk_mode', 'std_msgs/msg/Float32', 'data: 0.0'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True)

    try:
        if not client.wait_for_server(timeout_sec=10.0):
            info['status'] = 'NO_SERVER'
            info['send_lag_s'] = None
            _emit_goalclient(info, cmd)
            return 124
        total_deadline = time.monotonic() + a.goal_timeout
        terminal = False
        while (info['attempts'] < a.max_attempts
               and time.monotonic() < total_deadline - 5):
            info['attempts'] += 1
            t_send = time.monotonic()
            fut = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, fut,
                                             timeout_sec=a.send_timeout)
            if not fut.done():
                log('goalclient: attempt %d send 响应 %.0fs 超时'
                    '（DDS goal-response 竞态）→ 重发'
                    % (info['attempts'], a.send_timeout))
                continue
            gh = fut.result()
            if not gh.accepted:
                log('goalclient: attempt %d goal 被拒 → 重发' % info['attempts'])
                continue
            accepted['gh'] = gh
            info['send_lag_s'] = round(time.monotonic() - t_send, 2)
            cmd['active'] = 0
            cmd['first_delay'] = None
            cmd['accept_t'] = time.monotonic()
            res_fut = gh.get_result_async()
            # 受理后 cmd_vel 看门狗: 超窗无活动样本 → 取消重发
            wd_end = cmd['accept_t'] + a.cmd_watchdog
            while (cmd['active'] == 0 and not res_fut.done()
                   and time.monotonic() < wd_end):
                rclpy.spin_once(node, timeout_sec=0.2)
            if cmd['active'] == 0 and not res_fut.done():
                log('goalclient: attempt %d 受理后 %.0fs 零 /cmd_vel → 取消重发'
                    % (info['attempts'], a.cmd_watchdog))
                cancel(gh)
                accepted['gh'] = None
                continue
            while not res_fut.done() and time.monotonic() < total_deadline:
                rclpy.spin_once(node, timeout_sec=0.5)
                maybe_rescue()
            if res_fut.done():
                st = int(res_fut.result().status)
                info['status'] = STATUS_MAP.get(st, 'UNKNOWN(%d)' % st)
                terminal = st in STATUS_MAP
            else:
                info['status'] = 'TIMEOUT'
                cancel(gh)
            accepted['gh'] = None   # 已终态/已取消
            break
        _emit_goalclient(info, cmd)
        return 0 if terminal else 124
    finally:
        if accepted['gh'] is not None:   # 中断路径: 撤掉在途 goal
            cancel(accepted['gh'])
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


def _emit_goalclient(info, cmd):
    info['cmd_samples'] = cmd['total']
    info['first_cmd_delay_s'] = (round(cmd['first_delay'], 2)
                                 if cmd['first_delay'] is not None else None)
    print('R2S_GOALCLIENT ' + json.dumps(info), flush=True)


def cancel_all_goals(env):
    """取消导航栈全部 goal（CancelGoal 全零 uuid+stamp = 取消所有）。

    中断清场第一步: 先让 nav2 停发令, 再停 recorder。不依赖 rclpy 节点,
    也用不上 goal id。服务不在/已 cancel 完都只记 rc, 不阻断收尾。

    请求必须是块式 YAML: ros2 CLI 的 YAML 解析器处理单行
    ``{goal_info: {goal_id: {...}, stamp: {...}}}`` 时会把 stamp 挂到 UUID
    对象上, 报 ``'UUID' object has no attribute 'stamp'``（已实测）。
    """
    req = ('goal_info:\n'
           '  goal_id:\n'
           '    uuid: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]\n'
           '  stamp:\n'
           '    sec: 0\n'
           '    nanosec: 0')
    try:
        r = subprocess.run(
            ['timeout', '10', 'ros2', 'service', 'call',
             '/navigate_to_pose/_action/cancel_goal',
             'action_msgs/srv/CancelGoal', req],
            env=env, capture_output=True, text=True, timeout=12)
        log('cancel_all_goals rc=%d' % r.returncode)
    except Exception as e:
        log('cancel_all_goals 异常: %s' % e)


def stop_recorder(rec, timeout=15):
    """幂等停 recorder: 先 SIGINT 让 rosbag2 优雅收 metadata, 超时才 kill。"""
    if rec is None or rec.poll() is not None:
        return
    rec.send_signal(signal.SIGINT)
    try:
        rec.wait(timeout=timeout)
        log('stop_recorder rc=%s' % rec.returncode)
    except subprocess.TimeoutExpired:
        log('stop_recorder TIMEOUT -> kill')
        rec.kill()
        try:
            rec.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass


def ensure_bag_metadata(bag, env):
    """recorder 崩溃退出（如长腿触发 SQLITE_BUSY）会丢 metadata.yaml，从 db3 重建。

    实测 78s ABORT 腿: recorder 抛 SqliteException(database is locked) 后 terminate，
    rec.poll() 已死 → stop_recorder 直接返回；reindex 后 77.8s/384 帧 voxel_grid 全恢复。
    """
    if not bag.is_dir() or (bag / 'metadata.yaml').is_file():
        return
    if not list(bag.glob('*.db3')):
        log('bag %s 缺 metadata 且无 db3，跳过 reindex' % bag)
        return
    try:
        r = subprocess.run(['ros2', 'bag', 'reindex', str(bag)], env=env,
                           capture_output=True, text=True, timeout=120)
        ok = (bag / 'metadata.yaml').is_file()
        log('bag reindex %s rc=%d metadata=%s' % (bag, r.returncode, ok))
        if not ok:
            log('bag reindex stderr: %s' % (r.stderr or '')[-400:])
    except Exception as e:
        log('bag reindex 异常: %s' % e)


def qos_override_path(bagroot):
    p = Path(bagroot) / 'qos_override.yaml'
    if not p.is_file():
        p.write_text(QOS_OVERRIDE_YAML)
    return p


def on_signal(signum, frame):
    """SIGINT/SIGTERM → 置位并抛 KeyboardInterrupt, 由 try/finally 统一清场。

    收尾中再按 Ctrl+C: 不再抛（否则会跳过 recorder 停止/落盘), 只记一笔。
    """
    if _STOP['flag']:
        log('再次收到信号 %d: 已在收尾, 忽略' % signum)
        return
    _STOP['flag'] = True
    raise KeyboardInterrupt


def run_leg(env, bagroot, name, x, y, yaw_deg, goal_timeout):
    yaw = math.radians(yaw_deg)
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    log('LEG %s begin (%.2f, %.2f) yaw=%.0f°' % (name, x, y, yaw_deg))
    t0 = time.time()
    gt0 = snap(env, bagroot, name + '_start')

    bag = next_bag_dir(bagroot, name)
    # 骨架先登记: 中断时 finally 把它标 INTERRUPTED, main 据此落 results.json
    # （不靠解析 goalclient 输出——SIGINT 杀掉它时不会有 R2S_GOALCLIENT 行）。
    leg = {'name': name, 'goal': {'x': x, 'y': y, 'yaw_deg': yaw_deg},
           'status': 'INTERRUPTED', 'ok': False, 'dur_s': None, 'bag': str(bag)}
    _CURRENT_LEG['leg'] = leg
    rec = None
    rec_err = None
    try:
        # recorder stderr 落文件: 长腿偶发 SqliteException(database is locked) 会崩溃退出,
        # 崩溃原因只在 stderr 里（见 ensure_bag_metadata 的 reindex 兜底）。
        rec_err = open(str(bag) + '.rec.err', 'w')
        rec = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', str(bag),
             '--qos-profile-overrides-path', str(qos_override_path(bagroot))]
            + TOPICS,
            env=env, stdout=subprocess.DEVNULL,
            stderr=rec_err,
            start_new_session=True)
        time.sleep(1)
        # walk_mode: 控制端 1s 节流, 发 2.5s 保险（防零令蠕漂）
        sh(env, ['timeout', '2.5', 'ros2', 'topic', 'pub', '-r', '5',
                 '/walk_mode', 'std_msgs/msg/Float32', 'data: 0.0'])
        goal_yaml = ('{pose: {header: {frame_id: map}, pose: {position: '
                     '{x: %s, y: %s, z: 0.0}, orientation: {x: 0.0, y: 0.0, '
                     'z: %.6f, w: %.6f}}}}' % (x, y, qz, qw))
        resfile = bagroot / ('result_%s.txt' % name)
        # goal 发送: 默认 goalclient（send 响应看门狗, 11-30 no-start 定谳修法）;
        # 客户端崩溃（无 json 终行）才回退 legacy 一次性 CLI（发/收一体无 send 段超时）。
        out, rc = None, None
        try:
            out, rc = goalclient_cmd(env, x, y, yaw_deg, goal_timeout)
            if 'R2S_GOALCLIENT' not in out:
                raise RuntimeError('goalclient 无 json 终行 (rc=%d)' % rc)
        except Exception as e:
            log('goalclient 异常(%s) → 回退 legacy send_goal CLI' % e)
            out = None
        if out is None:
            try:
                r = subprocess.run(
                    ['timeout', str(goal_timeout), 'ros2', 'action', 'send_goal',
                     '/navigate_to_pose', 'nav2_msgs/action/NavigateToPose', goal_yaml],
                    env=env, capture_output=True, text=True, timeout=goal_timeout + 15)
                out, rc = r.stdout + r.stderr, r.returncode
            except subprocess.TimeoutExpired as e:
                out, rc = (e.stdout or b''), 124
                if isinstance(out, bytes):
                    out = out.decode(errors='replace')
        resfile.write_text(out)
        dur = time.time() - t0

        status = status_from_output(out, rc)
        leg.update(status=status, ok=status == 'SUCCEEDED', dur_s=round(dur, 1))
        gc = goalclient_json(out)
        if gc:
            leg['goalclient'] = gc   # attempts/send_lag_s/first_cmd_delay_s/rescued 取证落盘
            if gc.get('rescued'):
                leg['rescued'] = True   # ③ 救援已触发（救活与否看 status）
        gt1 = snap(env, bagroot, name + '_end')
        if gt0 and gt1:
            err = math.hypot(x - gt1[1], y - gt1[2])
            leg.update(start_pos=[round(gt0[1], 3), round(gt0[2], 3)],
                       landing=[round(gt1[1], 3), round(gt1[2], 3)],
                       err_m=round(err, 2),
                       yaw_resid_deg=round(abs(yaw_err_deg(yaw, gt1[6])), 1),
                       col=gt1[8], path_m=round(gt1[9] - gt0[9], 2),
                       sim_t=round(gt1[0], 1))
            log('LEG %s %s %.1fs err=%.2fm yawresid=%.1f° col=%d path=%.2fm'
                % (name, status, dur, err, leg['yaw_resid_deg'], gt1[8],
                   leg['path_m']))
        else:
            leg['warn'] = 'GT 快照缺失(start=%s end=%s)' % (gt0 is not None, gt1 is not None)
            log('LEG %s %s %.1fs （GT 快照缺失，无指标）' % (name, status, dur))
        classify_failure_family(leg)
        _CURRENT_LEG['leg'] = None
        return leg
    finally:
        # 腿内异常/中断清场: 先 cancel 让 nav2 停发令, 再停 recorder 收 metadata。
        # 正常结束也走这条路径（cancel-all 对无在途 goal 是空操作）。
        # 注: /stand_mode 在 main 的 finally 里、本腿 recorder 已关之后才切,
        # 故 stand 过渡不进本腿 bag（v2 订正, 本轮不改 recorder 生命周期）。
        cancel_all_goals(env)
        stop_recorder(rec)
        if rec_err is not None:
            rec_err.close()
        ensure_bag_metadata(bag, env)
        if _STOP['flag']:
            leg.update(status='INTERRUPTED', ok=False,
                       dur_s=round(time.time() - t0, 1))


def stand_down(env):
    log('standing down (stand_mode 3s)')
    sh(env, ['timeout', '3', 'ros2', 'topic', 'pub', '-r', '5',
             '/stand_mode', 'std_msgs/msg/Float32', 'data: 0.0'])


# ---------- boot（--boot 模式: 自己起栈） ----------

def ensure_xvfb():
    r = subprocess.run(['pgrep', '-x', 'Xvfb'], capture_output=True, text=True)
    if r.returncode == 0:
        log('Xvfb 已在跑 pid=%s（沿用 :99 惯例）' % r.stdout.split())
        return None
    p = subprocess.Popen(['Xvfb', ':99', '-screen', '0', '1280x1024x24', '-ac'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
    log('Xvfb :99 已启动 pid=%d' % p.pid)
    time.sleep(2)
    return p.pid


def boot_stack(ws, session, domain, logpath):
    env = dict(os.environ, SESSION_NAME=session, ROS_DOMAIN_ID=str(domain),
               DISPLAY=':99', CAPTURE='0')
    ensure_xvfb()
    launcher = Path(ws) / 'scripts' / 'run_mujoco_nav_real.sh'
    fh = open(logpath, 'a')
    p = subprocess.Popen(['bash', str(launcher)], env=env, cwd=ws,
                         stdout=fh, stderr=subprocess.STDOUT,
                         start_new_session=True)
    log('launcher 已起 pid=%d session=%s 域=%d (pane: tmux attach -t %s)'
        % (p.pid, session, domain, session))
    return p


def kill_session(session):
    r = subprocess.run(['tmux', 'has-session', '-t', '=' + session],
                       capture_output=True)
    if r.returncode != 0:
        log('tmux session %s 不存在，跳过 kill' % session)
        return
    subprocess.run(['tmux', 'kill-session', '-t', '=' + session])
    log('tmux session %s 已收摊（收尾纪律: kill 前证据已落盘）' % session)


# ---------- 汇总 ----------

def print_table(legs):
    print('\n%-4s %-14s %-9s %6s %6s %7s %4s %7s' %
          ('leg', 'goal', 'status', 'dur', 'err', 'yawresid', 'col', 'path'))
    for l in legs:
        g = l.get('goal') or {}   # BOOTFAIL 腿无 goal（12-01 表格 KeyError 崩溃教训）
        print('%-4s (%5.2f,%5.2f) %-9s %5.1fs %5.2fm %6.1f° %4d %6.2fm' %
              (l['name'], g.get('x', float('nan')), g.get('y', float('nan')),
               l['status'], l.get('dur_s', 0),
               l.get('err_m', float('nan')), l.get('yaw_resid_deg', float('nan')),
               l.get('col', -1), l.get('path_m', float('nan'))))


def write_results(path, meta, pf, legs, verdict=None):
    ok_n = sum(1 for l in legs if l.get('ok'))
    doc = dict(meta, preflight=pf, legs=legs,
               summary={'total': len(legs), 'ok': ok_n,
                        'col_max': max([l.get('col', 0) for l in legs] or [0])})
    if verdict is not None:
        doc['verdict'] = verdict
    path.write_text(json.dumps(doc, ensure_ascii=False, indent=1))
    return doc


# ---------- repeat（同点独立试次 + verdict） ----------

START_DEV_GATE = 0.3      # 起点偏差 ≤0.3m 免走回（走回本身也有落点误差）
START_YAW_GATE = 15.0     # 起点朝向偏差 ≤15° 免走回


def resolve_start(env, bagroot, start_arg):
    """试次起点 → ((x,y,yaw_deg), src)。None=自动采集当前 GT 一次。"""
    if start_arg:
        return tuple(start_arg), 'arg'
    gt = snap(env, bagroot, 'chain_start')
    if not gt:
        sys.exit('[FATAL] --start 未指定且 GT 自动采集失败（栈没起或域不对）')
    yaw_deg = round(math.degrees(gt[6]), 1)
    log('起点(自动采集 GT): (%.2f, %.2f) yaw=%.1f°' % (gt[1], gt[2], yaw_deg))
    return (round(gt[1], 3), round(gt[2], 3), yaw_deg), 'gt_auto'


def ensure_at_start(env, bagroot, start_pose, tag, goal_timeout):
    """试次前确保站在起点附近；偏差超 gate 走回（走回失败不阻断试次）。"""
    gt = snap(env, bagroot, tag + '_probe')
    if gt:
        dev = math.hypot(start_pose[0] - gt[1], start_pose[1] - gt[2])
        dyaw = abs(wrap_deg(start_pose[2] - math.degrees(gt[6])))
        if dev <= START_DEV_GATE and dyaw <= START_YAW_GATE:
            return None   # 已在起点, 直接跑
        log('  距起点 %.2fm/%.0f° 超出 gate(%.1fm/%.0f°), 走回...'
            % (dev, dyaw, START_DEV_GATE, START_YAW_GATE))
    else:
        log('  GT 探针缺失, 保守走回起点...')
    pos = run_leg(env, bagroot, tag + '_pos', *start_pose, goal_timeout)
    return pos   # None/失败腿都由调用方记 start_dev 缺失, 不阻断试次


def run_repeat_fresh(env, bagroot, spec, goal_timeout, repeat, fctx):
    """--fresh: 每试次重启栈 → spawn 即起点, 试次间零耦合。
    走回模式的教训（11-30 smoke）: 试次1 后定位劣化（costmap out of bounds）
    会污染试次2+, fresh 模式每试次全新 fastlio/ICP/成本图, A/B 隔离更干净。"""
    name, x, y, yaw = spec
    legs, ref_start, boot_fails = [], None, 0
    for i in range(1, repeat + 1):
        tname = name if i == 1 else '%s_r%d' % (name, i)
        if i > 1:
            capture_panes_final(fctx['session'])   # 上试次收摊前补 boot 头证据
            kill_session(fctx['session'])   # 上试次收摊（launcher 拒绝同名 session）
        boot_stack(fctx['ws'], fctx['session'], int(env['ROS_DOMAIN_ID']),
                   fctx['logpath'])
        pf_pass, pf = preflight(env, fctx['max_load'], boot_wait=True,
                                session=fctx['session'],
                                logdir=bagroot / 'logs' / tname)
        if not pf_pass:
            log('  试次 %s BOOTFAIL: %s' % (tname, pf.get('reason')))
            legs.append({'name': tname, 'status': 'BOOTFAIL', 'ok': False,
                         'preflight': pf})
            boot_fails += 1
            capture_panes_final(fctx['session'])   # BOOTFAIL 早期崩溃现场就在头几秒
            kill_session(fctx['session'])
            continue
        leg = run_leg(env, bagroot, tname, x, y, yaw, goal_timeout)
        if leg.get('start_pos'):
            if ref_start is None:
                ref_start = leg['start_pos']
                leg['start_dev_m'] = 0.0   # 试次 1 即参考, 计 0 使 missing 只数真 GT 缺失
            else:
                leg['start_dev_m'] = round(math.hypot(
                    ref_start[0] - leg['start_pos'][0],
                    ref_start[1] - leg['start_pos'][1]), 2)
        legs.append(leg)
    capture_panes_final(fctx['session'])   # 末试次收摊前补 boot 头证据
    kill_session(fctx['session'])   # 末试次收摊（bootfail 路径已收, 幂等）
    trials = [l for l in legs if not l['name'].endswith('_pos')]
    ok_n = sum(1 for l in trials if l.get('ok'))
    timeout_n = sum(1 for l in trials if 'TIMEOUT' in l.get('status', ''))
    no_start_n = sum(1 for l in trials if l.get('no_start'))
    no_exec_n = sum(1 for l in trials if l.get('no_exec'))
    rescued_n = sum(1 for l in trials if l.get('rescued'))
    devs = [l['start_dev_m'] for l in trials if 'start_dev_m' in l]
    dev_missing = len(trials) - len(devs)
    dev_max = round(max(devs), 2) if devs else None
    verdict = {'leg': name, 'mode': 'fresh', 'start': None, 'start_src': 'spawn',
               'n': repeat, 'ok': ok_n, 'timeout': timeout_n,
               'no_start': no_start_n, 'no_exec': no_exec_n,
               'rescued': rescued_n,
               'arrival_rate': round(ok_n / repeat, 2), 'boot_fails': boot_fails,
               'start_dev_max_m': dev_max, 'start_dev_missing': dev_missing,
               'pos_legs': 0}
    log('VERDICT %s(fresh): %d/%d arrived (timeout %d bootfail %d no_start %d '
        'no_exec %d rescued %d) start_dev≤%s%s'
        % (name, ok_n, repeat, timeout_n, boot_fails, no_start_n, no_exec_n,
           rescued_n,
           ('%.2fm' % dev_max) if dev_max is not None else 'N/A',
           (' (GT缺失%d)' % dev_missing) if dev_missing else ''))
    return legs, verdict


def run_repeat(env, bagroot, spec, goal_timeout, repeat, start):
    """单腿 spec × repeat 独立试次 → (legs, verdict)。腿间走回起点。"""
    name, x, y, yaw = spec
    start_pose, start_src = resolve_start(env, bagroot, start)
    legs, pos_legs = [], []
    for i in range(1, repeat + 1):
        tname = name if i == 1 else '%s_r%d' % (name, i)
        pos = ensure_at_start(env, bagroot, start_pose, tname, goal_timeout)
        if pos is not None:
            pos_legs.append(pos)
            legs.append(pos)
        leg = run_leg(env, bagroot, tname, x, y, yaw, goal_timeout)
        if leg.get('start_pos'):
            dev = math.hypot(start_pose[0] - leg['start_pos'][0],
                             start_pose[1] - leg['start_pos'][1])
            leg['start_dev_m'] = round(dev, 2)
        legs.append(leg)
    trials = [l for l in legs if not l['name'].endswith('_pos')]
    ok_n = sum(1 for l in trials if l.get('ok'))
    timeout_n = sum(1 for l in trials if 'TIMEOUT' in l.get('status', ''))
    no_start_n = sum(1 for l in trials if l.get('no_start'))
    no_exec_n = sum(1 for l in trials if l.get('no_exec'))
    rescued_n = sum(1 for l in trials if l.get('rescued'))
    devs = [l['start_dev_m'] for l in trials if 'start_dev_m' in l]
    dev_missing = len(trials) - len(devs)
    dev_max = round(max(devs), 2) if devs else None
    verdict = {'leg': name, 'mode': 'walkback', 'start': list(start_pose),
               'start_src': start_src,
               'n': repeat, 'ok': ok_n, 'timeout': timeout_n,
               'no_start': no_start_n, 'no_exec': no_exec_n,
               'rescued': rescued_n,
               'arrival_rate': round(ok_n / repeat, 2),
               'start_dev_max_m': dev_max, 'start_dev_missing': dev_missing,
               'pos_legs': len(pos_legs)}
    log('VERDICT %s: %d/%d arrived (timeout %d no_start %d no_exec %d '
        'rescued %d) start_dev≤%s%s pos_legs=%d'
        % (name, ok_n, repeat, timeout_n, no_start_n, no_exec_n, rescued_n,
           ('%.2fm' % dev_max) if dev_max is not None else 'N/A',
           (' (GT缺失%d)' % dev_missing) if dev_missing else '',
           len(pos_legs)))
    return legs, verdict


# ---------- main ----------

def main():
    ap = argparse.ArgumentParser(
        description='real2sim 链式导航跑（人/agent 双用）',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='示例:\n'
               '  人:  python3 r2s_chain.py preflight && python3 r2s_chain.py pass2\n'
               '  人:  python3 r2s_chain.py leg A --x -3.22 --y 3.24 --yaw 180\n'
               '  人:  python3 r2s_chain.py leg A --x -3.22 --y 3.24 --yaw 180 --repeat 8\n'
               '  人:  python3 r2s_chain.py leg A --x -3.22 --y 3.24 --yaw 180 --repeat 8 --fresh --boot\n'
               '  人:  python3 r2s_chain.py goalclient --x -3.22 --y 3.24 --yaw 180\n'
               '  agent: python3 r2s_chain.py pass2 --boot --kill-session --json /tmp/o.json\n'
               '退出码: 0=全绿 2=preflight 拒跑 3=有腿失败')
    ap.add_argument('cmd', choices=['preflight', 'leg', 'pass1', 'pass2', 'goals',
                                    'goalclient'])
    ap.add_argument('operand', nargs='?', help='leg 模式: 腿名; goals 模式: JSON 数组')
    ap.add_argument('--x', type=float, help='leg 模式: 目标 x')
    ap.add_argument('--y', type=float, help='leg 模式: 目标 y')
    ap.add_argument('--yaw', type=float, default=0.0, help='leg/goals: 朝向角(度, 默认 0)')
    ap.add_argument('--ws', default=DEFAULT_WS, help='工作区根（含 navigation/install）')
    ap.add_argument('--domain', type=int, default=None, help='ROS_DOMAIN_ID（必填或 env 已设）')
    ap.add_argument('--bagroot', default=None, help='录包根目录（默认 /home/robot/bags/r2s_<cmd>）')
    ap.add_argument('--json', default=None, help='results.json 输出路径（默认 <bagroot>/results.json）')
    ap.add_argument('--session', default=None, help='--boot: tmux session 名(默认 $SESSION_NAME 或 f1_sim_nav_real)')
    ap.add_argument('--boot', action='store_true', help='自己起 launcher 栈（默认要求栈已在）')
    ap.add_argument('--kill-session', action='store_true', help='跑完收摊 tmux session（--boot 才有意义）')
    ap.add_argument('--max-load', type=float, default=MAX_LOAD)
    ap.add_argument('--goal-timeout', type=float, default=GOAL_TIMEOUT)
    ap.add_argument('--send-timeout', type=float,
                    default=GOAL_CLIENT_CFG['send_timeout'],
                    help='goalclient: send 响应超时(秒, 无 Goal accepted 即重发)')
    ap.add_argument('--cmd-watchdog', type=float,
                    default=GOAL_CLIENT_CFG['cmd_watchdog'],
                    help='goalclient: 受理后无 /cmd_vel 活动超时(秒, 取消重发)')
    ap.add_argument('--max-attempts', type=int,
                    default=GOAL_CLIENT_CFG['max_attempts'],
                    help='goalclient: 最大发送尝试次数')
    ap.add_argument('--no-rescue', action='store_true',
                    help='关闭 no_exec 聋救援（重发 walk_mode）; ④ 攒原生态样本用')
    ap.add_argument('--repeat', type=int, default=1,
                    help='单腿 spec 独立试次次数（腿间自动走回起点）')
    ap.add_argument('--start', type=float, nargs=3, metavar=('X', 'Y', 'YAW'),
                    default=None,
                    help='试次起点(度)（默认自动采集当前 GT; 走回该点用 run_leg）')
    ap.add_argument('--fresh', action='store_true',
                    help='每试次重启栈（需 --boot）: spawn 即起点, 试次间零耦合')
    ap.add_argument('--log', default=DEFAULT_LOG)
    a = ap.parse_args()
    # session 解析: CLI > env(navsim env 隔离契约) > 人手默认; 仅 --boot 真正消费
    a.session = a.session or os.environ.get('SESSION_NAME') or DEFAULT_SESSION

    global _LOGFH
    _LOGFH = open(a.log, 'a', buffering=1)
    # SIGINT/SIGTERM 统一走 on_signal: 抛 KeyboardInterrupt, 由 try/finally 清场
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    GOAL_CLIENT_CFG.update(send_timeout=a.send_timeout,
                           cmd_watchdog=a.cmd_watchdog,
                           max_attempts=max(a.max_attempts, 1),
                           no_rescue=a.no_rescue)

    # 域纪律: 未设置拒跑（防占人类域 0）
    domain = a.domain if a.domain is not None else (
        int(os.environ['ROS_DOMAIN_ID']) if 'ROS_DOMAIN_ID' in os.environ else None)
    if domain is None:
        sys.exit('[FATAL] ROS_DOMAIN_ID 未设置 —— 拒跑（防占人类域 0）。\n'
                 '  手动: export ROS_DOMAIN_ID=44 或加 --domain 44')
    if domain == 0:
        log('⚠️  --domain 0 显式指定：这是人类默认域，AI 永不占（人自担）')

    if a.cmd == 'goalclient':
        if a.x is None or a.y is None:
            sys.exit('[FATAL] goalclient 需 --x --y（--yaw 可选）')
        os.environ['ROS_DOMAIN_ID'] = str(domain)
        try:
            sys.exit(goalclient_main(a))
        except KeyboardInterrupt:   # 中断: goalclient_main finally 已撤在途 goal
            log('goalclient 中断 → 退出')
            sys.exit(130)
    if a.fresh and not a.boot:
        sys.exit('[FATAL] --fresh 需要 --boot（逐试次重启栈没有 boot 权限无从谈起）')
    if a.fresh and a.start:
        sys.exit('[FATAL] --fresh 与 --start 互斥：fresh 模式起点=spawn（init_pos）')
    if a.repeat < 1:
        sys.exit('[FATAL] --repeat 必须 ≥1')

    env = build_env(a.ws)
    env['ROS_DOMAIN_ID'] = str(domain)
    log('=== r2s_chain %s 域=%d ws=%s log=%s ===' % (a.cmd, domain, a.ws, a.log))

    bagroot = Path(a.bagroot or (DEFAULT_BAG_BASE + '/r2s_' + a.cmd))
    bagroot.mkdir(parents=True, exist_ok=True)

    proc = None
    pf_pass, pf = True, {'skipped': 'fresh 模式 preflight 逐试次做'}
    if a.fresh:
        pass                       # 每试次自己 boot+preflight（run_repeat_fresh）
    elif a.boot:
        proc = boot_stack(a.ws, a.session, domain, a.log)
        pf_pass, pf = preflight(env, a.max_load, boot_wait=True,
                                need_nav2=(a.cmd != 'preflight'),
                                session=a.session,
                                logdir=bagroot / 'logs' / 'stack')
    else:
        pf_pass, pf = preflight(env, a.max_load,
                                need_nav2=(a.cmd != 'preflight'),
                                session=a.session,
                                logdir=bagroot / 'logs' / 'stack')

    if not pf_pass:
        log('PREFLIGHT FAIL: %s' % pf.get('reason'))
        if a.json:
            write_results(Path(a.json), {'cmd': a.cmd, 'domain': domain},
                          pf, [])
        if proc is not None:
            log('boot 后体检不过: tmux session %s 保留（pane 证据勿焚, 排查后手动收摊）' % a.session)
        sys.exit(2)
    if not a.fresh:
        log('PREFLIGHT PASS: %s' % pf)

    if a.cmd == 'preflight':
        sys.exit(0)

    if a.cmd == 'leg':
        if a.operand is None or a.x is None or a.y is None:
            sys.exit('[FATAL] leg 模式需 腿名 --x --y（--yaw 可选），如: leg A --x -3.22 --y 3.24')
        legs_spec = [(a.operand, a.x, a.y, a.yaw)]
    elif a.cmd == 'pass1':
        legs_spec = PASS1
    elif a.cmd == 'pass2':
        legs_spec = PASS2
    else:
        try:
            arr = json.loads(a.operand or '')
            legs_spec = [(d['name'], float(d['x']), float(d['y']),
                          float(d.get('yaw_deg', 0))) for d in arr]
        except Exception as e:
            sys.exit('[FATAL] goals JSON 解析失败: %s' % e)
    log('计划 %d 腿: %s' % (len(legs_spec), [s[0] for s in legs_spec]))

    legs, verdict = [], None
    interrupted = False
    try:
        if a.fresh:
            if len(legs_spec) > 1:
                sys.exit('[FATAL] --fresh 只支持单腿 spec（leg 单腿 / goals 单元素数组）')
            legs, verdict = run_repeat_fresh(
                env, bagroot, legs_spec[0], a.goal_timeout, max(a.repeat, 1),
                {'ws': a.ws, 'session': a.session, 'logpath': a.log,
                 'max_load': a.max_load})
        elif a.repeat > 1 or a.start:
            if len(legs_spec) > 1:
                sys.exit('[FATAL] --repeat/--start 只支持单腿 spec（leg 单腿 / goals 单元素数组）')
            legs, verdict = run_repeat(env, bagroot, legs_spec[0], a.goal_timeout,
                                       max(a.repeat, 1), a.start)
        else:
            for (name, x, y, yaw) in legs_spec:   # 链式: 腿间仅快照 ~6s, 零长空闲
                legs.append(run_leg(env, bagroot, name, x, y, yaw, a.goal_timeout))
    except KeyboardInterrupt:
        # run_leg 的 finally 已 cancel+停 recorder; 这里补收尾与在途腿落盘
        interrupted = True
        log('收到中断: 在途腿标 INTERRUPTED, 收尾 cancel_all_goals → stand_down')
        pending = _CURRENT_LEG.get('leg')
        if pending is not None:
            legs.append(pending)   # repeat/fresh 的已完成腿在其局部列表, 中断即失（已知）
    finally:
        _CURRENT_LEG['leg'] = None
        cancel_all_goals(env)   # 幂等; 兜 preflight/收尾阶段收到的信号
        stand_down(env)

    snap(env, bagroot, 'final')
    out_json = Path(a.json) if a.json else bagroot / 'results.json'
    write_results(out_json, {'cmd': a.cmd, 'domain': domain,
                             'session': a.session if a.boot else None,
                             'bagroot': str(bagroot),
                             'interrupted': interrupted,
                             'pane_logs': str(bagroot / 'logs')
                             if (bagroot / 'logs').is_dir() else None},
                  pf, legs, verdict)
    log('results → %s' % out_json)   # 取证先落盘再印表（表格崩不吞结果）
    print_table(legs)
    if a.boot and a.kill_session:
        capture_panes_final(a.session)   # 收摊前补 boot 头证据（--boot 才自有 session）
        kill_session(a.session)
    if interrupted:
        sys.exit(130)
    ok_n = sum(1 for l in legs if l.get('ok'))
    sys.exit(0 if ok_n == len(legs) else 3)


if __name__ == '__main__':
    main()
