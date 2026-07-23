#!/usr/bin/env python3
r"""
PC端 DDS拥堵诊断监控器 v4
用法: python dds_monitor_pc.py [duration_seconds]

v4 新增:
  - 快捷命令: 输入 nav / cam / fox / aruco / kill / station
  - 一键SSH启动对应ROS包，一键全杀
  - 每采样独立抓 ROS 节点列表
  - 事件标记与采样数据对齐

通过SSH采集板卡数据，板卡掉线不崩。
输出: 桌面\dds_monitor_logs\时间戳\
"""

import subprocess, time, os, sys, json, signal, threading
from datetime import datetime

# ── 配置 ──
BOARD_IP = os.environ.get("RDKX5_BOARD_IP", "192.168.100.1")
SSH_USER = "wheeltec"
SSH_PASS = os.environ.get("RDKX5_SSH_PASSWORD")
if not SSH_PASS:
    raise SystemExit("Set RDKX5_SSH_PASSWORD before starting this monitor")
DURATION = int(sys.argv[1]) if len(sys.argv) > 1 else 600
INTERVAL = 3

OUT_DIR = os.path.join(os.path.expanduser("~"), "Desktop", "dds_monitor_logs")
TS = datetime.now().strftime("%Y%m%d_%H%M%S")
BASE = os.path.join(OUT_DIR, TS)
os.makedirs(BASE, exist_ok=True)

# ── SSH Askpass ──
ASKPASS_FILE = os.path.join(BASE, "_askpass.ps1")
with open(ASKPASS_FILE, "w") as f:
    f.write(f'Write-Output "{SSH_PASS}"')
SSH_ENV = os.environ.copy()
SSH_ENV["SSH_ASKPASS"] = f"powershell.exe -NoProfile -NonInteractive -File {ASKPASS_FILE}"
SSH_ENV["SSH_ASKPASS_REQUIRE"] = "force"
SSH_ENV["DISPLAY"] = ""

# ── ROS2 前缀 ──
ROS_PREFIX = ". /opt/ros/humble/setup.bash 2>/dev/null; . /home/wheeltec/wheeltec_ros2/install/setup.bash 2>/dev/null; "

# ── 快捷启动命令 ──
LAUNCH_CMDS = {
    "nav":     ROS_PREFIX + "nohup ros2 launch wheeltec_nav2 wheeltec_nav2_only.launch.py > /tmp/nav.log 2>&1 &",
    "cam":     ROS_PREFIX + "nohup ros2 launch turn_on_wheeltec_robot wheeltec_camera.launch.py > /tmp/cam.log 2>&1 &",
    "fox":     ROS_PREFIX + "nohup ros2 run foxglove_bridge foxglove_bridge > /tmp/fox.log 2>&1 &",
    "aruco":   ROS_PREFIX + "nohup ros2 launch aruco_ros single.launch.py marker_size:=0.1 marker_id:=582 > /tmp/aruco.log 2>&1 &",
    "station": ROS_PREFIX + "cd /home/wheeltec/wheeltec_ros2/src/simple_follower_ros2/simple_follower_ros2 && nohup python3 station_demo.py > /tmp/station.log 2>&1 &",
}
KILL_CMD = "pkill -2 -f ros2; pkill -2 -f station_demo; sleep 1; pkill -9 -f ros2"

# ── 快捷命令帮助 ──
QUICK_HELP = {
    "nav":     "启动 NAV2",
    "cam":     "启动 相机",
    "fox":     "启动 Foxglove桥接",
    "aruco":   "启动 ArUco检测",
    "station": "启动 精停程序",
    "kill":    "全杀 ROS 进程 (pkill -2 -f ros2)",
    "help":    "显示帮助",
}

ssh_errors = 0
MAX_ERRS = 10
running = True
events = []

def cleanup():
    try: os.remove(ASKPASS_FILE)
    except: pass

def sig_handler(sig, frame):
    global running
    running = False

signal.signal(signal.SIGINT, sig_handler)
signal.signal(signal.SIGTERM, sig_handler)

def ssh_one(cmd, timeout=7):
    try:
        p = subprocess.Popen(
            ["ssh", "-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=5",
             f"{SSH_USER}@{BOARD_IP}", cmd],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            env=SSH_ENV, text=True
        )
        out, err = p.communicate(timeout=timeout)
        if p.returncode == 0:
            return out.strip(), True
        else:
            return err.strip()[:200], False
    except subprocess.TimeoutExpired:
        p.kill()
        return "(timeout)", False
    except Exception as e:
        return str(e)[:200], False

def ssh_multi(cmds, timeout=12):
    parts = []
    for c in cmds:
        if "2>" in c:
            parts.append(c)
        else:
            parts.append(f"{c} 2>&1")
    script = "; ".join(parts)
    return ssh_one(script, timeout)

def ssh_nohup(cmd_key):
    """SSH启动一个后台ROS进程"""
    cmd = LAUNCH_CMDS.get(cmd_key)
    if not cmd:
        return False
    out, ok = ssh_one(cmd, timeout=10)
    ts = datetime.now().strftime("%H:%M:%S")
    status = "OK" if ok else "FAIL"
    events.append({"time": ts, "event": f"[LAUNCH] {cmd_key} -> {status}"})
    with open(os.path.join(BASE, "events.txt"), "a", encoding="utf-8") as f:
        f.write(f"[{ts}] [LAUNCH] {cmd_key} -> {status}\n")
    print(f"\n  [已启动] {ts} — {QUICK_HELP.get(cmd_key, cmd_key)} ({status})")
    return ok

def ssh_kill():
    """SSH全杀ROS进程"""
    out, ok = ssh_one(KILL_CMD, timeout=10)
    ts = datetime.now().strftime("%H:%M:%S")
    events.append({"time": ts, "event": "[KILL] all ros2 processes"})
    with open(os.path.join(BASE, "events.txt"), "a", encoding="utf-8") as f:
        f.write(f"[{ts}] [KILL] pkill -2/-9 -f ros2\n")
    print(f"\n  [已杀进程] {ts} — 全部 ROS 进程已终止")
    return ok

# ── 指标采集 ──
def cpu_sample():
    out, ok = ssh_multi([
        "top -bn1 | head -5",
        "free -h | head -2",
        "cat /proc/loadavg"
    ], 8)
    return ["cpu_mem", ok, out]

def nodes_sample():
    out, ok = ssh_one(ROS_PREFIX + "ros2 node list 2>/dev/null", 8)
    return ["nodes", ok, out]

def topics_sample():
    out, ok = ssh_one(ROS_PREFIX + "ros2 topic list 2>/dev/null", 8)
    return ["topics", ok, out]

def net_sample():
    out, ok = ssh_multi([
        "cat /proc/net/dev",
        "cat /proc/net/snmp | grep -iE 'udp'",
        "cat /proc/net/wireless 2>/dev/null || iwconfig wlan0 2>/dev/null | grep -E 'Signal|Quality|Bit'",
        "ss -s 2>/dev/null"
    ], 6)
    return ["network", ok, out]

def irq_sample():
    out, ok = ssh_one(
        "cat /proc/interrupts | head -2; "
        "cat /proc/interrupts | grep -iE 'xhci|aic|mmc|sdio|wlan|eth0'",
        5
    )
    return ["interrupts", ok, out]

def dds_sample():
    out, ok = ssh_one(
        "ss -tulnp 2>/dev/null | grep -E '7400|7410|7600|7411|7412' | wc -l; "
        "ss -tulnp 2>/dev/null | grep -E '7400|7410|7600' | head -10",
        5
    )
    return ["dds_ports", ok, out]

def log_sample():
    out, ok = ssh_one(
        "tail -30 /home/wheeltec/.ros/log/component_container_isolated_*.log 2>/dev/null | "
        "grep -iE 'error|warn|fail|replan|abort|collis|recovery' | tail -5; "
        "echo '---'; "
        "tail -3 /home/wheeltec/.ros/log/foxglove_bridge_*.log 2>/dev/null",
        6
    )
    return ["logs", ok, out]

def topic_hz_sample():
    cmd = (
        ROS_PREFIX
        + "timeout 4 ros2 topic hz /scan 2>/dev/null | tail -2; "
        + "echo '---scan---'; "
        + "timeout 4 ros2 topic hz /camera/color/image_raw 2>/dev/null | tail -2"
    )
    out, ok = ssh_one(cmd, 10)
    return ["topic_hz", ok, out]

METRICS = [cpu_sample, nodes_sample, topics_sample, net_sample, irq_sample, dds_sample, log_sample, topic_hz_sample]

# ── 事件输入线程 ──
def event_input():
    global running
    while running:
        try:
            sys.stdout.write("\r  >>> ")
            sys.stdout.flush()
            line = input().strip()
            ts = datetime.now().strftime("%H:%M:%S")

            # 快捷命令
            if line in LAUNCH_CMDS:
                ssh_nohup(line)
                continue
            elif line == "kill":
                ssh_kill()
                continue
            elif line == "help":
                print("\n  快捷命令:")
                for k, v in QUICK_HELP.items():
                    print(f"    {k:10s} — {v}")
                print()
                continue
            # 空输入跳过
            if not line:
                continue
            # 自定义事件标记
            events.append({"time": ts, "event": line})
            with open(os.path.join(BASE, "events.txt"), "a", encoding="utf-8") as f:
                f.write(f"[{ts}] {line}\n")
            print(f"  [已标记] {ts} — {line}")
        except (EOFError, KeyboardInterrupt):
            running = False
            break
        except Exception:
            time.sleep(0.5)
            continue

# ── 主程序 ──
print(f"{'='*60}")
print(f" AGV DDS 拥堵诊断监控器 v4 (PC端)")
print(f" 目标: {SSH_USER}@{BOARD_IP}  时长: {DURATION}s  间隔: {INTERVAL}s")
print(f" 输出: {BASE}")
print(f"{'='*60}")
print()
print(" 快捷命令:")
for k, v in QUICK_HELP.items():
    print(f"   {k:10s} — {v}")
print()
print(" 调试方法:")
print("   1. 按 Enter 开始监控")
print("   2. 在 >>> 提示符输入快捷命令启动/杀进程")
print("   3. 或输入任意文字作为事件标记")
print("   4. Ctrl+C 或到时自动结束")
print(f"{'='*60}")
print()
print("按 Enter 开始...")

try:
    input()
except (EOFError, KeyboardInterrupt):
    cleanup(); print("\n已取消"); sys.exit(0)

event_thread = threading.Thread(target=event_input, daemon=True)
event_thread.start()

print("[monitor] 开始采集...\n")

n = 0; start = time.time()
json_file = os.path.join(BASE, "samples.jsonl")

while time.time() - start < DURATION and running and ssh_errors < MAX_ERRS:
    n += 1
    row = {"sample": n, "time": datetime.now().strftime("%H:%M:%S")}

    # 携带本次采样前积累的事件
    if events:
        row["events_since_last"] = [{"time": e["time"], "event": e["event"]} for e in events.copy()]
        events.clear()
    else:
        row["events_since_last"] = []

    sample_failed = 0
    for metric_fn in METRICS:
        name, ok, data = metric_fn()
        status = "OK" if ok else "ERR"
        row[name] = {"status": status, "data": data}
        if not ok:
            sample_failed += 1

    # 只有整轮采样全失败才算一次连续离线
    if sample_failed >= len(METRICS):
        ssh_errors += 1
    elif sample_failed > 0:
        pass  # 部分失败不累计，板卡还在但可能卡顿
    else:
        ssh_errors = 0

    # 摘要
    cpu_data = row.get("cpu_mem", {}).get("data", "")
    idle = "?"
    for line in cpu_data.split("\n"):
        if "%Cpu" in line:
            for part in line.split(","):
                if "id" in part:
                    idle = part.strip()
                    break
            break

    node_ok = row.get("nodes", {}).get("status", "ERR")
    node_data = row.get("nodes", {}).get("data", "")
    if node_data and node_data != "(timeout)":
        node_count = len([l for l in node_data.split("\n") if l.strip()])
    else:
        node_count = 0

    evt = row.get("events_since_last", [])
    evt_str = ""
    if evt:
        evt_str = "  EVENT: " + " | ".join(e["event"] for e in evt)

    print(f"  [{n:3d}] {row['time']}  idle={idle:6s}  nodes={node_count:3d}  err={ssh_errors}  {evt_str}")

    with open(json_file, "a", encoding="utf-8") as f:
        try:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")
        except:
            f.write(json.dumps({"sample": n, "error": "json_serialize_failed"}) + "\n")

    time.sleep(INTERVAL)

# ── 收尾 ──
running = False
cleanup()
print(f"\n\n{'='*60}")
if ssh_errors >= MAX_ERRS:
    print(f" 板卡连续离线超限 ({MAX_ERRS}次)")
else:
    print(f" 监控完成。{n} 次采样")

with open(os.path.join(BASE, "summary.txt"), "w", encoding="utf-8") as f:
    f.write(f"监控时间: {TS}\n")
    f.write(f"采样次数: {n}\n")
    f.write(f"SSH错误: {ssh_errors}\n")
    f.write(f"间隔: {INTERVAL}s  总时长: {DURATION}s\n\n")
    f.write("事件日志:\n")
    try:
        with open(os.path.join(BASE, "events.txt"), "r") as ef:
            f.write(ef.read())
    except:
        f.write("(无事件)\n")

print(f" 数据目录: {BASE}")
for fn in sorted(os.listdir(BASE)):
    if fn.startswith("_"): continue
    sz = os.path.getsize(os.path.join(BASE, fn))
    print(f"   {fn}  ({sz} bytes)")
print(f"{'='*60}")
