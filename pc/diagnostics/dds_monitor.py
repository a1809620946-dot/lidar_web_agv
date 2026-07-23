#!/usr/bin/env python3
"""
AGV DDS拥堵诊断监控器
用法: python3 /home/wheeltec/dds_monitor.py [duration_seconds]
默认跑300秒，Ctrl+C提前退出。
输出目录: /home/wheeltec/dds_monitor_logs/
"""

import subprocess, time, os, sys, signal, threading
from datetime import datetime

DURATION = int(sys.argv[1]) if len(sys.argv) > 1 else 300
OUT_DIR = "/home/wheeltec/dds_monitor_logs"
INTERVAL = 2  # 采样间隔(秒)
SUDO_PASSWORD = os.environ.get("RDKX5_SUDO_PASSWORD")
SUDO_ARGS = ["sudo", "-S"] if SUDO_PASSWORD else ["sudo", "-n"]

os.makedirs(OUT_DIR, exist_ok=True)
ts = datetime.now().strftime("%Y%m%d_%H%M%S")
os.makedirs(f"{OUT_DIR}/{ts}", exist_ok=True)
BASE = f"{OUT_DIR}/{ts}"

print(f"[monitor] 输出目录: {BASE}")
print(f"[monitor] 监控时长: {DURATION}s, 采样间隔: {INTERVAL}s")
print(f"[monitor] 现在启动你的ROS包，监控已开始...")

running = True
tcpdump_proc = None

def run(cmd):
    try:
        return subprocess.check_output(cmd, shell=True, stderr=subprocess.DEVNULL, timeout=5).decode(errors="ignore")
    except:
        return ""

# ── tcpdump: 抓wlan0所有UDP包 ──
tcpdump_log = f"{BASE}/tcpdump_udp.pcap"
try:
    tcpdump_proc = subprocess.Popen(
        SUDO_ARGS + ["tcpdump", "-i", "wlan0", "-w", tcpdump_log,
         "-W", "5", "-C", "50", "-Z", "wheeltec", "udp"],
        stdin=subprocess.PIPE if SUDO_PASSWORD else subprocess.DEVNULL,
        stderr=subprocess.DEVNULL
    )
    if SUDO_PASSWORD:
        tcpdump_proc.stdin.write((SUDO_PASSWORD + "\n").encode())
        tcpdump_proc.stdin.flush()
    print(f"[monitor] tcpdump PID={tcpdump_proc.pid} → {tcpdump_log}")
except Exception as e:
    print(f"[monitor] tcpdump 启动失败: {e}")

# ── 采样线程 ──
def sampler():
    sample = 0
    while running:
        t = datetime.now().strftime("%H:%M:%S")
        sample += 1

        # CPU + 负载
        with open("/proc/stat") as f:
            cpu_line = f.readline().strip()

        # 网络接口统计
        net_stats = ""
        if os.path.exists("/proc/net/dev"):
            with open("/proc/net/dev") as f:
                for line in f:
                    if "wlan0" in line or "eth0" in line or "lo" in line:
                        net_stats += line.strip() + "\n"

        # 中断
        irq = ""
        if os.path.exists("/proc/interrupts"):
            with open("/proc/interrupts") as f:
                lines = f.readlines()
                irq = "".join(lines[:2])  # header
                for l in lines[2:]:
                    if any(k in l.lower() for k in ["xhci", "wlan", "eth", "aic", "mmc", "sdio"]):
                        irq += l.rstrip() + "\n"

        # TOP进程 (ROS + 网络相关)
        ps_out = run("ps aux --sort=-%cpu | head -25")

        # DDS端口统计
        dds_ports = run("ss -tulnp 2>/dev/null | grep -E '7400|7410|7600' | wc -l")

        # Dropwatch (丢包统计)
        drop = run("cat /proc/net/udp /proc/net/udp6 2>/dev/null | head -20")

        # ── 写入采样文件 ──
        with open(f"{BASE}/samples.log", "a") as f:
            f.write(f"\n{'='*60}\n")
            f.write(f"=== SAMPLE {sample} @ {t} ===\n")
            f.write(f"=== CPU: {cpu_line}\n")
            f.write(f"=== LOAD: {os.getloadavg()}\n")
            f.write(f"=== DDS PORTS: {dds_ports}\n")
            f.write(f"=== NET STATS ===\n{net_stats}\n")
            f.write(f"=== INTERRUPTS ===\n{irq}\n")
            f.write(f"=== TOP PROCESSES ===\n{ps_out}\n")

        time.sleep(INTERVAL)

thread = threading.Thread(target=sampler, daemon=True)
thread.start()

# ── 主循环 ──
def cleanup(sig=None, frame=None):
    global running
    running = False
    if tcpdump_proc:
        tcpdump_proc.terminate()
        try: tcpdump_proc.wait(5)
        except: pass
    print(f"\n[monitor] 已停止。数据在 {BASE}/")
    subprocess.run(
        SUDO_ARGS + ["chown", "-R", "wheeltec:wheeltec", BASE],
        input=(SUDO_PASSWORD + "\n").encode() if SUDO_PASSWORD else None,
        stderr=subprocess.DEVNULL,
    )
    os.system("stty sane 2>/dev/null")
    sys.exit(0)

signal.signal(signal.SIGINT, cleanup)
signal.signal(signal.SIGTERM, cleanup)

start = time.time()
while time.time() - start < DURATION:
    time.sleep(1)

cleanup()
