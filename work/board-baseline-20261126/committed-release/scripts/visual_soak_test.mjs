#!/usr/bin/env node
/*
 * Soak test for the shared /ws/visual stream.
 *
 * It measures the board, not the dev PC:
 *   - station-web CPU (single-core %) and RSS, sampled from /proc over SSH
 *   - fps, payload, point count and end-to-end latency of the visual stream
 *   - reconnect success and time-to-first-frame after a client is dropped
 *   - HTTP /api/v1/status round-trip while the stream is saturated
 *   - that the vehicle state and /cmd_vel publisher count never change
 *
 * It never publishes a pose, never creates a task and never touches /cmd_vel.
 * Start base/lidar/localization beforehand if you want real scan points.
 *
 * Usage:
 *   node scripts/visual_soak_test.mjs --seconds 300 --clients 2 \
 *       [--url http://192.168.100.1:8088] \
 *       [--ssh wheeltec@192.168.100.1] \
 *       [--key C:\Users\ZSY\.ssh\s100_agv_ed25519] \
 *       [--json soak.json] [--require-scan]
 *
 * Exit code 0 means every check passed.
 */

import { spawn } from "node:child_process";
import fs from "node:fs";
import { setTimeout as sleep } from "node:timers/promises";

const args = process.argv.slice(2);
function argOf(name, fallback) {
  const index = args.indexOf(name);
  return index >= 0 && args[index + 1] ? args[index + 1] : fallback;
}
function hasFlag(name) {
  return args.includes(name);
}

const URL_BASE = argOf("--url", "http://192.168.100.1:8088").replace(/\/$/, "");
const WS_URL = `${URL_BASE.replace(/^http/, "ws")}/ws/visual`;
const SECONDS = Math.max(30, Number(argOf("--seconds", "300")) || 300);
const CLIENTS = Math.max(1, Number(argOf("--clients", "2")) || 2);
const BASELINE_SECONDS = Math.min(
  20, Math.max(8, Math.round(SECONDS / 10)));
const RECONNECT_EVERY = Math.max(
  10, Number(argOf("--reconnect-every", "30")) || 30);
const REQUIRED_SCAN = hasFlag("--require-scan");
const JSON_OUT = argOf("--json", "");
const SSH_TARGET = argOf("--ssh", "wheeltec@192.168.100.1");
const SSH_KEY = argOf(
  "--key", `${process.env.USERPROFILE || process.env.HOME}/.ssh/s100_agv_ed25519`);

let passed = 0;
let failed = 0;
const checkResults = [];
function check(label, ok, detail = "") {
  if (ok) {
    passed += 1;
    console.log(`PASS ${label}`);
  } else {
    failed += 1;
    console.log(`FAIL ${label} ${detail}`);
  }
  checkResults.push({ label, ok, detail });
}

function percentile(values, fraction) {
  if (!values.length) return null;
  const sorted = [...values].sort((a, b) => a - b);
  const index = Math.min(
    sorted.length - 1, Math.max(0, Math.ceil(fraction * sorted.length) - 1));
  return sorted[index];
}

function round(value, digits = 2) {
  return value === null || value === undefined || !Number.isFinite(value)
    ? null : Number(value.toFixed(digits));
}

// ---- board sampler -------------------------------------------------------
// `systemctl show MainPID` is the `ros2 run` wrapper, not the Python server.
// The authoritative server PID is the one /api/v1/diagnostics reports.
async function fetchStationPid() {
  try {
    const response = await fetch(`${URL_BASE}/api/v1/diagnostics`, {
      signal: AbortSignal.timeout(3000),
      cache: "no-store",
    });
    if (!response.ok) return null;
    const payload = await response.json();
    return payload.resources?.pid ?? null;
  } catch (error) {
    return null;
  }
}

function startBoardSampler(pid) {
  const sampler = {
    available: false,
    samples: [],
    error: "",
    stop() {},
  };
  const remote = [
    `pid=${pid}`,
    'if [ ! -r /proc/$pid/stat ]; then echo "NO_SUCH_PID" >&2; exit 3; fi',
    'pagesize=$(getconf PAGESIZE)',
    'clock=$(getconf CLK_TCK)',
    'echo "META $clock $pagesize"',
    'while [ -r /proc/$pid/stat ]; do',
    '  printf "%s " "$(date +%s%3N)"',
    '  awk -v p="$pagesize" \'{print $14+$15, $24*p}\' /proc/$pid/stat',
    '  sleep 1',
    'done',
  ].join("\n");

  let child;
  try {
    child = spawn("ssh", [
      "-i", SSH_KEY,
      "-o", "BatchMode=yes",
      "-o", "ConnectTimeout=6",
      "-o", "StrictHostKeyChecking=accept-new",
      SSH_TARGET,
      remote,
    ], { stdio: ["ignore", "pipe", "pipe"] });
  } catch (error) {
    sampler.error = error.message;
    return sampler;
  }
  sampler.stop = () => {
    try {
      child.kill();
    } catch (error) {
      // ignore
    }
  };

  let buffer = "";
  let meta = { clock: 100, pageSize: 4096 };
  child.stdout.on("data", (chunk) => {
    buffer += chunk.toString("utf8");
    let newline = buffer.indexOf("\n");
    while (newline >= 0) {
      const line = buffer.slice(0, newline).trim();
      buffer = buffer.slice(newline + 1);
      if (line.startsWith("META ")) {
        const [, clock, pageSize] = line.split(/\s+/);
        meta = { clock: Number(clock) || 100, pageSize: Number(pageSize) || 4096 };
        sampler.available = true;
        sampler.meta = meta;
      } else if (line) {
        const parts = line.split(/\s+/).map(Number);
        if (parts.length >= 3 && parts.every(Number.isFinite)) {
          sampler.samples.push({ t: parts[0], ticks: parts[1], rss: parts[2] });
        }
      }
      newline = buffer.indexOf("\n");
    }
  });
  child.stderr.on("data", (chunk) => {
    const text = chunk.toString("utf8").trim();
    if (text) sampler.error = text;
  });
  child.on("exit", (code) => {
    if (code && !sampler.error) sampler.error = `ssh exited ${code}`;
  });
  return sampler;
}

function cpuSecondsBetween(samples, from, to) {
  let ticks = 0;
  let seconds = 0;
  for (let index = 1; index < samples.length; index += 1) {
    const previous = samples[index - 1];
    const current = samples[index];
    if (current.t < from || previous.t < from) continue;
    if (current.t > to) break;
    ticks += current.ticks - previous.ticks;
    seconds += (current.t - previous.t) / 1000;
  }
  return { ticks, seconds };
}

function cpuPercent(sampler, from, to) {
  if (!sampler.available) return null;
  const { ticks, seconds } = cpuSecondsBetween(sampler.samples, from, to);
  if (!seconds) return null;
  return ticks / seconds / sampler.meta.clock * 100;
}

function rssBetween(sampler, from, to) {
  const values = sampler.samples
    .filter((sample) => sample.t >= from && sample.t <= to)
    .map((sample) => sample.rss);
  if (!values.length) return null;
  return {
    first: values[0],
    last: values[values.length - 1],
    max: Math.max(...values),
    growth: values[values.length - 1] - values[0],
  };
}

// ---- visual clients ------------------------------------------------------
const stats = {
  frames: 0,
  bytes: 0,
  points: [],
  latency: [],
  clockSkew: 0,
  reconnects: 0,
  reconnectFailures: 0,
  reconnectTimes: [],
  socketsOpened: 0,
  errors: [],
};

function createClient(index) {
  const client = {
    index,
    socket: null,
    firstFrameAt: null,
    closedAt: null,
    close() {
      if (this.socket) {
        const socket = this.socket;
        this.socket = null;
        try {
          socket.close();
        } catch (error) {
          // ignore
        }
      }
    },
    open() {
      const socket = new WebSocket(WS_URL);
      this.socket = socket;
      this.firstFrameAt = null;
      stats.socketsOpened += 1;
      socket.addEventListener("open", () => {
        this.closedAt = null;
      });
      socket.addEventListener("message", (event) => {
        let frame;
        try {
          frame = JSON.parse(event.data);
        } catch (error) {
          stats.errors.push("bad frame");
          return;
        }
        if (frame.type !== "visual") return;
        stats.frames += 1;
        stats.bytes += Buffer.byteLength(event.data);
        if (this.firstFrameAt === null) this.firstFrameAt = Date.now();
        const scan = frame.scan;
        if (scan) {
          stats.points.push(scan.ranges.length);
          if (scan.stamp) {
            const latency = Date.now() / 1000 - scan.stamp;
            if (latency >= -1 && latency <= 10) {
              stats.latency.push(latency * 1000);
            } else if (latency < -1) {
              stats.clockSkew += 1;
            }
          }
        }
      });
      socket.addEventListener("error", () => {
        stats.errors.push(`ws error client ${index}`);
      });
      socket.addEventListener("close", () => {
        this.closedAt = Date.now();
      });
    },
  };
  return client;
}

async function fetchStatus(timeoutMs = 2500) {
  const started = performance.now();
  const before = Date.now();
  try {
    const response = await fetch(`${URL_BASE}/api/v1/status`, {
      signal: AbortSignal.timeout(timeoutMs),
      cache: "no-store",
    });
    const payload = await response.json();
    const after = Date.now();
    const serverTime = Number(payload.server_time);
    return {
      ms: performance.now() - started,
      ok: response.ok,
      status: payload,
      offset: Number.isFinite(serverTime)
        ? serverTime - (before + after) / 2000 : null,
    };
  } catch (error) {
    return {
      ms: performance.now() - started,
      ok: false,
      error: error.message,
      offset: null,
    };
  }
}

// ---- run -----------------------------------------------------------------
async function main() {
  console.log(`soak: ${URL_BASE} clients=${CLIENTS} seconds=${SECONDS}`);
  const serverPid = await fetchStationPid();
  const sampler = serverPid
    ? startBoardSampler(serverPid)
    : { available: false, samples: [], error: "diagnostics unavailable",
      stop() {} };
  await sleep(1500);
  if (!sampler.available) {
    console.log(`WARN board sampler unavailable (${sampler.error || "no data"})`);
    console.log("     CPU/RSS checks will be skipped; stream checks still run.");
  }
  const clockOffsets = [];
  function recordClock(result) {
    if (Number.isFinite(result.offset)) clockOffsets.push(result.offset);
  }

  const baselineStart = Date.now();
  const baselineStatus = [];
  for (let elapsed = 0; elapsed < BASELINE_SECONDS * 1000; elapsed += 2000) {
    const result = await fetchStatus();
    recordClock(result);
    baselineStatus.push(result);
    await sleep(2000);
  }
  const baselineEnd = Date.now();

  const clients = [];
  for (let index = 0; index < CLIENTS; index += 1) {
    const client = createClient(index);
    client.open();
    clients.push(client);
  }
  const loadStart = Date.now();
  const controlLatency = [];
  const controlStates = new Set();
  let controlFailures = 0;
  let lastReconnect = Date.now();
  let nextReconnectIndex = 0;
  const deadline = loadStart + SECONDS * 1000;

  while (Date.now() < deadline) {
    const result = await fetchStatus();
    recordClock(result);
    controlLatency.push(result.ms);
    if (!result.ok) {
      controlFailures += 1;
    } else {
      const status = result.status || {};
      controlStates.add(status.state || "?");
      if (status.estop_active) {
        stats.errors.push("estop became active");
      }
      if (Number(status.cmd_vel_publishers) > 1) {
        stats.errors.push(
          `cmd_vel publishers=${status.cmd_vel_publishers}`);
      }
    }
    if (Date.now() - lastReconnect >= RECONNECT_EVERY * 1000) {
      lastReconnect = Date.now();
      const victim = clients[nextReconnectIndex % clients.length];
      nextReconnectIndex += 1;
      victim.close();
      await sleep(500);
      const reopenedAt = Date.now();
      victim.open();
      let recovered = false;
      while (Date.now() - reopenedAt < 8000) {
        if (victim.firstFrameAt && victim.firstFrameAt >= reopenedAt) {
          recovered = true;
          break;
        }
        await sleep(100);
      }
      stats.reconnects += 1;
      if (recovered) {
        stats.reconnectTimes.push(victim.firstFrameAt - reopenedAt);
      } else {
        stats.reconnectFailures += 1;
      }
    }
    await sleep(1000);
  }

  const loadEnd = Date.now();
  for (const client of clients) client.close();
  await sleep(1500);
  sampler.stop();

  const loadSeconds = (loadEnd - loadStart) / 1000;
  const fps = stats.frames / loadSeconds / CLIENTS;
  const bandwidth = stats.bytes / loadSeconds / CLIENTS;
  const pointAvg = stats.points.length
    ? stats.points.reduce((sum, value) => sum + value, 0) / stats.points.length
    : 0;
  const clockOffset = percentile(clockOffsets, 0.5);
  const offsetMs = clockOffset === null ? 0 : clockOffset * 1000;
  // scan.stamp is board time; correct it with the measured PC/board offset.
  const correctedLatency = stats.latency
    .map((value) => value + offsetMs)
    .filter((value) => value >= -20 && value <= 5000);

  console.log("\n--- visual stream ---");
  console.log(`frames        ${stats.frames} over ${round(loadSeconds, 1)} s`
    + ` (${CLIENTS} clients) -> ${round(fps, 1)} fps/client`);
  console.log(`payload       ${round(stats.bytes / Math.max(1, stats.frames) / 1024, 2)}`
    + ` KB/frame, ${round(bandwidth / 1024, 1)} KB/s/client`
    + ` (total ${round(stats.bytes / 1024 / loadSeconds, 1)} KB/s)`);
  console.log(`points        ${round(pointAvg, 0)} / frame`);
  console.log(`latency       raw p50 ${round(percentile(stats.latency, 0.5), 0)} ms`
    + ` -> corrected p50 ${round(percentile(correctedLatency, 0.5), 0)} ms`
    + `  p95 ${round(percentile(correctedLatency, 0.95), 0)} ms`);
  console.log(`clock offset  ${round(offsetMs, 0)} ms (board - PC)`);
  if (stats.clockSkew) {
    console.log(`clock skew    ${stats.clockSkew} frames ignored (PC/board time)`);
  }
  console.log(`sockets       ${stats.socketsOpened} opened`);
  console.log(`reconnects    ${stats.reconnects}`
    + ` (${stats.reconnectFailures} failed),`
    + ` first frame after reopen p50 `
    + `${round(percentile(stats.reconnectTimes, 0.5), 0)} ms`);

  const baselineCpu = cpuPercent(sampler, baselineStart, baselineEnd);
  const loadCpu = cpuPercent(sampler, loadStart, loadEnd);
  const cpuDelta = baselineCpu !== null && loadCpu !== null
    ? loadCpu - baselineCpu : null;
  const rss = rssBetween(sampler, loadStart, loadEnd);
  console.log("\n--- board (station-web) ---");
  console.log(`CPU baseline  ${round(baselineCpu, 1)} % single core`);
  console.log(`CPU load      ${round(loadCpu, 1)} % single core`
    + (cpuDelta === null ? "" : ` (delta ${round(cpuDelta, 1)})`));
  if (rss) {
    console.log(`RSS           start ${round(rss.first / 1048576, 1)} MB`
      + `, max ${round(rss.max / 1048576, 1)} MB`
      + `, growth ${round(rss.growth / 1048576, 1)} MB`);
  }

  console.log("\n--- control path ---");
  console.log(`/api/v1/status p50 ${round(percentile(controlLatency, 0.5), 0)} ms`
    + `  p95 ${round(percentile(controlLatency, 0.95), 0)} ms`
    + `  (${controlFailures} failures)`);
  console.log(`states        ${[...controlStates].join(", ") || "unknown"}`);

  check(
    "visual stream keeps at least 8 fps per client",
    fps >= 8, `${round(fps, 1)} fps/client`);
  if (REQUIRED_SCAN) {
    check(
      "full 540-point cloud is delivered",
      pointAvg >= 500, `${round(pointAvg, 0)} points/frame`);
    check(
      "clock-corrected cloud latency p95 under 300 ms",
      percentile(correctedLatency, 0.95) !== null
        && percentile(correctedLatency, 0.95) < 300,
      `${round(percentile(correctedLatency, 0.95), 0)} ms`
      + ` (raw ${round(percentile(stats.latency, 0.95), 0)} ms)`);
  }
  check("every reconnect delivers a frame",
    stats.reconnectFailures === 0,
    `${stats.reconnectFailures} failed of ${stats.reconnects}`);
  check("control path p95 under 300 ms",
    percentile(controlLatency, 0.95) < 300,
    `${round(percentile(controlLatency, 0.95), 0)} ms`);
  check("vehicle state stayed out of autonomous motion",
    [...controlStates].every((state) =>
      ["IDLE", "DOCKED", "STARTING", "?"].includes(state)),
    [...controlStates].join(", "));
  check("no /cmd_vel publisher growth and no estop",
    !stats.errors.some((error) =>
      error.includes("cmd_vel") || error.includes("estop")),
    stats.errors.join(" | "));
  const enoughCpuSamples = sampler.samples.length >= 8;
  const perClientDelta = cpuDelta === null ? null : cpuDelta / CLIENTS;
  if (perClientDelta !== null && enoughCpuSamples) {
    check("stream CPU delta within 15% of one core per client",
      perClientDelta <= 15,
      `${round(perClientDelta, 1)} %/client`
      + ` (total ${round(cpuDelta, 1)} %, ${sampler.samples.length} samples)`);
  } else {
    console.log("SKIP stream CPU delta (not enough board samples)");
  }
  if (rss && enoughCpuSamples) {
    check("RSS growth under 20 MB",
      rss.growth <= 20 * 1048576,
      `${round(rss.growth / 1048576, 1)} MB`);
  } else {
    console.log("SKIP RSS growth (not enough board samples)");
  }

  const report = {
    generated_at: new Date().toISOString(),
    url: URL_BASE,
    clients: CLIENTS,
    seconds: SECONDS,
    load_seconds: round(loadSeconds, 1),
    fps_per_client: round(fps, 2),
    bandwidth_kbps_per_client: round(bandwidth / 1024, 1),
    total_bandwidth_kbps: round(stats.bytes / 1024 / loadSeconds, 1),
    bytes_per_frame: round(stats.bytes / Math.max(1, stats.frames), 0),
    points_per_frame: round(pointAvg, 1),
    clock_offset_ms: round(offsetMs, 0),
    latency_ms: {
      raw_p50: round(percentile(stats.latency, 0.5), 1),
      p50: round(percentile(correctedLatency, 0.5), 1),
      p95: round(percentile(correctedLatency, 0.95), 1),
    },
    sockets_opened: stats.socketsOpened,
    reconnects: {
      attempts: stats.reconnects,
      failures: stats.reconnectFailures,
      first_frame_ms_p50: round(percentile(stats.reconnectTimes, 0.5), 0),
    },
    cpu: {
      baseline_percent: round(baselineCpu, 1),
      load_percent: round(loadCpu, 1),
      delta_percent: round(cpuDelta, 1),
      delta_per_client_percent: round(perClientDelta, 1),
      samples: sampler.samples.length,
    },
    rss_mb: rss ? {
      start: round(rss.first / 1048576, 1),
      max: round(rss.max / 1048576, 1),
      growth: round(rss.growth / 1048576, 1),
    } : null,
    control: {
      p50_ms: round(percentile(controlLatency, 0.5), 0),
      p95_ms: round(percentile(controlLatency, 0.95), 0),
      failures: controlFailures,
      states: [...controlStates],
    },
    errors: stats.errors,
    checks: checkResults,
  };
  if (JSON_OUT) {
    fs.writeFileSync(JSON_OUT, `${JSON.stringify(report, null, 2)}\n`);
    console.log(`\nreport: ${JSON_OUT}`);
  }
  console.log(`\n${passed} passed, ${failed} failed`);
  process.exit(failed === 0 ? 0 : 1);
}

main().catch((error) => {
  console.error(`FAIL harness error: ${error.stack || error.message}`);
  process.exit(1);
});
