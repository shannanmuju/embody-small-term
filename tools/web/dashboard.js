"use strict";

const el = (id) => document.getElementById(id);
const canvas = el("map");
const ctx = canvas.getContext("2d");
const commands = ["STOP", "GOTO", "MAZE", "START", "RETURN", "ZERO", "NAV", "GOAL", "DRIVE", "LIDAR"];
const driveFields = ["speed", "kp", "ki", "kd"];
const missionFields = ["sx", "sy", "ex", "ey"];
const settingsFields = ["directions", "step", "radius", ...driveFields.map((field) => "drive-" + field),
  "lidar-yaw", ...missionFields, "start-heading"];
const headings = ["+X", "+Y", "-X", "-Y"];
const results = ["", "已生效", "运行中，请停车后修改", "当前状态下不可执行", "参数或指令无效", "车载指令队列已满"];
const busyModes = new Set([2, 3, 4, 5]);
const fineOrigin = -250, fineSize = 50, mapSide = 80;
let current = null;
let lastAck = null;
let localView = false;

for (const id of settingsFields) {
  const input = el(id);
  const key = "amr-dashboard.settings." + id;
  try {
    const saved = localStorage.getItem(key);
    if (saved !== null && (input.tagName !== "SELECT" ||
        Array.from(input.options).some((option) => option.value === saved))) {
      input.value = saved;
    }
  } catch {
    // The dashboard still works when browser storage is unavailable.
  }
  input.addEventListener("input", () => {
    try {
      localStorage.setItem(key, input.value);
    } catch {
      // Keep the current field value even when it cannot be saved.
    }
  });
}

function text(id, value, tone = "") {
  const target = el(id);
  if (target.textContent !== value) target.textContent = value;
  target.className = tone;
}

function feedback(message, tone = "") {
  text("feedback", message, "feedback " + tone);
}

function note(message) {
  const item = document.createElement("li");
  item.textContent = message;
  const history = el("history");
  history.prepend(item);
  if (history.children.length > 5) history.lastElementChild.remove();
}

async function post(action, body) {
  const response = await fetch("/api/" + action, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  const data = await response.json();
  if (!response.ok) throw new Error(data.error);
}

async function send(command, feedbackId = "feedback") {
  try {
    await post("command", { command });
    text(feedbackId, "已排队，等待车载回执", "feedback");
    note(command);
  } catch (error) {
    text(feedbackId, error.message, "feedback bad");
  }
}

function numbers(...ids) {
  return ids.map((id) => Number(el(id).value).toFixed(3));
}

el("connect").addEventListener("submit", async (event) => {
  event.preventDefault();
  const disconnect = current?.connected || current?.connecting;
  try {
    await post(disconnect ? "disconnect" : "connect", { device: el("device").value.trim() });
    feedback(disconnect ? "正在断开连接" : "正在连接蓝牙");
  } catch (error) {
    feedback(error.message, "bad");
  }
});
el("parameters").addEventListener("submit", (event) => {
  event.preventDefault();
  send(["NAV", el("directions").value, ...numbers("step", "radius")].join(","));
});
el("drive-parameters").addEventListener("submit", (event) => {
  event.preventDefault();
  send(["DRIVE", ...numbers(...driveFields.map((field) => "drive-" + field))].join(","), "drive-feedback");
});
el("lidar-parameters").addEventListener("submit", (event) => {
  event.preventDefault();
  send(["LIDAR", ...numbers("lidar-yaw")].join(","), "lidar-feedback");
});
el("mission").addEventListener("submit", (event) => {
  event.preventDefault();
  send(["MAZE", ...numbers(...missionFields), el("start-heading").value].join(","));
});
el("update-goal").addEventListener("click", () => {
  if (el("ex").reportValidity() && el("ey").reportValidity()) send(["GOAL", ...numbers("ex", "ey")].join(","));
});
el("command-form").addEventListener("submit", (event) => {
  event.preventDefault();
  send(el("command").value.trim());
});
el("stop").addEventListener("click", () => send("STOP"));
document.querySelectorAll("[data-command]").forEach((button) => {
  button.addEventListener("click", () => send(button.dataset.command));
});
document.querySelectorAll("[data-fill]").forEach((button) => {
  button.addEventListener("click", () => {
    el("command").value = button.dataset.fill;
    el("command").focus();
  });
});
el("map-view").addEventListener("click", () => {
  localView = !localView;
  el("map-view").setAttribute("aria-pressed", String(localView));
  el("map-view").textContent = localView ? "全场视图" : "近车视图";
  draw();
});
for (const id of ["show-grid", "show-scan", "show-raw-scan"]) el(id).addEventListener("change", draw);
new ResizeObserver(draw).observe(canvas);

function receive(data) {
  current = data;
  const { robot, control, stats, connected, connecting } = data;
  el("link-button").textContent = connected ? "断开" : connecting ? "取消" : "连接";
  el("device").disabled = connected || connecting;
  el("stop").disabled = !connected;
  for (const button of document.querySelectorAll(".requires-robot, .requires-control")) {
    const unavailable = button.classList.contains("requires-control") && !control;
    const busy = button.classList.contains("idle-only") && busyModes.has(robot?.mode);
    button.disabled = !robot || unavailable || busy;
  }
  if (control && !(control.flags & 1)) {
    el("start").disabled = true;
    el("update-goal").disabled = true;
  }
  const drive = control?.drive;
  if (!drive || robot && Math.max(Math.abs(robot.left), Math.abs(robot.right)) >= 25) {
    el("drive-apply").disabled = true;
  }
  if (control?.lidar_yaw == null) {
    el("lidar-apply").disabled = true;
    text("lidar-effective", control ? "烧录支持安装角的固件后可使用" : "等待固件返回安装角", "hint");
  } else {
    const yaw = (control.lidar_yaw / 100).toFixed(2);
    const yawMismatch = Math.abs(Math.round(Number(el("lidar-yaw").value) * 100) - control.lidar_yaw) >= 1;
    if (yawMismatch) text("lidar-feedback", "", "feedback");
    text("lidar-effective", "生效 " + yaw + "°" + (yawMismatch ? " · 与输入框不同，请重新下发" : ""),
         yawMismatch ? "hint warning" : "hint");
  }
  if (drive) {
    const limit = (drive.effective_speed / 1000).toFixed(3);
    const gains = driveFields.slice(1).map((field) => (drive[field] / 1000).toFixed(3));
    const speed = drive.speed === drive.effective_speed ? limit :
      limit + "（设定 " + (drive.speed / 1000).toFixed(3) + "）";
    const driveMismatch = driveFields.some((field) =>
      Math.round(Number(el("drive-" + field).value) * 1000) !== drive[field]);
    if (driveMismatch) text("drive-feedback", "", "feedback");
    text("drive-effective",
         "生效 " + speed + " m/s · Kp / Ki / Kd " + gains.join(" / ") +
         (driveMismatch ? " · 与输入框不同，请重新下发" : ""),
         driveMismatch ? "hint warning" : "hint");
  } else {
    text("drive-effective", control ? "烧录支持调速的固件后可使用" : "等待固件返回速度与 PID", "hint");
  }
  text("ble", connected ? "已连接" : data.message, connected ? "good" : "");
  text("mcu", robot ? "遥测正常" : "等待遥测", robot ? "good" : "");
  text("mode", robot?.mode_label ?? "—");
  text("position", robot ? (robot.x / 1000).toFixed(3) + " / " + (robot.y / 1000).toFixed(3) + " m" : "—");
  text("heading", robot ? (robot.theta * 180 / (1000 * Math.PI)).toFixed(1) + "°" : "—");
  text("speed", robot ? (robot.left / 10).toFixed(1) + " / " + (robot.right / 10).toFixed(1) + " cm/s" : "—");
  text("fault", robot ? (robot.fault ? "F" + robot.fault + " " + robot.fault_label : "F0 正常") : "—", robot?.fault ? "bad" : "");
  text("motor", robot ? (robot.left_duty / 10).toFixed(1) + "% / " + (robot.right_duty / 10).toFixed(1) + "%" : "—");
  text("counts", robot ? robot.scans + " / " + robot.icp : "—");
  text("times", robot ? (robot.exit_ms / 1000).toFixed(2) + " / " + (robot.return_ms / 1000).toFixed(2) + " s" : "—");
  text("encoders", stats ? stats.left_count + " / " + stats.right_count : "—");
  text("lidar", control ? ((control.flags & 4) ? "扫描在线" : "无有效扫描") : (data.scan.length ? "收到扫描" : "—"),
       control?.flags & 4 ? "good" : control ? "warning" : "");
  const imuOnline = control ? control.flags & 8 : data.imu & 2;
  const imuCalibrated = control ? control.flags & 16 : data.imu & 1;
  text("imu", imuOnline ? (imuCalibrated ? "在线 · 已校准" : "在线 · 校准中") : control ? "无新采样" : "—",
       imuOnline ? "good" : control ? "warning" : "");
  text("oled", control ? ((control.flags & 32) ? "I²C 有响应" : "无近期响应") : "—",
       control?.flags & 32 ? "good" : control ? "warning" : "");
  text("clearance", control?.flags & 4 ? control.front + " / " + control.near + " mm" : "—");
  const rawScan = data.raw_scan ?? [];
  const yawDegrees = (control?.lidar_yaw ?? 0) / 100;
  let frontCount = 0;
  let closestFront = Infinity;
  for (const [angle, range] of rawScan) {
    const bearing = (yawDegrees - angle / 64 + 720 + 180) % 360 - 180;
    if (Math.abs(bearing) <= 15) {
      ++frontCount;
      closestFront = Math.min(closestFront, range / 4);
    }
  }
  text("front-returns", !rawScan.length ? "—" : frontCount ?
    frontCount + " 点 · 最近 " + closestFront.toFixed(0) + " mm" : "无回波",
    rawScan.length && !frontCount ? "warning" : "");
  if (!connected) {
    lastAck = null;
    text("drive-feedback", "", "feedback");
    text("lidar-feedback", "", "feedback");
  }
  if (control) {
    const navMismatch = Number(el("directions").value) !== control.directions ||
      Math.round(Number(el("step").value) * 1000) !== control.step ||
      Math.round(Number(el("radius").value) * 1000) !== control.radius;
    text("effective",
         "生效 " + control.directions + " 方向 · " + control.step + " mm/格 · 半径 " + control.radius + " mm" +
         (navMismatch ? " · 与输入框不同，请重新下发" : ""),
         navMismatch ? "hint warning" : "hint");
    if (control.flags & 1) {
      const [sx, sy, ex, ey] = missionFields.map((id) => (control[id] / 1000).toFixed(3));
      const heading = headings[(Math.round(control.start_theta * 2 / (1000 * Math.PI)) + 4) % 4];
      const missionMismatch = missionFields.some((id) =>
        Math.round(Number(el(id).value) * 1000) !== control[id]) ||
        el("start-heading").value !== heading;
      text("mission-effective",
           `生效起点 (${sx}, ${sy}) m ${heading} · 出口 (${ex}, ${ey}) m` +
           (missionMismatch ? " · 与输入框不同，请重新设定" : ""),
           missionMismatch ? "hint warning" : "hint");
    } else {
      text("mission-effective", "车载迷宫尚未设置", "hint warning");
    }
    if (control.ack_id !== lastAck) {
      if (lastAck !== null && control.result) {
        const message = (commands[control.command] ?? "指令") + " · " + (results[control.result] ?? control.result);
        feedback(message, control.result === 1 ? "good" : "bad");
        if (control.command === 8) {
          text("drive-feedback", message, control.result === 1 ? "feedback good" : "feedback bad");
        }
        if (control.command === 9) {
          text("lidar-feedback", message, control.result === 1 ? "feedback good" : "feedback bad");
        }
        note(message);
      }
      lastAck = control.ack_id;
    }
  } else {
    const message = robot ? "等待参数遥测，蓝牙指令仍可发送" : "等待固件返回生效参数";
    text("effective", message);
    text("mission-effective", "等待固件返回起点与出口");
  }
  draw();
}

function draw() {
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (!width || !height) return;
  const dpr = devicePixelRatio || 1;
  if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const robot = current?.robot, cfg = current?.control;
  const centerX = localView && robot ? robot.x : 1750;
  const centerY = localView && robot ? robot.y : 1750;
  const span = localView ? 1800 : 4050;
  const scale = Math.min(width - 56, height - 50) / span;
  const px = (x) => width / 2 + (x - centerX) * scale;
  const py = (y) => height / 2 - (y - centerY) * scale;
  function line(x, y, endX, endY) {
    ctx.beginPath();
    ctx.moveTo(px(x), py(y));
    ctx.lineTo(px(endX), py(endY));
    ctx.stroke();
  }
  function dot(x, y, size) {
    ctx.beginPath();
    ctx.arc(px(x), py(y), size, 0, 2 * Math.PI);
    ctx.fill();
  }
  ctx.fillStyle = "#121e29";
  ctx.fillRect(px(-250), py(3750), 4000 * scale, 4000 * scale);
  if (current?.map) {
    const map = atob(current.map);
    const colors = ["", "#253746", "#e36e6e", "#926130"];
    for (let i = 0; i < mapSide * mapSide; ++i) {
      const value = (map.charCodeAt(i >> 2) >> (2 * (i & 3))) & 3;
      if (!value) continue;
      ctx.fillStyle = colors[value];
      ctx.fillRect(px(fineOrigin + (i % mapSide) * fineSize), py(fineOrigin + (Math.floor(i / mapSide) + 1) * fineSize),
                   fineSize * scale + .2, fineSize * scale + .2);
    }
  }

  ctx.strokeStyle = "#688193";
  ctx.strokeRect(px(0), py(3500), 3500 * scale, 3500 * scale);
  if (el("show-grid").checked) {
    const step = cfg?.step || 700;
    const ox = (cfg?.flags & 1) ? cfg.sx % step : 350;
    const oy = (cfg?.flags & 1) ? cfg.sy % step : 350;
    ctx.strokeStyle = "#7196a66b";
    ctx.setLineDash([4, 4]);
    for (let x = ox; x <= 3500; x += step) line(x, 0, x, 3500);
    for (let y = oy; y <= 3500; y += step) line(0, y, 3500, y);
    ctx.setLineDash([]);
  }
  ctx.fillStyle = "#a3bacd";
  ctx.font = "12px system-ui";
  ctx.fillText("X / m", width - 52, height - 24);
  ctx.fillText("Y / m", 8, 19);
  for (let axis = 0; axis <= 3500; axis += 700) {
    const label = (axis / 1000).toFixed(1);
    ctx.fillText(label, px(axis) - 8, py(0) + 16);
    if (axis > 0) ctx.fillText(label, px(0) - 24, py(axis) + 4);
  }
  const showRaw = el("show-raw-scan").checked;
  const scanPose = showRaw ? current?.raw_scan_pose : current?.scan_pose;
  const points = (showRaw ? current?.raw_scan : current?.scan) ?? [];
  const scanLabel = showRaw ? " · 原始回波（抽样）" : current?.scan_filtered ? " · 过滤后回波" : "";
  text("map-status", current?.map_session ? "车载占据图 · 5 cm/格" + scanLabel :
    robot ? "实时雷达" + scanLabel : "连接蓝牙后显示雷达和小车位姿");
  if (el("show-scan").checked && scanPose && points.length) {
    ctx.fillStyle = "#ffd477";
    const yaw = (cfg?.lidar_yaw ?? 0) * Math.PI / 18000;
    for (const [angle, range] of points) {
      const rad = scanPose.theta / 1000 + yaw - angle * Math.PI / (180 * 64);
      dot(scanPose.x + Math.cos(rad) * range / 4, scanPose.y + Math.sin(rad) * range / 4, 1.7);
    }
  }
  if (current?.trail.length > 1) {
    ctx.strokeStyle = "#79dbc6";
    ctx.beginPath();
    for (const [index, [x, y]] of current.trail.entries()) {
      if (index) ctx.lineTo(px(x), py(y));
      else ctx.moveTo(px(x), py(y));
    }
    ctx.stroke();
  }
  if (cfg?.flags & 1) {
    ctx.fillStyle = "#a7b6ff";
    dot(cfg.sx, cfg.sy, 4);
    dot(cfg.ex, cfg.ey, 6);
    ctx.fillText("起点", px(cfg.sx) + 9, py(cfg.sy) + 4);
    ctx.fillText("出口", px(cfg.ex) + 9, py(cfg.ey) + 4);
  }
  if (robot) {
    const heading = robot.theta / 1000;
    if (cfg?.flags & 2) {
      ctx.strokeStyle = "#a7b6ff";
      ctx.setLineDash([6, 5]);
      line(robot.x, robot.y, cfg.wx, cfg.wy);
      ctx.setLineDash([]);
      ctx.fillStyle = "#a7b6ff";
      dot(cfg.wx, cfg.wy, 5);
    }
    const x = px(robot.x), y = py(robot.y);
    ctx.save();
    ctx.translate(x, y);
    ctx.strokeStyle = "#79dbc6";
    ctx.fillStyle = "#79dbc6";
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    const radius = cfg?.radius ?? 150;
    if (radius > 0) {
      ctx.arc(0, 0, radius * scale, 0, 2 * Math.PI);
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.rotate(-heading);
    ctx.beginPath();
    ctx.moveTo(10, 0);
    ctx.lineTo(-7, -6);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-7, 6);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }
}

async function poll() {
  try {
    const response = await fetch("/api/state");
    if (!response.ok) throw new Error("本地服务无响应");
    receive(await response.json());
  } catch (error) {
    text("ble", error.message, "bad");
    el("stop").disabled = true;
    document.querySelectorAll(".requires-robot, .requires-control").forEach((b) => { b.disabled = true; });
  } finally {
    setTimeout(poll, 180);
  }
}
poll();
