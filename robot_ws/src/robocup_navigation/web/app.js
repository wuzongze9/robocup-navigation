"use strict";

(() => {
  const $ = (id) => document.getElementById(id);
  const $$ = (selector) => Array.from(document.querySelectorAll(selector));
  const canvas = $("map-canvas");
  const ctx = canvas.getContext("2d");
  const TAU = Math.PI * 2;
  const DEG = 180 / Math.PI;
  const roles = { start: "初始点", goal: "目标点", transit: "途经点" };
  const modeNames = { idle: "空闲", mapping: "建图", navigation: "导航", transition: "切换中", error: "故障" };
  const taskNames = { idle: "尚未开始", running: "正在执行", paused: "已暂停", canceling: "正在取消当前目标", failed: "任务失败", succeeded: "已完成", stopped: "任务已终止" };
  let state = null;
  let map = null;
  let bitmap = null;
  let maps = [];
  let waypoints = [];
  let route = [];
  let previewPaths = [];
  let selectedId = null;
  let draft = null;
  let tab = "mapping";
  let tool = "pan";
  let token = "";
  let accessKey = "";
  let accessPromise = null;
  let accessCancelled = false;
  let connectionOK = false;
  let pollBusy = false;
  let mutationCount = 0;
  let waypointMapId = null;
  let lastMapFetch = 0;
  let lastMapsFetch = 0;
  let lastWaypointsFetch = 0;
  let waypointRequestSerial = 0;
  let logsExporting = false;
  let stopEpoch = 0;
  let toastTimer;
  let lease = null;
  let hold = null;
  let driveGeneration = 0;
  let driveTimer = null;
  let teleopInFlight = false;
  let keyboard = null;
  let speedSettings = null;
  const scanLayer = new RoboCupScan.ScanLayer({ maxAge: RoboCupScan.DEFAULT_MAX_AGE });
  let scanEnabled = true;
  let scanBusy = false;
  let scanNote = "";
  let motionTogglePending = false;
  let motionDisablePending = false;
  let motionRequestEnabling = false;
  // Remember this browser's just-released lease until the next state poll.
  const ownLeaseIds = new Set();
  let cssWidth = 1;
  let cssHeight = 1;
  const view = { center: { x: 0, y: 0 }, scale: 25, rotation: 0, pan: { x: 0, y: 0 } };
  const pointers = new Map();
  let gesture = null;
  try { accessKey = sessionStorage.getItem("robocup-access-key") || ""; } catch (_) { /* Storage may be disabled. */ }

  function toast(message, error = false) {
    clearTimeout(toastTimer);
    $("toast").textContent = String(message);
    $("toast").classList.toggle("error", error);
    $("toast").hidden = false;
    toastTimer = setTimeout(() => { $("toast").hidden = true; }, error ? 6500 : 3500);
  }

  function requestAccess() {
    if (accessPromise) return accessPromise;
    accessPromise = new Promise((resolve, reject) => {
      const dialog = $("access-dialog");
      const form = $("access-form");
      $("access-key").value = "";
      $("access-error").textContent = accessKey ? "口令未通过验证，请重新输入。" : "仅用于连接这个本地操作台。";
      const finish = (accepted) => {
        form.removeEventListener("submit", submit);
        $("access-cancel").removeEventListener("click", cancel);
        dialog.removeEventListener("cancel", cancel);
        dialog.close();
        accessPromise = null;
        if (accepted) { accessCancelled = false; resolve(); } else { accessCancelled = true; reject(new Error("尚未输入访问口令；点击顶部连接状态可重试。")); }
      };
      const submit = (event) => {
        event.preventDefault();
        accessKey = $("access-key").value;
        try { sessionStorage.setItem("robocup-access-key", accessKey); } catch (_) { /* Memory-only is sufficient. */ }
        finish(true);
      };
      const cancel = (event) => { event.preventDefault(); finish(false); };
      form.addEventListener("submit", submit);
      $("access-cancel").addEventListener("click", cancel);
      dialog.addEventListener("cancel", cancel);
      dialog.showModal();
      $("access-key").focus();
    });
    return accessPromise;
  }

  async function api(path, options = {}, retried = false, sessionRetried = false) {
    const method = options.method || "GET";
    const headers = { Accept: "application/json" };
    if (accessKey) headers["X-RoboCup-Access-Key"] = accessKey;
    if (method !== "GET") {
      headers["Content-Type"] = "application/json";
      headers["X-RoboCup-Token"] = token;
    }
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), path === "/api/tasks/preview" ? 30000 : path === "/api/teleop" ? 1200 : 5000);
    let response;
    let result;
    try {
      response = await fetch(path, {
        method, headers, credentials: "same-origin", cache: "no-store",
        body: options.body === undefined ? undefined : JSON.stringify(options.body),
        keepalive: Boolean(options.keepalive), signal: controller.signal,
      });
      result = await response.json();
    } catch (error) {
      if (error instanceof SyntaxError) throw new Error("操作台返回了无法识别的响应");
      throw new Error(error.name === "AbortError" ? "连接超时，请检查本地操作台连接。" : "无法连接本地操作台，请检查连接状态。");
    } finally { clearTimeout(timeout); }
    if (response.status === 401 && result.requires_access_key && !retried && options.allowAuth !== false && !document.hidden && !accessCancelled) {
      await requestAccess();
      if (options.retryAllowed && !options.retryAllowed()) throw new Error("此操作已撤回，不会重新发送。");
      return api(path, options, true, sessionRetried);
    }
    // The server validates the session before executing mutations.  One
    // explicit 403 can therefore be retried safely after refreshing its token.
    // Never defer an unload-time stop/release request for a login interaction.
    if (response.status === 403 && method !== "GET" && !sessionRetried && !options.keepalive) {
      const session = await api("/api/session", { allowAuth: options.allowAuth }, retried, true);
      if (!session.token) throw new Error("操作台未返回有效会话，请点击顶部重新连接。");
      token = session.token;
      if (options.retryAllowed && !options.retryAllowed()) throw new Error("此操作已撤回，不会重新发送。");
      return api(path, options, retried, true);
    }
    if (!response.ok) throw new Error(result.error || `请求失败（${response.status}）`);
    return result;
  }

  async function action(path, body, message, after) {
    const epoch = stopEpoch;
    mutationCount += 1;
    renderLocks();
    try {
      const result = await api(path, { method: "POST", body, retryAllowed: () => !["/api/tasks/start", "/api/tasks/resume"].includes(path) || epoch === stopEpoch });
      if (after) await after(result);
      if (message) toast(message);
      await poll();
      return result;
    } catch (error) { toast(error.message, true); return null; }
    finally { mutationCount -= 1; renderLocks(); }
  }

  function activeMapId() { return state?.active_map_id || map?.map_id || null; }
  function taskLocked() { return ["running", "paused", "canceling"].includes(state?.task?.state); }
  function changingMode() { return state?.robot_mode === "transition"; }
  function savedMapActive() { return Boolean(activeMapId() && maps.some((item) => item.id === activeMapId())); }
  function canEdit() { return connectionOK && Boolean(map) && savedMapActive() && !taskLocked() && !changingMode() && state?.robot_mode !== "mapping"; }
  function motionFault() { return Boolean(state?.health?.cancel_unconfirmed || state?.health?.fault?.requires_mode_restart); }
  function motionFaultMessage() { return motionFault() ? (errorMessage(state?.health?.fault) || "导航取消尚未确认，运动许可已锁定。") + " 请先停止任务、回到空闲，再重新进入导航模式。" : ""; }
  function motionReady() { return Boolean(connectionOK && token && !motionTogglePending && !motionDisablePending && state?.motion_enabled && state?.health?.connected && state?.health?.guard_ready && (!state?.health?.depth_required || state?.health?.depth_ready) && !changingMode() && !motionFault()); }
  function navigationReady() { return Boolean(motionReady() && state?.robot_mode === "navigation" && state?.health?.localization_ready && state?.health?.action_ready); }
  function ownerId() {
    const owner = state?.control?.owner;
    return owner && typeof owner === "object" ? owner.client_id || owner.id : owner;
  }
  function anotherOwner() { const owner = ownerId(); return Boolean(owner && owner !== lease?.client_id && !ownLeaseIds.has(owner)); }
  function canDrive() { return Boolean(speedSettings?.available) && motionReady() && ["mapping", "navigation"].includes(state?.robot_mode) && !["running", "canceling"].includes(state?.task?.state) && !anotherOwner(); }
  function pointById(id) { return waypoints.find((point) => point.id === id); }
  function finitePoint(point) { return point && Number.isFinite(point.x) && Number.isFinite(point.y); }
  function yawNormalized(angle) { return Math.atan2(Math.sin(angle), Math.cos(angle)); }
  function displayName(item) { return item?.name || item?.id || "未命名"; }
  function errorMessage(error) {
    if (!error) return "";
    if (typeof error === "string") return error;
    return error.message || error.reason || error.status || "操作失败，请查看运行日志。";
  }
  function localEventTime(value) {
    if (!value) return "";
    const date = new Date(value);
    if (!Number.isFinite(date.getTime())) return String(value);
    return date.toLocaleString("zh-CN", { year: "numeric", month: "2-digit", day: "2-digit", hour: "2-digit", minute: "2-digit", second: "2-digit", hourCycle: "h23" });
  }
  function mapOverlaysMatch() { return Boolean(map && !map.live && map.map_id && map.map_id === waypointMapId && map.map_id === activeMapId()); }

  function setTab(next) {
    if (tab !== next) disarmManual("切换页面后请重新启用键盘遥控");
    tab = next;
    $$(".tab").forEach((button) => {
      const active = button.dataset.tab === next;
      button.classList.toggle("active", active);
      button.setAttribute("aria-selected", String(active));
    });
    ["mapping", "waypoints", "tasks", "search"].forEach((name) => { $("panel-" + name).hidden = name !== next; });
    if (!["waypoints","search"].includes(next) && tool !== "pan") setTool("pan");
    $("manual-panel").open = next === "mapping";
    draw();
  }

  function setTool(next) {
    if (next === "waypoint" && !canEdit()) { toast("先保存并选择地图，任务停止后再录点。", true); return; }
    if (next === "initial" && (!canEdit() || state?.robot_mode !== "navigation")) { toast("先选择地图并切换到导航模式，再设置初始定位。", true); return; }
    // Entering the initial-pose tool must revoke manual control on the same
    // page too; switching tabs alone is not enough.
    if (next === "initial") disarmManual("进入初始定位后请重新启用键盘遥控");
    tool = next;
    if (next === "room") setTab("search");
    else if (next !== "pan") setTabForPointTool();
    $$("[data-tool]").forEach((button) => button.classList.toggle("selected", button.dataset.tool === next));
    canvas.classList.toggle("drawing", next !== "pan");
    const hint = next === "room" ? "沿区域边界逐点点击，然后保存区域" : next === "pan" ? "拖动平移 · 滚轮或双指缩放" : next === "initial" ? "点位置并拖朝向，之后点击「确认设置初始位姿」" : "点位置并拖朝向，之后点击「保存航点」";
    $("interaction-hint").textContent = hint;
    $("interaction-hint").classList.toggle("accent", next !== "pan");
    draw();
  }

  function setTabForPointTool() {
    if (tab !== "waypoints") disarmManual("切换页面后请重新启用键盘遥控");
    tab = "waypoints";
    $$(".tab").forEach((button) => { const active = button.dataset.tab === tab; button.classList.toggle("active", active); button.setAttribute("aria-selected", String(active)); });
    ["mapping", "waypoints", "tasks", "search"].forEach((name) => { $("panel-" + name).hidden = name !== tab; });
    if ($("workspace").classList.contains("sidebar-closed")) toggleSidebar();
  }

  function toggleSidebar() {
    const closed = $("workspace").classList.toggle("sidebar-closed");
    $("sidebar-toggle").textContent = closed ? "展开面板 ‹" : "收起面板 ›";
    $("sidebar-toggle").setAttribute("aria-expanded", String(!closed));
    requestAnimationFrame(resizeCanvas);
  }

  async function loadMaps() {
    const result = await api("/api/maps");
    maps = Array.isArray(result.maps) ? result.maps : [];
    lastMapsFetch = Date.now();
    renderMaps();
    renderLocks();
  }

  async function loadWaypoints() {
    const mapId = activeMapId();
    const serial = ++waypointRequestSerial;
    if (!mapId) { waypoints = []; route = []; waypointMapId = null; lastWaypointsFetch = Date.now(); renderWaypoints(); renderRoute(); return; }
    const result = await api("/api/waypoints?map_id=" + encodeURIComponent(mapId));
    if (serial !== waypointRequestSerial || mapId !== activeMapId()) return;
    const newMap = waypointMapId !== mapId;
    const next = Array.isArray(result.waypoints) ? result.waypoints : [];
    const changed = newMap || JSON.stringify(next) !== JSON.stringify(waypoints);
    waypoints = next;
    waypointMapId = mapId;
    lastWaypointsFetch = Date.now();
    if (newMap) route = waypoints.filter((point) => point.role === "goal").map((point) => point.id);
    else route = [...new Set(route.filter((id) => pointById(id)))];
    if (!changed) return;
    invalidatePreview();
    if (selectedId && !pointById(selectedId)) { clearDraft(); toast("选中的航点已被其他操作端删除，草稿已清除。", true); }
    renderWaypoints(); renderRoute(); renderLocks(); draw();
  }

  async function loadMap() {
    const result = await api("/api/map");
    const next = result.map === null ? null : (result.map && result.map.data ? result.map : result);
    lastMapFetch = Date.now();
    if (!next || !Array.isArray(next.data) || !Number.isInteger(next.width) || !Number.isInteger(next.height) || next.width <= 0 || next.height <= 0 || !(next.resolution > 0) || next.data.length !== next.width * next.height || !finitePoint(next.origin)) {
      map = null; bitmap = null; $("map-empty").hidden = false; draw(); return;
    }
    const changed = !map || next.map_id !== map.map_id || next.width !== map.width || next.height !== map.height || next.resolution !== map.resolution;
    map = next;
    map.origin.yaw = Number.isFinite(map.origin.yaw) ? map.origin.yaw : 0;
    bitmap = document.createElement("canvas");
    bitmap.width = map.width; bitmap.height = map.height;
    const bctx = bitmap.getContext("2d");
    const image = bctx.createImageData(map.width, map.height);
    for (let y = 0; y < map.height; y += 1) {
      for (let x = 0; x < map.width; x += 1) {
        const value = map.data[y * map.width + x];
        const index = ((map.height - 1 - y) * map.width + x) * 4;
        const occupied = Math.max(0, Math.min(1, Number(value) / 100));
        const color = value < 0 ? [214, 225, 233] : [Math.round(250 - 213 * occupied), Math.round(252 - 190 * occupied), Math.round(253 - 173 * occupied)];
        image.data[index] = color[0]; image.data[index + 1] = color[1]; image.data[index + 2] = color[2]; image.data[index + 3] = 255;
      }
    }
    bctx.putImageData(image, 0, 0);
    $("map-empty").hidden = true;
    $("map-resolution").textContent = `${map.width} × ${map.height} · ${map.resolution.toFixed(3)} m/格`;
    if (changed) { clearDraft(); previewPaths = []; fitMap(); }
    draw();
  }

  async function poll() {
    if (pollBusy || document.hidden) return;
    pollBusy = true;
    try {
      if (!token) token = (await api("/api/session")).token;
      const next = await api("/api/state");
      const previousMapId = activeMapId();
      state = next;
      connectionOK = true;
      scanLayer.noteEpoch(state.scan_epoch);
      if (!state.motion_enabled) motionDisablePending = false;
      speedSettings?.sync(state.manual_speed);
      keyboard?.sync();
      if (previousMapId !== activeMapId()) { waypointMapId = null; lastWaypointsFetch = 0; clearDraft(); previewPaths = []; }
      if (!lastMapsFetch || Date.now() - lastMapsFetch > 10000 || previousMapId !== activeMapId()) await loadMaps();
      if (!lastMapFetch || Date.now() - lastMapFetch > (state.robot_mode === "mapping" ? 1500 : 5000) || previousMapId !== activeMapId()) await loadMap();
      if (waypointMapId !== activeMapId() || Date.now() - lastWaypointsFetch > 5000) await loadWaypoints();
      if (taskLocked() && tool !== "pan") setTool("pan");
      if (hold && !canDrive()) disarmManual("运动条件改变，已释放手动控制");
      renderState(); renderSearch();
      if (tab === "search") void refreshSearchFrame();
    } catch (error) {
      connectionOK = false;
      scanLayer.fail("连接中断，激光已隐藏");
      disarmManual("连接中断，请重新启用键盘遥控");
      renderState(error.message);
    } finally { pollBusy = false; }
  }

  async function scanTick() {
    if (document.hidden) return;
    const now = Date.now();
    if (scanLayer.expire(now)) { renderScanStatus(); draw(); }
    if (!scanEnabled || !connectionOK || !map || scanBusy || !state?.mode) return;
    scanBusy = true;
    const generation = scanLayer.generation;
    const startedAt = Date.now();
    try {
      // A background laser request must never raise the login dialog.
      const result = await api("/api/scan", { allowAuth: false });
      scanLayer.accept(result, {
        generation, now: Date.now(), startedAt,
        mapId: activeMapId(), mode: state?.robot_mode,
      });
    } catch (error) {
      scanLayer.fail("激光请求失败：" + error.message);
    } finally {
      scanBusy = false;
      renderScanStatus();
      draw();
    }
  }

  function renderScanStatus() {
    const node = $("scan-status");
    $("scan-toggle").setAttribute("aria-pressed", String(scanEnabled));
    $("scan-toggle").classList.toggle("selected", scanEnabled);
    if (!scanEnabled) {
      node.textContent = "激光显示已关闭";
      node.className = "scan-status";
      return;
    }
    const now = Date.now();
    const data = scanLayer.data;
    if (!data || !scanLayer.active(now)) {
      node.textContent = scanLayer.reason || "等待激光数据…";
      node.className = "scan-status warn";
      return;
    }
    const age = Math.max(0, (data.ageMs || 0) / 1000 + Math.max(0, now - scanLayer.receivedAt) / 1000);
    const parts = [data.demo ? "演示激光" : "实时激光", `${data.mapPoints.length} 点`, `${age.toFixed(2)} s 前`];
    if (!data.stationary) parts.push("运动中·仅供参考");
    node.textContent = parts.join(" · ");
    node.className = "scan-status" + (data.mapTfOk ? "" : " warn");
  }

  function renderState(connectionError) {    const demo = state?.mode === "demo";
    const connected = connectionOK && state?.health?.connected;
    $("mode-banner").className = "mode-banner" + (!connectionOK ? " disconnected" : demo ? "" : connected ? " real" : " disconnected");
    $("mode-banner").textContent = !connectionOK ? "连接中断 · 操作台尚未可用，所有运动操作已禁用" : demo ? "离线演示，不连接小车 · 地图、位姿和运动均为模拟" : connected ? "真实车端模式 · 已连接本地导航服务" : "真实车端模式 · 机器人连接异常，运动操作已禁用";
    const pill = $("connection-pill");
    pill.className = "pill " + (connected ? "online" : "error");
    pill.replaceChildren(document.createElement("i"), document.createTextNode(connected ? (demo ? "演示在线" : "车端在线") : "连接异常"));
    $("robot-mode").textContent = modeNames[state?.robot_mode] || "待连接";
    $("robot-dot").className = "status-dot " + (state?.robot_mode === "error" || !connected || motionFault() ? "error" : changingMode() ? "pending" : "ok");
    const currentMap = maps.find((item) => item.id === activeMapId());
    $("active-map-label").textContent = currentMap ? displayName(currentMap) : activeMapId() ? String(activeMapId()) : "尚未加载";
    $("map-title").textContent = state?.robot_mode === "mapping" ? "正在构建现场地图" : currentMap ? displayName(currentMap) : "现场地图";
    $("localization-label").textContent = state?.health?.localization_ready ? "定位数据就绪" : state?.robot_mode === "navigation" ? "等待初始定位" : "未启用";
    const covariance = state?.health?.amcl_covariance;
    if (Array.isArray(covariance) && covariance.length >= 3 && covariance.every((value) => Number.isFinite(value) && value >= 0)) {
      const sigma = (value) => Math.sqrt(value);
      $("localization-detail").textContent = `AMCL 分散度 σx ${sigma(covariance[0]).toFixed(2)} m · σy ${sigma(covariance[1]).toFixed(2)} m · σyaw ${(sigma(covariance[2]) * DEG).toFixed(1)}°（估计分散度，不是实测误差；仍需核对激光与地图墙线）`;
    } else {
      $("localization-detail").textContent = state?.robot_mode === "navigation" ? "尚未收到 AMCL 协方差；请核对激光与地图墙线是否对齐。" : "切到导航模式并设置初始定位后，用激光核对墙线。";
    }
    $("control-label").textContent = lease ? "本机手动接管" : ownerId() ? "其他控制端" : state?.task?.state === "running" ? "自主任务" : "空闲";
    $("stationary-label").textContent = state?.control?.stationary_feedback === true ? "里程计归零" : state?.control?.stationary_feedback === false ? "有速度反馈" : "无新鲜反馈";
    $("motion-status").textContent = motionFault() ? "运动锁定 · 需重启模式" : !state?.motion_enabled ? "运动未启用" : demo ? "模拟运动" : "运动已启用";
    $("motion-status").classList.toggle("warning", !state?.motion_enabled || motionFault());
    const failure = connectionError || motionFaultMessage() || errorMessage(state?.task?.error) || (state?.robot_mode === "error" ? errorMessage(state.error) || "模式切换失败，请检查车端状态。" : null);
    $("system-alert").hidden = !failure;
    $("system-alert").textContent = failure || "";
    const actualTask = state?.task || { state: "idle" };
    const previousTask = ["succeeded", "failed", "stopped"].includes(actualTask.state) && !taskMatchesCurrentRoute(actualTask);
    const task = previousTask ? { state: "idle", total: 0, completed: [] } : actualTask;
    const total = task.total || 0;
    const finished = Array.isArray(task.completed) ? task.completed.length : typeof task.completed === "number" ? task.completed : task.state === "succeeded" ? total : task.index || 0;
    $("task-state-label").textContent = taskNames[task.state] || task.state || "尚未开始";
    $("task-progress-text").textContent = total ? `${Math.min(finished, total)} / ${total} 个点位` : "等待任务";
    $("task-progress-bar").style.width = `${total ? Math.min(100, finished / total * 100) : 0}%`;
    $("task-state-card").className = "task-state-card" + (task.state === "failed" ? " failed" : task.state === "succeeded" ? " succeeded" : "");
    const current = typeof task.current_goal === "object" ? displayName(task.current_goal) : pointById(task.current_goal)?.name || task.current_goal;
    $("task-detail").textContent = previousTask ? (actualTask.state === "failed" ? "当前地图与路线尚未开始。上一任务失败，错误信息仍显示在上方。" : "当前地图与路线尚未开始。上一任务已结束，可在运行记录中查看。") : errorMessage(task.error) || (task.state === "running" ? `前往：${current || "目标点"}` : task.state === "paused" ? "任务已暂停，确认环境后可继续。" : task.state === "canceling" ? "正在取消当前目标，请等待任务状态与轮速反馈。" : task.state === "succeeded" ? "任务已返回完成状态。" : task.state === "stopped" ? "任务已终止；轮速反馈单独显示，检查路线后可开始新任务。" : "准备点位和初始定位，然后检查路线。");
    const checks = [["地图已选择", savedMapActive()], ["导航模式", state?.robot_mode === "navigation"], ["定位数据就绪", state?.health?.localization_ready], ["导航动作就绪", state?.health?.action_ready], ["安全控制就绪", state?.health?.guard_ready && !motionFault()]];
    $("readiness-checks").replaceChildren(...checks.map(([name, ready]) => { const span = document.createElement("span"); span.className = "readiness" + (ready ? " ready" : ""); span.textContent = (ready ? "✓ " : "○ ") + name; return span; }));
    $("event-list").replaceChildren(...(state?.events || []).slice(-8).reverse().map((event) => { const li = document.createElement("li"); li.textContent = typeof event === "string" ? event : [localEventTime(event.time || event.timestamp), event.message || event.event || event.type || ""].filter(Boolean).join(" · "); if (event.level === "error" || event.type === "error") li.className = "error"; return li; }));
    $("motion-disabled-note").hidden = state?.mode !== "ros" || Boolean(state?.motion_enabled);
    renderLocks(); renderRoute(); draw();
  }

  function renderLocks() {
    const busy = mutationCount > 0 || changingMode();
    const edit = canEdit() && !busy;
    const canSelect = ["idle", "error"].includes(state?.robot_mode);
    $("mapping-start").disabled = !connectionOK || busy || taskLocked() || state?.robot_mode === "mapping";
    $("mode-idle").disabled = !connectionOK || busy || taskLocked() || state?.robot_mode === "idle";
    $("map-save").disabled = !connectionOK || !map?.live || busy || taskLocked() || state?.robot_mode !== "mapping";
    $("map-select").disabled = !connectionOK || busy || taskLocked() || !canSelect;
    $("map-selection-note").textContent = canSelect ? "空闲模式下可更换地图。换图后需要重新确认初始定位。" : "请先停止任务，并在「现场建图」页回到空闲，再更换地图。";
    $("tool-waypoint").disabled = !edit;
    $("tool-initial").disabled = !edit || state?.robot_mode !== "navigation";
    $("new-waypoint").disabled = !edit;
    $("record-pose").disabled = !edit || !finitePoint(state?.pose) || !state?.health?.localization_ready || Boolean(state?.control?.teleop_active) || Boolean(hold) || (state?.mode === "ros" && state?.control?.stationary_feedback !== true);
    $("record-pose").title = state?.mode === "ros" && state?.control?.stationary_feedback !== true ? "需要新鲜里程计速度归零反馈，停车后再记录。" : "读取当前map坐标位姿作为草稿，保存前可检查朝向。";
    $("waypoint-save").disabled = !edit || !draft || draft.kind === "initial";
    $("initial-confirm").disabled = !edit || !draft || draft.kind !== "initial" || state?.robot_mode !== "navigation";
    ["point-name", "point-role", "point-preset", "draft-yaw"].forEach((id) => { $(id).disabled = !edit; });
    $("depth-navigation-toggle").checked = Boolean(state?.depth_navigation);
    $("depth-navigation-toggle").disabled = true;
    $("depth-navigation-note").textContent = !state?.depth_navigation ? "未启用深度避障，当前为原激光导航。空闲时可切换。" : state?.robot_mode !== "navigation" ? "已选择深度避障；切换导航后启动相机，安装校准通过后才能启用运动。" : state?.health?.depth_ready ? "深度观测正常；仍需现场验证代价地图标记与清除。" : "深度未就绪：" + (state?.health?.depth_status?.reason || "等待相机数据及安装校准");
    $("navigation-start").disabled = !connectionOK || !savedMapActive() || busy || taskLocked() || state?.robot_mode === "navigation";
    $("task-start").disabled = !navigationReady() || !route.length || busy || taskLocked() || Boolean(hold) || Boolean(lease);
    $("route-preview").disabled = !connectionOK || state?.robot_mode !== "navigation" || !state?.health?.localization_ready || !route.length || busy || taskLocked();
    $("task-pause").disabled = !connectionOK || busy || state?.task?.state !== "running";
    $("task-resume").disabled = !navigationReady() || busy || state?.task?.state !== "paused" || Boolean(hold) || Boolean(lease);
    $("route-default").disabled = !connectionOK || taskLocked() || busy;
    $$("[data-drive]").forEach((button) => { button.disabled = !canDrive(); });
    $$(".saved-map").forEach((button) => { button.disabled = !connectionOK || busy || taskLocked() || !canSelect; });
    $$(".point-add,.route-order-button").forEach((button) => { button.disabled = taskLocked() || busy || !connectionOK || button.dataset.edge === "true"; });
    $$(".point-delete").forEach((button) => { button.disabled = !edit; });
    $("manual-arm").hidden = !lease && !hold;
    $("manual-note").textContent = motionFaultMessage() || (!connectionOK || !state?.health?.connected ? "连接尚未就绪，暂不能遥控。" : !state?.motion_enabled ? "运动未启用；请点击上方「启用运动」。" : !["mapping", "navigation"].includes(state?.robot_mode) ? "请先开始建图，或切换到导航模式，再按住遥控。" : !state?.health?.guard_ready ? "车端安全控制尚未就绪，暂不能遥控。" : anotherOwner() ? "其他客户端正在手动控制，请等待其释放。" : ["running", "canceling"].includes(state?.task?.state) ? "先暂停或停止自主任务，再使用手动控制。" : "按住方向键申请接管。松开、失焦或断线会停车并释放控制。");
    $("waypoints-refresh").disabled = !connectionOK || busy || !activeMapId();
    $("logs-export").disabled = !connectionOK || logsExporting;
    renderMotion(); renderKeyboard(); renderSpeed();
  }

  function renderSpeed() {
    if (!speedSettings) return;
    const ready = connectionOK && speedSettings.available;
    const controls = [["linear", "speed-linear", "speed-linear-value"], ["angular", "speed-angular", "speed-angular-value"]];
    for (const [axis, id, label] of controls) {
      const input = $(id);
      input.min = String(Math.min(axis === "linear" ? .05 : .10, speedSettings.caps[axis]));
      input.max = String(speedSettings.caps[axis]);
      input.value = String(speedSettings[axis]);
      $(label).textContent = speedSettings[axis].toFixed(2) + (axis === "linear" ? " m/s" : " rad/s");
    }
    $("speed-note").textContent = ready ? `当前手动指令上限：${speedSettings.caps.linear.toFixed(2)} m/s · ${speedSettings.caps.angular.toFixed(2)} rad/s${speedSettings.legacy ? "（旧版守护）" : ""}。调速会撤销当前遥控，请重新启用键盘或按住方向按钮。` : `${speedSettings.reason}。可先设置速度，等待车端上限就绪。`;
    $$("[data-speed-preset]").forEach((button) => {
      const preset = RoboCupSpeed.presets[button.dataset.speedPreset];
      button.classList.toggle("selected", Math.abs(speedSettings.linear - Math.min(speedSettings.caps.linear, preset.linear)) < .001 && Math.abs(speedSettings.angular - Math.min(speedSettings.caps.angular, preset.angular)) < .001);
    });
  }
  function renderMotion() {
    const closing = Boolean(state?.motion_enabled || motionDisablePending);
    const button = $("motion-toggle");
    button.textContent = motionTogglePending ? (motionRequestEnabling ? "正在启用…" : "正在关闭…") : closing ? (motionDisablePending ? "重试关闭运动" : "关闭运动") : "启用运动";
    button.setAttribute("aria-pressed", String(Boolean(state?.motion_enabled)));
    button.classList.toggle("motion-enabled", closing);
    button.disabled = motionTogglePending || !connectionOK || !token || (!closing && !state?.motion_control?.can_enable);
    $("motion-control-note").textContent = motionDisablePending ? "正在确认关闭运动；本页遥控已禁用，可重试关闭。" : motionTogglePending ? "正在更新运动许可，暂不能遥控。" : closing ? "运动已启用。按住遥控或执行任务才会行驶；关闭运动不重启建图。" : state?.motion_control?.reason || "先进入建图或导航模式，等待车端就绪。";
  }
  function renderKeyboard() {
    const armed = Boolean(keyboard?.armed);
    const button = $("keyboard-toggle");
    button.textContent = armed ? "关闭键盘遥控" : "启用键盘遥控";
    button.setAttribute("aria-pressed", String(armed));
    button.disabled = !armed && (!canDrive() || Boolean(hold));
    $("keyboard-status").textContent = armed ? (keyboard.active ? "键盘遥控中 · 松开方向键撤销速度" : "键盘已启用 · 按住 WASD / 方向键行驶") : "键盘未启用 · 每次打开页面需手动启用";
    $("keyboard-status").classList.toggle("active", armed);
  }
  function disarmManual(reason) {
    if (keyboard) keyboard.disarm(typeof reason === "string" ? reason : "键盘遥控已关闭");
    else stopTeleop();
  }
  function stopAll() {
    stopEpoch += 1;
    if (motionTogglePending && motionRequestEnabling) motionDisablePending = true;
    disarmManual("已发送停止请求");
    void action("/api/tasks/stop", {}, "已发送终止请求；任务状态与里程计反馈将分别更新。");
  }
  async function toggleMotion() {
    if (motionTogglePending || !connectionOK) return;
    const enabling = !state?.motion_enabled && !motionDisablePending;
    if (enabling && !state?.motion_control?.can_enable) return;
    const epoch = stopEpoch;
    motionTogglePending = true;
    motionRequestEnabling = enabling;
    if (!enabling) motionDisablePending = true;
    disarmManual("更新运动许可后请重新启用键盘遥控");
    renderLocks();
    try {
      let result = await api("/api/motion", { method: "POST", body: { enabled: enabling }, retryAllowed: () => !enabling || epoch === stopEpoch });
      if (enabling && epoch !== stopEpoch) {
        motionDisablePending = true;
        result = await api("/api/motion", { method: "POST", body: { enabled: false }, allowAuth: false });
      }
      state.motion_enabled = Boolean(result.motion_enabled);
      state.motion_control = result.motion_control;
      if (!state.motion_enabled) motionDisablePending = false;
      toast(state.motion_enabled ? "运动已启用；启用键盘遥控后按住方向键行驶。" : "运动已关闭，建图模式保持运行。");
    } catch (error) { toast("运动许可更新未确认：" + error.message, true); }
    finally { motionTogglePending = false; motionRequestEnabling = false; renderLocks(); void poll(); }
  }
  function renderMaps() {
    const select = $("map-select");
    select.replaceChildren();
    if (!maps.length) { const option = new Option("暂无已保存地图", ""); select.append(option); }
    maps.forEach((item) => select.append(new Option(displayName(item), item.id)));
    select.value = activeMapId() || "";
    const list = $("saved-maps-mapping");
    list.replaceChildren();
    if (!maps.length) { const empty = document.createElement("div"); empty.className = "inline-empty"; empty.textContent = "还没有地图版本。建图后保存第一份地图。"; list.append(empty); }
    maps.forEach((item) => {
      const button = document.createElement("button"); button.type = "button"; button.className = "saved-map" + (item.id === activeMapId() ? " active" : "");
      const info = document.createElement("span"); const name = document.createElement("strong"); name.textContent = displayName(item); const small = document.createElement("small"); small.textContent = item.created_at ? String(item.created_at).replace("T", " ").slice(0, 16) : String(item.id); info.append(name, small);
      const status = document.createElement("span"); status.textContent = item.id === activeMapId() ? "当前地图" : "选择"; button.append(info, status);
      button.addEventListener("click", () => selectMap(item.id)); list.append(button);
    });
  }

  async function selectMap(id) {
    if (!id || id === activeMapId()) return;
    disarmManual("更换地图后请重新启用键盘遥控");
    invalidateScan("更换地图，等待新激光");
    await action("/api/maps/select", { map_id: id }, "已选择地图，请重新确认初始定位。", async () => { lastMapFetch = 0; waypointMapId = null; clearDraft(); previewPaths = []; });
    renderMaps();
  }

  function invalidateScan(reason) {
    scanLayer.invalidate(reason, { requireNewEpoch: true });
    renderScanStatus();
    draw();
  }

  function clearDraft() { draft = null; selectedId = null; renderDraft(); renderWaypoints(); draw(); }
  function selectWaypoint(point) {
    if (!point) return;
    if (!canEdit()) { toast("任务执行期间锁定点位编辑。", true); return; }
    selectedId = point.id;
    draft = { ...point, kind: "waypoint" };
    setTab("waypoints");
    renderDraft(); renderWaypoints(); renderLocks(); draw();
  }

  function renderDraft() {
    $("no-draft").hidden = Boolean(draft);
    $("draft-fields").hidden = !draft;
    $("point-editor-title").textContent = draft?.kind === "initial" ? "初始定位预览" : selectedId ? "编辑航点" : "新建航点";
    if (draft) {
      $("point-name").value = draft.name || "";
      $("point-role").value = draft.role || "goal";
      $("point-preset").value = ["入口", "客厅", "卧室", "餐厅", "书房", "出口"].includes(draft.name) ? draft.name : "";
      $("draft-x").textContent = draft.x.toFixed(2);
      $("draft-y").textContent = draft.y.toFixed(2);
      $("draft-yaw").value = (yawNormalized(draft.yaw || 0) * DEG).toFixed(0);
      $("draft-note").textContent = draft.kind === "initial" ? "此操作告诉定位系统机器人在哪里，不会开车。确认机器人实际位置与朝向一致。" : selectedId ? "保存将更新这个航点，执行任务时不能修改。" : "位置与当前地图版本绑定。保存点位不会开车。";
    }
    $("waypoint-save").hidden = draft?.kind === "initial";
    $("initial-confirm").hidden = draft?.kind !== "initial";
    $("initial-nudge").hidden = draft?.kind !== "initial";
    renderLocks();
  }

  function renderWaypoints() {
    const list = $("waypoint-list");
    list.replaceChildren();
    $("waypoint-count").textContent = waypoints.length;
    if (!waypoints.length) { const empty = document.createElement("div"); empty.className = "inline-empty"; empty.textContent = "这张地图还没有航点。"; list.append(empty); }
    waypoints.forEach((point, index) => {
      const row = document.createElement("div"); row.className = "waypoint-row" + (point.id === selectedId ? " selected" : "");
      const select = document.createElement("button"); select.className = "point-select"; select.type = "button";
      const number = document.createElement("span"); number.className = "point-number"; number.textContent = point.role === "start" ? "起" : index + 1;
      const info = document.createElement("span"); const name = document.createElement("strong"); name.textContent = displayName(point); const small = document.createElement("small"); small.textContent = `${roles[point.role] || "航点"} · ${point.x.toFixed(2)}, ${point.y.toFixed(2)} m`; info.append(name, small); select.append(number, info); select.addEventListener("click", () => selectWaypoint(point));
      const add = document.createElement("button"); add.className = "point-add"; add.type = "button"; add.textContent = "＋"; add.setAttribute("aria-label", "将" + displayName(point) + "加入路线"); add.addEventListener("click", () => { if (route.includes(point.id)) { toast("这个点已在本次路线中，可在比赛执行页调整顺序。"); return; } if (route.length >= 30) { toast("本次路线最多30个点位。", true); return; } route.push(point.id); invalidatePreview(); renderRoute(); renderLocks(); draw(); toast("已加入本次路线"); });
      const remove = document.createElement("button"); remove.className = "point-delete"; remove.type = "button"; remove.textContent = "×"; remove.setAttribute("aria-label", "删除" + displayName(point)); remove.addEventListener("click", () => deleteWaypoint(point));
      row.append(select, add, remove); list.append(row);
    });
    renderLocks();
  }

  async function deleteWaypoint(point) {
    if (!canEdit() || !window.confirm(`删除航点「${displayName(point)}」？本次路线中的对应点也会移除。`)) return;
    mutationCount += 1; renderLocks();
    try {
      await api("/api/waypoints/" + encodeURIComponent(point.id) + "?map_id=" + encodeURIComponent(activeMapId()), { method: "DELETE" });
      if (selectedId === point.id) clearDraft();
      invalidatePreview(); await loadWaypoints(); toast("航点已删除");
    } catch (error) { toast(error.message, true); }
    finally { mutationCount -= 1; renderLocks(); }
  }

  function taskPoints() {
    if (taskLocked() && Array.isArray(state?.task?.waypoints) && state.task.waypoints.length) return state.task.waypoints.map((item) => typeof item === "object" ? item : pointById(item)).filter(finitePoint);
    return route.map(pointById).filter(finitePoint);
  }

  function taskMatchesCurrentRoute(task = state?.task, points = taskPoints()) {
    const snapshotPoints = Array.isArray(task?.waypoints) ? task.waypoints : [];
    return task?.map_id === activeMapId() && snapshotPoints.length === points.length && points.every((point, index) => {
      const executed = snapshotPoints[index];
      return executed && executed.id === point.id && ["x", "y", "yaw"].every((key) => Math.abs((executed[key] || 0) - (point[key] || 0)) < 1e-7);
    });
  }

  function renderRoute() {
    const points = taskPoints();
    const task = state?.task;
    const matchesTask = taskMatchesCurrentRoute(task, points);
    const completedIndices = new Set(Array.isArray(task?.completed) ? task.completed.filter((item) => item.status === "succeeded").map((item) => item.index) : []);
    $("route-count").textContent = points.length;
    const list = $("route-list"); list.replaceChildren();
    if (!points.length) { const empty = document.createElement("li"); empty.className = "inline-empty"; empty.textContent = "还没有执行目标。先去「地图与点位」录点。"; list.append(empty); }
    points.forEach((point, index) => {
      const row = document.createElement("li"); row.className = "route-item";
      if (matchesTask && taskLocked() && task?.index === index) row.classList.add("current");
      if (matchesTask && completedIndices.has(index)) row.classList.add("completed");
      const number = document.createElement("span"); number.className = "route-index"; number.textContent = index + 1;
      const name = document.createElement("span"); name.textContent = displayName(point);
      row.append(number, name);
      [["↑", -1, "上移"], ["↓", 1, "下移"], ["×", 0, "移除"]].forEach(([label, delta, title]) => {
        const button = document.createElement("button"); button.type = "button"; button.className = "route-order-button" + (delta === 0 ? " remove" : ""); button.textContent = label; button.setAttribute("aria-label", title + displayName(point));
        button.dataset.edge = String((delta < 0 && index === 0) || (delta > 0 && index === points.length - 1));
        button.disabled = taskLocked() || mutationCount > 0 || (delta < 0 && index === 0) || (delta > 0 && index === points.length - 1);
        button.addEventListener("click", () => { if (taskLocked() || button.dataset.edge === "true") return; if (delta === 0) route.splice(index, 1); else [route[index], route[index + delta]] = [route[index + delta], route[index]]; invalidatePreview(); renderRoute(); renderLocks(); draw(); });
        row.append(button);
      });
      list.append(row);
    });
  }

  function invalidatePreview() { previewPaths = []; $("preview-result").textContent = "路线已变化，请重新检查。规划结果不保证执行时的动态避障效果。"; if (state) renderState(); }

  function worldToScreen(point) {
    return RoboCupScan.projectPoint(point, { center: view.center, scale: view.scale, rotation: view.rotation, pan: view.pan, width: cssWidth, height: cssHeight });
  }

  function screenToWorld(point) {
    const rx = (point.x - cssWidth / 2 - view.pan.x) / view.scale;
    const ry = -(point.y - cssHeight / 2 - view.pan.y) / view.scale;
    const c = Math.cos(view.rotation); const s = Math.sin(view.rotation);
    return { x: view.center.x + c * rx + s * ry, y: view.center.y - s * rx + c * ry };
  }

  function mapLocalToWorld(x, y) {
    const c = Math.cos(map.origin.yaw); const s = Math.sin(map.origin.yaw);
    return { x: map.origin.x + c * x - s * y, y: map.origin.y + s * x + c * y };
  }

  function fitMap() {
    if (!map) return;
    const width = map.width * map.resolution; const height = map.height * map.resolution;
    const corners = [mapLocalToWorld(0, 0), mapLocalToWorld(width, 0), mapLocalToWorld(0, height), mapLocalToWorld(width, height)];
    const xs = corners.map((point) => point.x); const ys = corners.map((point) => point.y);
    view.center = mapLocalToWorld(width / 2, height / 2); view.pan = { x: 0, y: 0 }; view.rotation = 0;
    view.scale = Math.max(1, Math.min(10000, .84 * cssWidth / (Math.max(...xs) - Math.min(...xs) || 1), .80 * cssHeight / (Math.max(...ys) - Math.min(...ys) || 1)));
    draw();
  }

  function resizeCanvas() {
    const rect = canvas.getBoundingClientRect();
    const initial = cssWidth <= 1;
    cssWidth = Math.max(1, rect.width); cssHeight = Math.max(1, rect.height);
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    canvas.width = Math.round(cssWidth * dpr); canvas.height = Math.round(cssHeight * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (initial && map) fitMap(); else draw();
  }

  function drawPolyline(points, color, dashed = false, width = 2) {
    const valid = points.filter(finitePoint); if (valid.length < 2) return;
    ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dashed ? [6, 6] : []); ctx.beginPath(); valid.forEach((point, index) => { const p = worldToScreen(point); if (!index) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y); }); ctx.stroke(); ctx.restore();
  }

  function drawArrow(point, color, size, robot = false) {
    const p = worldToScreen(point);
    const end = worldToScreen({ x: point.x + Math.cos(point.yaw || 0), y: point.y + Math.sin(point.yaw || 0) });
    const angle = Math.atan2(end.y - p.y, end.x - p.x);
    ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(angle);
    ctx.beginPath(); ctx.moveTo(size, 0); ctx.lineTo(-size * .7, -size * .65); ctx.lineTo(-size * .35, 0); ctx.lineTo(-size * .7, size * .65); ctx.closePath(); ctx.fillStyle = color; ctx.strokeStyle = "#fff"; ctx.lineWidth = robot ? 2 : 1.5; ctx.fill(); ctx.stroke(); ctx.restore();
  }

  function drawScanOverlays() {
    const now = Date.now();
    if (!scanEnabled || !scanLayer.active(now)) return;
    const data = scanLayer.data;
    if (!data) return;
    // Map-frame points go straight to worldToScreen: the map origin,
    // resolution and rotation are already inside the coordinates.
    if (data.mapTfOk && data.mapPoints.length) {
      ctx.fillStyle = "#0e9bb0";
      for (const point of data.mapPoints) {
        const p = worldToScreen({ x: point[0], y: point[1] });
        if (p.x < -8 || p.y < -8 || p.x > cssWidth + 8 || p.y > cssHeight + 8) continue;
        ctx.fillRect(p.x - 1.2, p.y - 1.2, 2.4, 2.4);
      }
    }
    // Orange preview needs standstill: one TF lookup cannot compensate a
    // scan taken while the base was moving.
    if (draft?.kind === "initial" && data.baseTfOk && data.stationary && data.basePoints.length) {
      ctx.fillStyle = "#e3901f";
      for (const point of RoboCupScan.previewPoints(data.basePoints, draft)) {
        const p = worldToScreen(point);
        if (p.x < -8 || p.y < -8 || p.x > cssWidth + 8 || p.y > cssHeight + 8) continue;
        ctx.fillRect(p.x - 1.4, p.y - 1.4, 2.8, 2.8);
      }
    }
  }

  function draw() {
    if (!ctx) return;
    ctx.clearRect(0, 0, cssWidth, cssHeight);
    ctx.fillStyle = "#e9eff3"; ctx.fillRect(0, 0, cssWidth, cssHeight);
    ctx.fillStyle = "#cad8e2";
    for (let x = 12; x < cssWidth; x += 24) for (let y = 12; y < cssHeight; y += 24) { ctx.beginPath(); ctx.arc(x, y, .7, 0, TAU); ctx.fill(); }
    if (map && bitmap) {
      ctx.save(); ctx.translate(cssWidth / 2 + view.pan.x, cssHeight / 2 + view.pan.y); ctx.scale(view.scale, -view.scale); ctx.rotate(view.rotation); ctx.translate(-view.center.x, -view.center.y);
      ctx.translate(map.origin.x, map.origin.y); ctx.rotate(map.origin.yaw); ctx.scale(map.resolution, map.resolution); ctx.translate(0, map.height); ctx.scale(1, -1); ctx.imageSmoothingEnabled = false; ctx.drawImage(bitmap, 0, 0); ctx.restore();
      const overlaysMatch = mapOverlaysMatch();
      if (overlaysMatch) drawSearchLayers();
      if (overlaysMatch) {
        drawPolyline(taskPoints(), "#37668166", true);
        previewPaths.forEach((path) => drawPolyline(path, "#e5a139", false, 3));
        if (Array.isArray(state?.path)) drawPolyline(state.path, "#12a38d", false, 3);
      }
      drawScanOverlays();
      (overlaysMatch ? waypoints : []).forEach((point, index) => {
        if (!finitePoint(point)) return;
        const p = worldToScreen(point); const selected = selectedId === point.id; const color = point.role === "start" ? "#9274b0" : point.role === "transit" ? "#7696a9" : "#285f87";
        if (selected) { ctx.beginPath(); ctx.arc(p.x, p.y, 17, 0, TAU); ctx.fillStyle = "#008b8525"; ctx.fill(); }
        ctx.beginPath(); ctx.arc(p.x, p.y, 10, 0, TAU); ctx.fillStyle = color; ctx.fill(); ctx.strokeStyle = "#fff"; ctx.lineWidth = 2; ctx.stroke();
        ctx.font = "600 10px 'Segoe UI',sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillStyle = "#fff"; ctx.fillText(point.role === "start" ? "S" : String(index + 1), p.x, p.y + .5);
        const e = worldToScreen({ x: point.x + .6 * Math.cos(point.yaw || 0), y: point.y + .6 * Math.sin(point.yaw || 0) }); const a = Math.atan2(e.y - p.y, e.x - p.x);
        ctx.beginPath(); ctx.moveTo(p.x + Math.cos(a) * 12, p.y + Math.sin(a) * 12); ctx.lineTo(p.x + Math.cos(a) * 22, p.y + Math.sin(a) * 22); ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.stroke();
        ctx.font = "11px 'Microsoft YaHei',sans-serif"; ctx.textAlign = "left"; ctx.fillStyle = "#29495f"; ctx.strokeStyle = "#ffffffed"; ctx.lineWidth = 3; const name = String(point.name || "").slice(0, 15); ctx.strokeText(name, p.x + 15, p.y - 13); ctx.fillText(name, p.x + 15, p.y - 13);
      });
      if (finitePoint(state?.pose)) {
        const p = worldToScreen(state.pose); ctx.beginPath(); ctx.arc(p.x, p.y, 21, 0, TAU); ctx.fillStyle = "#009e8b20"; ctx.fill(); drawArrow(state.pose, state.health?.localization_ready ? "#009a86" : "#c28c29", 14, true);
      }
      if (draft && overlaysMatch && draft.map_id === map.map_id) { const p = worldToScreen(draft); ctx.beginPath(); ctx.arc(p.x, p.y, 20, 0, TAU); ctx.strokeStyle = draft.kind === "initial" ? "#9360be" : "#00a08d"; ctx.setLineDash([4, 4]); ctx.lineWidth = 2; ctx.stroke(); ctx.setLineDash([]); drawArrow(draft, draft.kind === "initial" ? "#9360be" : "#00a08d", 19); }
    }
    const scaleMeters = 80 / view.scale; const power = 10 ** Math.floor(Math.log10(Math.max(scaleMeters, .001))); const scale = Math.max(power, Math.floor(scaleMeters / power) * power);
    $("map-scale").textContent = `${scale < 1 ? scale.toFixed(2) : scale.toFixed(1)} m ≈ ${Math.round(scale * view.scale)} px`;
    $("view-angle").textContent = `视图 ${Math.round(-view.rotation * DEG)}°`;
  }

  function pointerPosition(event) { const rect = canvas.getBoundingClientRect(); return { x: event.clientX - rect.left, y: event.clientY - rect.top }; }
  function distance(a, b) { return Math.hypot(a.x - b.x, a.y - b.y); }
  function midpoint(a, b) { return { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 }; }
  function zoomAt(factor, position) {
    const world = screenToWorld(position); view.scale = Math.max(1, Math.min(1200, view.scale * factor)); const moved = worldToScreen(world); view.pan.x += position.x - moved.x; view.pan.y += position.y - moved.y; draw();
  }

  canvas.addEventListener("pointerdown", (event) => {
    if (event.pointerType === "mouse" && event.button !== 0) return;
    event.preventDefault(); canvas.setPointerCapture(event.pointerId);
    const position = pointerPosition(event); pointers.set(event.pointerId, position);
    if (pointers.size === 2) {
      if (gesture?.kind === "draw") { draft = gesture.previousDraft; selectedId = gesture.previousId; renderDraft(); }
      const [a, b] = Array.from(pointers.values()); gesture = { kind: "pinch", distance: distance(a, b), scale: view.scale, anchor: screenToWorld(midpoint(a, b)) }; return;
    }
    if (pointers.size > 2) return;
    if (tool === "room" && canEdit() && map) {
      const point=screenToWorld(position); roomDraft.push([point.x,point.y]);
      gesture=null; renderSearch(); draw(); return;
    }
    if (tool !== "pan" && canEdit() && map) {
      gesture = { kind: "draw", start: position, previousDraft: draft ? { ...draft } : null, previousId: selectedId };
      const world = screenToWorld(position); selectedId = null; draft = { ...world, yaw: 0, name: $("point-name").value || "", role: $("point-role").value || "goal", kind: tool === "initial" ? "initial" : "waypoint", map_id: activeMapId() };
      renderDraft(); renderWaypoints(); draw();
    } else { gesture = { kind: "pan", start: position, pan: { ...view.pan } }; canvas.classList.add("grabbing"); }
  });
  canvas.addEventListener("pointermove", (event) => {
    const position = pointerPosition(event); const world = screenToWorld(position);
    $("pointer-coordinates").textContent = `map / X ${world.x.toFixed(2)} m · Y ${world.y.toFixed(2)} m`;
    if (!pointers.has(event.pointerId)) return;
    event.preventDefault(); pointers.set(event.pointerId, position);
    if (gesture?.kind === "pinch" && pointers.size >= 2) {
      const [a, b] = Array.from(pointers.values()); const center = midpoint(a, b); view.scale = Math.max(1, Math.min(1200, gesture.scale * distance(a, b) / Math.max(gesture.distance, 1))); const moved = worldToScreen(gesture.anchor); view.pan.x += center.x - moved.x; view.pan.y += center.y - moved.y; draw();
    } else if (gesture?.kind === "pan") { view.pan.x = gesture.pan.x + position.x - gesture.start.x; view.pan.y = gesture.pan.y + position.y - gesture.start.y; draw(); }
    else if (gesture?.kind === "draw" && draft && distance(position, gesture.start) > 5) { const end = screenToWorld(position); draft.yaw = Math.atan2(end.y - draft.y, end.x - draft.x); $("draft-yaw").value = (draft.yaw * DEG).toFixed(0); draw(); }
  });
  function finishPointer(event) {
    const position = pointerPosition(event);
    if (mapOverlaysMatch() && gesture?.kind === "pan" && pointers.size === 1 && distance(position, gesture.start) < 6 && event.type !== "pointercancel") { const point = waypoints.find((item) => distance(worldToScreen(item), position) < 17); if (point) selectWaypoint(point); }
    pointers.delete(event.pointerId);
    if (pointers.size === 1) { const positionLeft = Array.from(pointers.values())[0]; gesture = { kind: "pan", start: positionLeft, pan: { ...view.pan } }; }
    else if (!pointers.size) { gesture = null; canvas.classList.remove("grabbing"); }
  }
  canvas.addEventListener("pointerup", finishPointer); canvas.addEventListener("pointercancel", finishPointer);
  canvas.addEventListener("wheel", (event) => { event.preventDefault(); zoomAt(Math.exp(-event.deltaY * .0015), pointerPosition(event)); }, { passive: false });
  canvas.addEventListener("contextmenu", (event) => event.preventDefault());

  async function releaseLease(value) {
    if (!value) return;
    const identity = { client_id: value.client_id, lease_token: value.lease_token };
    // Dispatch both immediately: a stalled zero-velocity response must not
    // postpone releasing the lease.  Release also stops motion on the server;
    // a late command with this old lease must be rejected there.
    await Promise.allSettled([
      api("/api/teleop", { method: "POST", body: { ...identity, x: 0, y: 0, yaw: 0 }, keepalive: true, allowAuth: false }),
      api("/api/control/release", { method: "POST", body: identity, keepalive: true, allowAuth: false }),
    ]);
  }

  function stopTeleop() {
    driveGeneration += 1;
    clearInterval(driveTimer); driveTimer = null;
    hold = null;
    const previous = lease; lease = null;
    $$("[data-drive]").forEach((button) => button.classList.remove("held"));
    if (previous) void releaseLease(previous);
    renderLocks();
  }

  async function sendTeleop(generation) {
    if (!hold || !lease || generation !== driveGeneration || teleopInFlight) return;
    const current = hold; const identity = lease;
    teleopInFlight = true;
    try { await api("/api/teleop", { method: "POST", body: { client_id: identity.client_id, lease_token: identity.lease_token, ...current.velocity }, allowAuth: false, retryAllowed: () => generation === driveGeneration && Boolean(hold) && lease === identity && motionReady() }); }
    catch (error) { if (generation === driveGeneration) { disarmManual("遥控请求失败"); toast("遥控已停止：" + error.message, true); } }
    finally { teleopInFlight = false; }
  }

  async function startDrive(event, direction, keyboard = false, button = null) {
    event.preventDefault();
    if (!canDrive() || hold) return;
    const velocity = speedSettings.velocity(direction);
    const generation = ++driveGeneration;
    hold = { button, direction, velocity, keyboard, pointerId: event.pointerId };
    if (button) button.classList.add("held");
    if (!keyboard && button) button.setPointerCapture(event.pointerId);
    try {
      const value = await api("/api/control/claim", { method: "POST", body: {}, allowAuth: false, retryAllowed: () => generation === driveGeneration && Boolean(hold) && motionReady() });
      if (value.client_id) { ownLeaseIds.add(value.client_id); if (ownLeaseIds.size > 8) ownLeaseIds.delete(ownLeaseIds.values().next().value); }
      if (generation !== driveGeneration || !hold || document.hidden || !document.hasFocus()) { void releaseLease(value); return; }
      lease = value;
      if (!lease.client_id || !lease.lease_token) throw new Error("控制端未返回有效租约");
      await sendTeleop(generation);
      if (hold && generation === driveGeneration) driveTimer = setInterval(() => void sendTeleop(generation), 100);
      renderLocks();
    } catch (error) { if (generation === driveGeneration) { disarmManual("未取得手动控制"); toast("未取得手动控制：" + error.message, true); } }
  }

  $$("[data-drive]").forEach((button) => {
    button.addEventListener("pointerdown", (event) => { if (hold) { event.preventDefault(); return; } disarmManual("已切换为按住式遥控"); void startDrive(event, button.dataset.drive, false, button); });
    ["pointerup", "pointercancel", "lostpointercapture"].forEach((name) => button.addEventListener(name, () => { if (hold?.button === button) stopTeleop(); }));
    button.addEventListener("contextmenu", (event) => event.preventDefault());
  });
  speedSettings = new RoboCupSpeed.SpeedSettings(() => disarmManual("调速后请重新启用键盘遥控"));
  [["speed-linear", "linear"], ["speed-angular", "angular"]].forEach(([id, axis]) => {
    $(id).addEventListener("input", (event) => {
      speedSettings.choose({ [axis]: Number(event.target.value) }); renderLocks();
    });
  });
  $$("[data-speed-preset]").forEach((button) => button.addEventListener("click", () => {
    speedSettings.preset(button.dataset.speedPreset); renderLocks();
  }));
  keyboard = new RoboCupKeyboard.KeyboardController({
    canDrive: () => canDrive() && !document.hidden && document.hasFocus(),
    onDrive: (direction, event) => { void startDrive(event, direction, true); },
    onStop: () => stopTeleop(), onEmergencyStop: stopAll, onChange: renderKeyboard,
  });
  $("motion-toggle").addEventListener("click", () => void toggleMotion());
  $("keyboard-toggle").addEventListener("click", () => {
    if (keyboard.armed) disarmManual("键盘遥控已关闭");
    else if (!hold) { stopTeleop(); keyboard.arm(); }
  });
  window.addEventListener("keydown", (event) => keyboard.keydown(event), true);
  window.addEventListener("keyup", (event) => {
    if (RoboCupKeyboard.keyCode(event) === "Space" && !RoboCupKeyboard.isEditableEvent(event)) event.preventDefault();
    keyboard.keyup(event);
  }, true);
  document.addEventListener("focusin", (event) => { if (RoboCupKeyboard.isEditableEvent(event)) disarmManual("文字输入时关闭键盘遥控"); });
  $("manual-arm").addEventListener("click", () => disarmManual("已释放手动控制"));
  $("connection-pill").addEventListener("click", () => { disarmManual("重新连接后请重新启用键盘遥控"); accessCancelled = false; token = ""; void poll(); });
  window.addEventListener("blur", () => { disarmManual("页面失焦，请重新启用键盘遥控"); pointers.clear(); gesture = null; canvas.classList.remove("grabbing"); });
  window.addEventListener("pagehide", () => disarmManual("页面已离开"));
  window.addEventListener("offline", () => { connectionOK = false; disarmManual("网络已断开"); renderLocks(); });
  window.addEventListener("online", () => void poll());
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) { disarmManual("页面已隐藏"); scanLayer.invalidate("页面已隐藏，激光已清除"); renderScanStatus(); }
    else void poll();
  });

  $$(".tab").forEach((button) => button.addEventListener("click", () => setTab(button.dataset.tab)));
  $$("[data-tool]").forEach((button) => button.addEventListener("click", () => setTool(button.dataset.tool)));
  $("sidebar-toggle").addEventListener("click", toggleSidebar);
  $("zoom-in").addEventListener("click", () => zoomAt(1.3, { x: cssWidth / 2, y: cssHeight / 2 }));
  $("zoom-out").addEventListener("click", () => zoomAt(1 / 1.3, { x: cssWidth / 2, y: cssHeight / 2 }));
  $("fit-map").addEventListener("click", fitMap);
  $("rotate-map").addEventListener("click", () => { view.rotation = yawNormalized(view.rotation - Math.PI / 12); draw(); });
  $("mapping-start").addEventListener("click", () => { disarmManual("模式或任务已切换"); invalidateScan("模式切换，等待新激光"); void action("/api/mode", { mode: "mapping" }, "已请求建图模式。", () => { lastMapFetch = 0; }); });
  $("mode-idle").addEventListener("click", () => { disarmManual("模式或任务已切换"); invalidateScan("模式切换，等待新激光"); void action("/api/mode", { mode: "idle" }, "已请求空闲模式。"); });
  $("depth-navigation-toggle").addEventListener("change", (event) => { disarmManual("切换避障模式"); void action("/api/navigation-profile", { depth_enabled: event.target.checked }, "避障模式已切换，运动关闭。"); });
  $("navigation-start").addEventListener("click", () => { disarmManual("模式或任务已切换"); invalidateScan("模式切换，等待新激光"); void action("/api/mode", { mode: "navigation" }, "已请求导航模式；请确认初始定位。", () => { lastMapFetch = 0; }); });
  $("map-save").addEventListener("click", () => {
    const name = $("map-name").value.trim();
    if (!name) { $("map-name").focus(); toast("先填写地图名称。", true); return; }
    invalidateScan("保存新地图，等待新激光");
    void action("/api/maps/save", { name }, "地图版本已保存；回到空闲后即可标点。", async () => { await loadMaps(); lastMapFetch = 0; waypointMapId = null; });
  });
  $$(".maps-refresh").forEach((button) => button.addEventListener("click", () => void (async () => { await loadMaps(); await loadWaypoints(); })().catch((error) => toast(error.message, true))));
  $("waypoints-refresh").addEventListener("click", () => void loadWaypoints().then(() => toast("已刷新当前地图点位。")).catch((error) => toast(error.message, true)));
  $("map-select").addEventListener("change", (event) => void selectMap(event.target.value));
  $("new-waypoint").addEventListener("click", () => { clearDraft(); setTool("waypoint"); });
  $("clear-selection").addEventListener("click", clearDraft);
  $("record-pose").addEventListener("click", () => {
    if (!canEdit() || !finitePoint(state?.pose)) return;
    selectedId = null;
    draft = { ...state.pose, yaw: state.pose.yaw || 0, name: "", role: "goal", map_id: activeMapId(), kind: "waypoint" };
    setTool("pan"); renderDraft(); draw(); toast("已取当前位姿作为草稿，命名后保存。");
  });
  $("point-name").addEventListener("input", () => { if (draft) draft.name = $("point-name").value; });
  $("point-role").addEventListener("change", () => { if (draft) draft.role = $("point-role").value; });
  $("point-preset").addEventListener("change", () => {
    if (!draft || !$("point-preset").value) return;
    draft.name = $("point-preset").value;
    draft.role = draft.name === "入口" ? "start" : "goal";
    $("point-name").value = draft.name; $("point-role").value = draft.role;
  });
  $("draft-yaw").addEventListener("input", () => { const value = Number($("draft-yaw").value); if (draft && Number.isFinite(value)) { draft.yaw = yawNormalized(value / DEG); draw(); } });
  $("waypoint-save").addEventListener("click", () => {
    if (!draft || !canEdit()) return;
    const name = $("point-name").value.trim();
    if (!name) { $("point-name").focus(); toast("请为航点命名。", true); return; }
    const body = { map_id: activeMapId(), name, role: $("point-role").value, x: draft.x, y: draft.y, yaw: draft.yaw };
    if (selectedId) body.id = selectedId;
    void action("/api/waypoints", body, "航点已保存，不会启动运动。", async () => { invalidatePreview(); clearDraft(); await loadWaypoints(); });
  });
  $("initial-confirm").addEventListener("click", () => {
    if (!draft || draft.kind !== "initial") return;
    invalidateScan("已重新提交初始位姿，等待新激光");
    void action("/api/initial-pose", { x: draft.x, y: draft.y, yaw: draft.yaw }, "已提交初始位姿，等待定位状态确认。", () => { clearDraft(); setTool("pan"); });
  });
  $("scan-toggle").addEventListener("click", () => {
    scanEnabled = !scanEnabled;
    if (!scanEnabled) scanLayer.invalidate("激光显示已关闭");
    renderScanStatus(); draw();
  });
  $$("[data-nudge]").forEach((button) => button.addEventListener("click", () => {
    if (!draft || draft.kind !== "initial") return;
    const [axis, delta] = String(button.dataset.nudge).split(":");
    draft = RoboCupScan.nudge(draft, axis, Number(delta));
    renderDraft(); draw();
  }));
  $("route-default").addEventListener("click", () => { route = waypoints.filter((point) => point.role === "goal").map((point) => point.id); invalidatePreview(); renderRoute(); renderLocks(); draw(); });
  $("route-preview").addEventListener("click", () => void action("/api/tasks/preview", { map_id: activeMapId(), waypoint_ids: route }, null, (result) => {
    previewPaths = Array.isArray(result.paths) ? result.paths.filter(Array.isArray) : [];
    const issues = (result.issues || []).map((issue) => typeof issue === "string" ? issue : issue.message || JSON.stringify(issue));
    $("preview-result").textContent = (result.valid ? "路线检查通过。" : "路线检查未通过：") + (result.message || issues.join("；")) + " 仅为规划检查，不保证动态无碰撞。";
    toast(result.valid ? "路线检查通过，仅计算路径，未启动运动。" : "路线检查未通过，请查看提示。", !result.valid); draw();
  }));
  $("task-start").addEventListener("click", () => { disarmManual("模式或任务已切换"); void action("/api/tasks/start", { map_id: activeMapId(), waypoint_ids: [...route] }, "已提交自主任务。"); });
  $("task-pause").addEventListener("click", () => void action("/api/tasks/pause", {}, "已请求暂停，等待车端确认。"));
  $("task-resume").addEventListener("click", () => { disarmManual("模式或任务已切换"); void action("/api/tasks/resume", {}, "已请求继续任务。"); });
  $("stop-button").addEventListener("click", stopAll);
  $("logs-export").addEventListener("click", async () => {
    if (logsExporting) return;
    logsExporting = true; $("logs-export").textContent = "正在读取运行日志…"; renderLocks();
    try {
      const result = await api("/api/logs");
      if (!Array.isArray(result.events)) throw new Error("日志接口没有返回有效的events记录，未生成下载。");
      const exportedAt = new Date().toISOString();
      const payload = { ...result, artifact_type: "robocup_console_run_logs", exported_at: exportedAt, console_mode: state?.mode || "unknown", note: "操作台运行日志；不包含地图原图或点位备份，也不构成实车验收结论。" };
      const blob = new Blob([JSON.stringify(payload, null, 2) + "\n"], { type: "application/json;charset=utf-8" });
      const url = URL.createObjectURL(blob);
      const link = document.createElement("a"); link.href = url; link.download = `robocup-${state?.mode || "unknown"}-run-logs-${exportedAt.replace(/[:.]/g, "-")}.json`;
      document.body.append(link); link.click(); link.remove();
      setTimeout(() => URL.revokeObjectURL(url), 1500);
      toast(`已生成${result.events.length}条运行日志，已请求浏览器下载JSON。`);
    } catch (error) { toast("日志未导出：" + error.message, true); }
    finally { logsExporting = false; $("logs-export").textContent = "下载运行日志 JSON"; renderLocks(); }
  });


  let roomDraft = [];
  let searchPointsMap = null;
  let searchPointIds = new Set();
  let searchPointsSignature = "";
  const objectNames = {scissors:"剪刀",orange:"橙子",apple:"苹果",banana:"香蕉",
    cup:"杯子",book:"书本",keyboard:"键盘",mouse:"鼠标"};

  let searchFrameBusy=false;
  async function refreshSearchFrame() {
    if (searchFrameBusy || document.hidden) return;
    searchFrameBusy=true;
    try {
      // api() supplies the access key and authenticates 401 responses.
      const frame=await api("/api/search/frame");
      const valid=frame.image && frame.map_id===activeMapId() && frame.epoch===state?.scan_epoch;
      $("search-camera").hidden=!valid;
      if (valid) $("search-camera").src=frame.image;
      $("search-camera-note").textContent=valid ? "识别画面 · "+frame.age.toFixed(1)+" s 前" : "等待当前地图的识别画面。";
    } catch (_) {
      $("search-camera").hidden=true;
      $("search-camera-note").textContent="识别画面暂不可用。";
    } finally { searchFrameBusy=false; }
  }

  function renderSearch() {
    const search = state?.search || {};
    const rooms = state?.search_rooms || [];
    const busy = ["running", "paused"].includes(search.state);
    if (searchPointsMap !== activeMapId()) {
      searchPointsMap = activeMapId();
      searchPointIds = new Set(waypoints.filter(p => p.role !== "start" && !["入口","出口"].includes(p.name)).map(p => p.id));
      searchPointsSignature = "";
      roomDraft = [];
    }
    const eligible = waypoints.filter(p => p.role !== "start" && !["入口","出口"].includes(p.name));
    const signature = JSON.stringify(eligible.map(p => [p.id,p.name]));
    if (signature !== searchPointsSignature) {
      searchPointsSignature = signature;
      const list = $("search-points"); list.replaceChildren();
      eligible.forEach(point => {
        const label = document.createElement("label");
        const input = document.createElement("input"); input.type = "checkbox";
        input.checked = searchPointIds.has(point.id);
        input.dataset.searchPoint = point.id;
        input.addEventListener("change", () => {
          if (input.checked) searchPointIds.add(point.id); else searchPointIds.delete(point.id);
        });
        label.append(input,document.createTextNode(point.name)); list.append(label);
      });
      if (!eligible.length) list.textContent = "先在地图与点位页录入观察点。";
    }
    $$("[data-search-point]").forEach(input => { input.disabled = busy; });
    $$("[data-search-target], [data-search-quantity]").forEach(input => { input.disabled = busy; });
    const list = $("room-list"); list.replaceChildren();
    rooms.forEach((room,index) => {
      const row = document.createElement("div");
      const name = document.createElement("span"); name.textContent = room.name;
      const button = document.createElement("button"); button.type = "button";
      button.className = "text-button"; button.textContent = "删除"; button.disabled = !canEdit();
      button.addEventListener("click", () => void action("/api/rooms", {
        map_id: activeMapId(), rooms: rooms.filter((_,i) => i !== index)
      }, "区域已删除"));
      row.append(name,button); list.append(row);
    });
    $("room-draft-note").textContent = roomDraft.length ? "已选 "+roomDraft.length+" 个顶点，按顺序连接后保存。" : "沿房间边界逐点点击，至少三个顶点后保存。";
    ["room-draw","room-undo","room-cancel"].forEach(id => { $(id).disabled = !canEdit(); });
    $("room-save").disabled = !canEdit() || roomDraft.length < 3;
    const ready = state?.health?.vision_ready;
    const vision = state?.health?.vision_status;
    $("search-readiness").textContent = ready ? "相机、识别与语音已就绪，确认初始定位后开始。" :
      vision?.reason || "准备寻物后加载相机和YOLO模型。";
    $("search-prepare").disabled = busy || !connectionOK || changingMode();
    $("search-start").disabled = busy || !rooms.length || !motionReady() || !state?.health?.localization_ready || !ready;
    $("search-pause").disabled = search.state !== "running";
    $("search-resume").disabled = search.state !== "paused" || state?.task?.state !== "paused";
    $("search-stop").disabled = !busy;
    const names = {idle:"尚未开始",stopped:"已停止",running:"寻物进行中",paused:"已暂停",
      succeeded:"全部目标已找到",partial:"观察路线已完成，仍有未确认目标",failed:"寻物失败"};
    $("search-state").textContent = (names[search.state] || "尚未开始") + (search.state === "running" ? (search.phase === "observing" ? " · 停车观察与确认" : " · 前往观察点") : "") + (search.reason ? " · " + search.reason : "");
    const results = $("search-results"); results.replaceChildren();
    (search.targets || []).forEach(target => {
      const row = document.createElement("p");
      row.textContent = target.name+"　"+target.found+" / "+target.required;
      results.append(row);
    });
    (search.findings || []).forEach(item => {
      const row = document.createElement("p");
      row.textContent = item.name+" · "+item.room+" · X "+item.x.toFixed(2)+" m / Y "+item.y.toFixed(2)+" m";
      results.append(row);
    });
  }

  function drawSearchLayers() {
    const rooms = state?.search_rooms || [];
    for (const room of rooms) {
      if (!room.vertices?.length) continue;
      ctx.beginPath();
      room.vertices.forEach((vertex,index) => {
        const p = worldToScreen({x:vertex[0],y:vertex[1]});
        if (index) ctx.lineTo(p.x,p.y); else ctx.moveTo(p.x,p.y);
      });
      ctx.closePath(); ctx.fillStyle = "#008b8510"; ctx.fill();
      ctx.strokeStyle = "#008b8566"; ctx.lineWidth = 1; ctx.stroke();
      const x = room.vertices.reduce((n,v) => n+v[0],0)/room.vertices.length;
      const y = room.vertices.reduce((n,v) => n+v[1],0)/room.vertices.length;
      const p = worldToScreen({x,y});
      ctx.fillStyle = "#28665d"; ctx.font = "12px sans-serif"; ctx.textAlign = "center";
      ctx.fillText(room.name,p.x,p.y);
    }
    if (roomDraft.length) {
      ctx.beginPath();
      roomDraft.forEach((v,index) => {
        const p=worldToScreen({x:v[0],y:v[1]});
        if (index) ctx.lineTo(p.x,p.y); else ctx.moveTo(p.x,p.y);
      });
      ctx.strokeStyle="#008b85"; ctx.lineWidth=2; ctx.stroke();
      roomDraft.forEach(v => { const p=worldToScreen({x:v[0],y:v[1]}); ctx.beginPath(); ctx.arc(p.x,p.y,4,0,TAU); ctx.fillStyle="#008b85"; ctx.fill(); });
    }
    if (state?.search?.map_id !== activeMapId()) return;
    (state.search.findings || []).forEach(item => {
      const p=worldToScreen(item);
      ctx.beginPath(); ctx.arc(p.x,p.y,7,0,TAU); ctx.fillStyle="#e3901f"; ctx.fill();
      ctx.fillStyle="#173c56"; ctx.textAlign="left"; ctx.fillText(item.name,p.x+10,p.y-8);
    });
  }

  Object.entries(objectNames).forEach(([label,name]) => {
    const row=document.createElement("label");
    const check=document.createElement("input"); check.type="checkbox"; check.dataset.searchTarget=label;
    const quantity=document.createElement("input"); quantity.type="number"; quantity.min="1"; quantity.max="10"; quantity.value="1";
    quantity.dataset.searchQuantity=label; quantity.setAttribute("aria-label",name+"数量");
    row.append(check,document.createTextNode(name),quantity); $("search-targets").append(row);
  });
  $("room-draw").addEventListener("click", () => {
    if (!canEdit()) return;
    roomDraft=[]; setTool("room"); renderSearch(); draw();
  });
  $("room-undo").addEventListener("click", () => { roomDraft.pop(); renderSearch(); draw(); });
  $("room-cancel").addEventListener("click", () => { roomDraft=[]; setTool("pan"); renderSearch(); draw(); });
  $("room-save").addEventListener("click", () => {
    const name=$("room-name").value.trim();
    if (!name || roomDraft.length<3) { toast("填写区域名称并选取至少三个顶点。",true); return; }
    void action("/api/rooms",{map_id:activeMapId(),rooms:[...(state?.search_rooms || []),{name,vertices:roomDraft}]},
      "区域已保存",() => { roomDraft=[]; setTool("pan"); });
  });
  $("search-prepare").addEventListener("click", () => void action("/api/search/prepare",{},"已准备相机和避障，请等待模型加载并确认初始定位。"));
  $("search-start").addEventListener("click", () => {
    const targets={};
    $$("[data-search-target]").forEach(input => {
      if (input.checked) targets[input.dataset.searchTarget]=Number(document.querySelector('[data-search-quantity="'+input.dataset.searchTarget+'"]').value);
    });
    if (!Object.keys(targets).length || !searchPointIds.size) { toast("请选择目标与观察点。",true); return; }
    void action("/api/search/start",{map_id:activeMapId(),waypoint_ids:[...searchPointIds],targets},"多目标寻物已开始");
  });
  $("search-pause").addEventListener("click", () => void action("/api/tasks/pause",{},"寻物已请求暂停"));
  $("search-resume").addEventListener("click", () => void action("/api/tasks/resume",{},"寻物已继续"));
  $("search-stop").addEventListener("click", () => void action("/api/tasks/stop",{},"寻物已停止"));

  new ResizeObserver(resizeCanvas).observe($("canvas-wrap"));
  new ResizeObserver(() => document.documentElement.style.setProperty("--chrome-height", $("sticky-chrome").getBoundingClientRect().height + "px")).observe($("sticky-chrome"));
  resizeCanvas();
  renderDraft(); renderLocks(); renderScanStatus();
  void poll();
  setInterval(() => void poll(), 1000);
  setInterval(() => void scanTick(), 250);
})();
