(() => {
  const $ = id => document.getElementById(id);

  const commandConfig = {
    ready: {
      name: "进入准备姿态",
      path: "/panel/ready"
    },
    start: {
      name: "启动策略",
      path: "/panel/start"
    },
    emergency: {
      name: "紧急停止",
      path: "/panel/emergency-stop"
    }
  };

  const phaseLabels = {
    booting: "正在启动",
    waiting_mocap_body_data: "等待身体动捕数据",
    waiting_mocap_hands_data: "等待手部动捕数据",
    switching_debug_mode: "正在切换 Debug 模式",
    waiting_robot_state: "等待机器人状态",
    waiting_ready_pose_signal: "等待准备姿态命令",
    moving_hands_to_safe_pose: "灵巧手移动至安全位置",
    moving_to_default_pose: "正在进入准备姿态",
    waiting_start_signal: "等待启动策略命令",
    policy_running: "策略运行中",
    stopping: "正在停止",
    stopped: "已停止",
    fault: "运行故障"
  };

  const phaseKeys = {
    "Waiting for mocap body data": "waiting_mocap_body_data",
    "Waiting for mocap hands data": "waiting_mocap_hands_data",
    "Switching to Debug mode": "switching_debug_mode",
    "Waiting for robot lowstate data": "waiting_robot_state",
    "Waiting for ready pose signal": "waiting_ready_pose_signal",
    "Moving hands to safe pose": "moving_hands_to_safe_pose",
    "Moving robot to ready pose": "moving_to_default_pose",
    "Waiting for start signal": "waiting_start_signal",
    "Policy is running": "policy_running",
    Stopping: "stopping",
    Stopped: "stopped",
    Fault: "fault"
  };

  const sourceLabels = {
    none: "未选择",
    internal: "本地动捕",
    external: "外部动捕"
  };

  const robotStateLabels = {
    none_mode: "无模式",
    init_mode: "初始化模式",
    disable_mode: "零力矩模式",
    damp_mode: "阻尼模式",
    zero_mode: "回零模式",
    loco_mode: "运控模式",
    gae_mode: "GAE 模式",
    debug_mode: "调试模式",
    error_mode: "故障模式",
    maintain_mode: "维护模式",
    squat_mode: "半蹲模式",
    unknown: "未知状态"
  };

  const skeletonEdges = {
    Cyborg15v1: [
      [0, 1], [1, 2], [2, 3], [3, 4],
      [0, 5], [5, 6], [6, 7], [7, 8],
      [0, 9], [9, 10], [10, 11],
      [0, 12], [12, 13], [13, 14],
      [1, 5], [9, 12]
    ],
    Cyborg23v1: [
      [0, 1], [1, 2], [2, 3], [3, 4],
      [0, 5], [5, 6], [6, 7], [7, 8],
      [0, 9], [9, 10], [10, 11], [11, 12],
      [9, 13], [13, 14], [14, 15], [15, 16],
      [9, 17], [17, 18], [18, 19], [19, 20],
      [12, 21], [12, 22]
    ]
  };

  let connected = false;
  let pollTimer = null;
  let mocapPollTimer = null;
  let requestInFlight = false;
  let mocapRequestInFlight = false;
  let lastFailureMessage = "";
  let lastFailureLogTime = 0;
  let currentPhase = "";
  let currentTaskName = "";
  let currentMocapSource = "none";
  const mocapSourceLive = { external: false, internal: false };
  const pendingCommands = new Set();

  const viewers = {
    external: createMocapViewer($("externalCanvas"), "外部动捕"),
    internal: createMocapViewer($("internalCanvas"), "本地动捕")
  };

  function requestHeaders() {
    const token = $("accessToken").value.trim();
    return token ? { Authorization: `Bearer ${token}` } : {};
  }

  async function request(path, options = {}) {
    const response = await fetch(path, {
      ...options,
      headers: {
        ...requestHeaders(),
        ...(options.headers || {})
      },
      cache: "no-store"
    });

    let body = {};
    try {
      body = await response.json();
    } catch (_) {
      body = {};
    }

    if (!response.ok) {
      throw new Error(body.message || `HTTP ${response.status}`);
    }

    return body;
  }

  function setConnection(state, text) {
    const badge = $("connectionBadge");
    badge.className = `connection-badge ${state}`;
    $("connectionText").textContent = text;
    connected = state === "online";
    updateCommandAvailability();
    updateMocapSourceControls();
  }

  function normalizePhase(phase) {
    return phaseKeys[phase] || phase || "";
  }

  function updateMocapSourceControls() {
    const mocapTaskActive = connected
      && ["waiting_start_signal", "policy_running"].includes(currentPhase)
      && currentTaskName.toLowerCase().includes("mocap");

    document.querySelectorAll("[data-mocap-source]").forEach(button => {
      const source = button.dataset.mocapSource;
      const active = source === currentMocapSource;
      button.classList.toggle("is-active", active);
      button.disabled = active || !mocapTaskActive || !mocapSourceLive[source];
      button.textContent = active
        ? source === "external" ? "外部动捕 · 当前" : "本地动捕 · 当前"
        : source === "external" ? "切换到外部动捕" : "切换到本地动捕";
    });

    document.querySelectorAll(".mocap-card[data-source]").forEach(card => {
      card.classList.toggle("is-active-source", card.dataset.source === currentMocapSource);
    });
  }

  function updateCommandAvailability() {
    const readyAllowed = connected && currentPhase === "waiting_ready_pose_signal";
    const startAllowed = connected && currentPhase === "waiting_start_signal";
    const emergencyAllowed = connected && [
      "waiting_ready_pose_signal",
      "moving_hands_to_safe_pose",
      "moving_to_default_pose",
      "waiting_start_signal",
      "policy_running"
    ].includes(currentPhase);
    const availability = {
      ready: readyAllowed,
      start: startAllowed,
      emergency: emergencyAllowed
    };

    document.querySelectorAll("[data-command]").forEach(button => {
      const allowed = Boolean(availability[button.dataset.command])
        && !pendingCommands.has(button.dataset.command);
      button.disabled = !allowed;
      button.classList.toggle("is-available", allowed);
      button.title = allowed ? "当前阶段允许发送" : "当前运行阶段不可发送此命令";
    });
  }

  function addLog(message, type = "") {
    const item = document.createElement("li");
    const time = document.createElement("time");
    const text = document.createElement("span");
    time.textContent = new Date().toLocaleTimeString("zh-CN", { hour12: false });
    text.textContent = message;
    if (type) text.className = type;
    item.append(time, text);

    const log = $("eventLog");
    log.prepend(item);
    while (log.children.length > 60) log.lastElementChild.remove();
  }

  function display(value, fallback = "--") {
    if (value === undefined || value === null || value === "") return fallback;
    return String(value);
  }

  function setEnabledBadge(element, enabled) {
    element.textContent = enabled ? "已启用" : "未启用";
    element.className = `mini-state ${enabled ? "online" : "offline"}`;
  }

  function renderRobotState(state) {
    const available = Boolean(state.available);
    const stateName = state.name || "unknown";
    const stateDisplayName = robotStateLabels[stateName] || display(stateName);
    const stateBadge = $("robotState");

    stateBadge.textContent = available
      ? stateDisplayName
      : "未收到";
    stateBadge.className = `mini-state ${available
      ? stateName === "error_mode" ? "error" : "online"
      : "offline"}`;
    $("robotStateName").textContent = available ? stateDisplayName : "--";
    $("robotStateCode").textContent = available ? display(state.code) : "--";
  }

  function renderRuntime(body) {
    const runtime = body.runtime || body;
    const runtimeInfo = runtime.runtime_info || {};
    const hardware = runtime.hardware_info || {};
    const mocap = runtime.mocap_info || {};
    const robot = hardware.robot || {};
    const hands = hardware.hands || {};
    const gimbal = hardware.head_gimbal || {};

    const nextPhase = normalizePhase(runtimeInfo.phase);
    if (currentPhase && nextPhase !== currentPhase) pendingCommands.clear();
    currentPhase = nextPhase;
    currentTaskName = runtimeInfo.current_task || "";
    currentMocapSource = runtimeInfo.active_mocap_source || "none";
    updateCommandAvailability();
    updateMocapSourceControls();

    $("phase").textContent = phaseLabels[currentPhase] || display(runtimeInfo.phase);
    $("phaseHint").textContent = display(runtimeInfo.phase, "等待 Runtime 数据");
    $("currentTask").textContent = display(runtimeInfo.current_task);
    $("mode").textContent = `模式 ${display(runtimeInfo.mode)}`;
    $("device").textContent = display(runtimeInfo.device);
    $("engine").textContent = `引擎 ${display(runtimeInfo.engine)}`;
    $("latency").textContent = Number.isFinite(Number(runtimeInfo.avg_latency_ms))
      ? Number(runtimeInfo.avg_latency_ms).toFixed(2)
      : "--";
    $("precision").textContent = `精度 ${display(runtimeInfo.precision)}`;

    renderRobotState(robot.current_state || {});
    $("robotType").textContent = display(robot.robot_type);
    $("robotId").textContent = display(robot.robot_id);

    setEnabledBadge($("handsState"), Boolean(hands.enable));
    $("handsType").textContent = display(hands.hands_type);
    const leftDof = Number(hands.left_hand_num_dof || 0);
    const rightDof = Number(hands.right_hand_num_dof || 0);
    $("handsDof").textContent = hands.enable ? `${leftDof} + ${rightDof}` : "--";

    setEnabledBadge($("gimbalState"), Boolean(gimbal.enable));
    $("gimbalType").textContent = display(gimbal.gimbal_type);
    $("gimbalId").textContent = display(gimbal.gimbal_id);

    $("activeSource").textContent = sourceLabels[runtimeInfo.active_mocap_source]
      || display(runtimeInfo.active_mocap_source);
    $("mocapVersion").textContent = display(mocap.mocap_msg_version);
    $("boneVersion").textContent = display(mocap.bone_version);

    renderMocapSource("external", mocap.external_mocap || {}, mocap.bone_version);
    renderMocapSource("internal", mocap.internal_mocap || {}, mocap.bone_version);

    $("lastUpdated").textContent = `最后更新：${new Date().toLocaleTimeString("zh-CN", { hour12: false })}`;
  }

  function normalizeFrame(source, fallbackBoneVersion) {
    const frame = source.frame || source.latest_frame || source;
    const rawPoints = frame.points;
    if (!Array.isArray(rawPoints)) return null;

    const points = rawPoints.map((point, index) => {
      if (Array.isArray(point)) {
        return {
          index,
          x: Number(point[0]) || 0,
          y: Number(point[1]) || 0,
          z: Number(point[2]) || 0,
          w: Number(point[3]) || 1,
          qx: Number(point[4]) || 0,
          qy: Number(point[5]) || 0,
          qz: Number(point[6]) || 0
        };
      }

      return {
        index: point.index ?? index,
        x: Number(point.x) || 0,
        y: Number(point.y) || 0,
        z: Number(point.z) || 0,
        w: Number(point.w) || 1,
        qx: Number(point.qx) || 0,
        qy: Number(point.qy) || 0,
        qz: Number(point.qz) || 0
      };
    });

    return {
      points,
      fps: frame.fps,
      boneVersion: frame.bone_version || fallbackBoneVersion || ""
    };
  }

  function renderMocapSource(name, source, fallbackBoneVersion) {
    const connectedNow = Boolean(source.connected);
    const state = $(`${name}State`);
    state.className = `source-state ${connectedNow ? "online" : "offline"}`;
    state.innerHTML = `<i></i>${connectedNow ? "已连接" : "未连接"}`;
    $(`${name}Topic`).textContent = display(source.mocap_dds_topic);
    $(`${name}Domain`).textContent = display(source.mocap_domain_id);

    const frame = normalizeFrame(source, fallbackBoneVersion);
    $(`${name}Fps`).textContent = frame && Number.isFinite(Number(frame.fps))
      ? Number(frame.fps).toFixed(1)
      : "--";
    $(`${name}PointCount`).textContent = frame ? frame.points.length : "--";
    viewers[name].setFrame(frame, connectedNow);
  }

  function renderMocapFrame(name, source) {
    const frame = normalizeFrame(source);
    const live = Boolean(source.live);
    mocapSourceLive[name] = live;
    const state = $(`${name}State`);
    state.className = `source-state ${live ? "online" : "offline"}`;
    state.innerHTML = `<i></i>${live ? "实时" : source.available ? "数据超时" : "未收到数据"}`;
    $(`${name}Fps`).textContent = frame && Number.isFinite(Number(frame.fps))
      ? Number(frame.fps).toFixed(1)
      : "--";
    $(`${name}PointCount`).textContent = frame ? frame.points.length : "--";
    viewers[name].setFrame(frame, live);
    updateMocapSourceControls();
  }

  async function selectMocapSource(source) {
    const label = source === "external" ? "外部动捕" : "本地动捕";
    document.querySelectorAll("[data-mocap-source]").forEach(button => {
      button.disabled = true;
    });
    addLog(`正在切换到：${label}`);

    try {
      await request(`/panel/mocap/source/${source}`, { method: "POST" });
      addLog(`切换 ${label} 请求已发送`, "success");
      window.setTimeout(refreshRuntime, 120);
    } catch (error) {
      addLog(`切换 ${label} 失败：${error.message}`, "error");
      updateMocapSourceControls();
    }
  }

  async function refreshRuntime(logFailure = false) {
    if (requestInFlight) return;
    requestInFlight = true;
    try {
      const body = await request("/panel/status");
      renderRuntime(body);
      setConnection("online", "机器人在线");
      lastFailureMessage = "";
    } catch (error) {
      setConnection("offline", "连接失败");
      const now = Date.now();
      if (logFailure || error.message !== lastFailureMessage || now - lastFailureLogTime > 10000) {
        addLog(`Runtime 获取失败：${error.message}`, "error");
        lastFailureMessage = error.message;
        lastFailureLogTime = now;
      }
    } finally {
      requestInFlight = false;
    }
  }

  async function refreshMocap() {
    if (mocapRequestInFlight) return;
    mocapRequestInFlight = true;
    try {
      const body = await request("/panel/mocap");
      const frames = body.frames || body;
      renderMocapFrame("external", frames.external || {});
      renderMocapFrame("internal", frames.internal || {});
    } catch (_) {
      // Runtime 连接状态负责统一提示，避免高频动捕请求重复写日志。
    } finally {
      mocapRequestInFlight = false;
    }
  }

  async function connect() {
    const button = $("connectButton");
    button.disabled = true;
    setConnection("connecting", "正在连接");

    localStorage.setItem("panel-access-token", $("accessToken").value.trim());

    try {
      await request("/panel/ping");
      const body = await request("/panel/status");
      renderRuntime(body);
      setConnection("online", "机器人在线");
      addLog("已连接机器人控制面板", "success");
      startPolling();
      refreshMocap();
    } catch (error) {
      setConnection("offline", "连接失败");
      addLog(`连接失败：${error.message}`, "error");
    } finally {
      button.disabled = false;
    }
  }

  function startPolling() {
    clearInterval(pollTimer);
    clearInterval(mocapPollTimer);
    pollTimer = setInterval(() => {
      if (!document.hidden) refreshRuntime();
    }, 1000);
    mocapPollTimer = setInterval(() => {
      if (!document.hidden) refreshMocap();
    }, 50);
  }

  async function sendCommand(command) {
    const config = commandConfig[command];
    const button = document.querySelector(`[data-command="${command}"]`);
    if (!config || !button) return;

    if (command === "emergency" && !window.confirm("确认向机器人发送紧急停止命令？")) return;

    button.disabled = true;
    button.classList.remove("is-available");
    addLog(`正在发送：${config.name}`);
    try {
      await request(config.path, { method: "POST" });
      pendingCommands.add(command);
      addLog(`${config.name}已发送`, "success");
      await refreshRuntime();
    } catch (error) {
      pendingCommands.delete(command);
      addLog(`${config.name}发送失败：${error.message}`, "error");
    } finally {
      updateCommandAvailability();
    }
  }

  function createMocapViewer(canvas, title) {
    const context = canvas.getContext("2d");
    let frame = null;
    let sourceConnected = false;
    let yaw = -0.72;
    let pitch = 0.34;
    let zoom = 1;
    let drag = null;
    let hoverIndex = -1;
    let hitPoints = [];
    let showAxes = false;

    function reset() {
      yaw = -0.72;
      pitch = 0.34;
      zoom = 1;
      draw();
    }

    function resize() {
      const rect = canvas.getBoundingClientRect();
      const dpr = Math.max(1, window.devicePixelRatio || 1);
      const width = Math.max(1, Math.round(rect.width * dpr));
      const height = Math.max(1, Math.round(rect.height * dpr));
      if (canvas.width !== width || canvas.height !== height) {
        canvas.width = width;
        canvas.height = height;
      }
      context.setTransform(dpr, 0, 0, dpr, 0, 0);
      draw();
    }

    function project(point, centerZ, scale, width, height) {
      const cosYaw = Math.cos(yaw);
      const sinYaw = Math.sin(yaw);
      const cosPitch = Math.cos(pitch);
      const sinPitch = Math.sin(pitch);
      const horizontal = cosYaw * point.x - sinYaw * point.y;
      const forward = sinYaw * point.x + cosYaw * point.y;
      const heightValue = point.z - centerZ;
      const vertical = cosPitch * heightValue - sinPitch * forward;
      const depth = sinPitch * heightValue + cosPitch * forward;
      return {
        x: width * 0.5 + horizontal * scale,
        y: height * 0.57 - vertical * scale,
        depth
      };
    }

    function drawLine(from, to, color, width = 1) {
      context.strokeStyle = color;
      context.lineWidth = width;
      context.beginPath();
      context.moveTo(from.x, from.y);
      context.lineTo(to.x, to.y);
      context.stroke();
    }

    function rotateByQuaternion(point, vector) {
      let w = Number(point.w) || 0;
      let x = Number(point.qx) || 0;
      let y = Number(point.qy) || 0;
      let z = Number(point.qz) || 0;
      const norm = Math.hypot(w, x, y, z);
      if (norm < 1e-8) return vector;
      w /= norm;
      x /= norm;
      y /= norm;
      z /= norm;
      const tx = 2 * (y * vector.z - z * vector.y);
      const ty = 2 * (z * vector.x - x * vector.z);
      const tz = 2 * (x * vector.y - y * vector.x);
      return {
        x: vector.x + w * tx + (y * tz - z * ty),
        y: vector.y + w * ty + (z * tx - x * tz),
        z: vector.z + w * tz + (x * ty - y * tx)
      };
    }

    function drawGrid(projectPoint, range) {
      const step = range > 2.5 ? 0.5 : 0.25;
      for (let value = -range; value <= range + 0.001; value += step) {
        const major = Math.abs(value % 1) < 0.01;
        const color = major ? "rgba(111, 157, 139, 0.18)" : "rgba(111, 157, 139, 0.08)";
        drawLine(
          projectPoint({ x: value, y: -range, z: 0 }),
          projectPoint({ x: value, y: range, z: 0 }),
          color
        );
        drawLine(
          projectPoint({ x: -range, y: value, z: 0 }),
          projectPoint({ x: range, y: value, z: 0 }),
          color
        );
      }

      const origin = projectPoint({ x: 0, y: 0, z: 0 });
      const axes = [
        { end: { x: 0.28, y: 0, z: 0 }, color: "#ff655f", label: "X" },
        { end: { x: 0, y: 0.28, z: 0 }, color: "#4ade80", label: "Y" },
        { end: { x: 0, y: 0, z: 0.28 }, color: "#5ba8ff", label: "Z" }
      ];
      for (const axis of axes) {
        const end = projectPoint(axis.end);
        drawLine(origin, end, axis.color, 2);
        context.fillStyle = axis.color;
        context.font = "600 9px ui-monospace, SFMono-Regular, Menlo, monospace";
        context.fillText(axis.label, end.x + 4, end.y - 3);
      }
    }

    function drawBackground(width, height) {
      const gradient = context.createRadialGradient(
        width * 0.5,
        height * 0.42,
        10,
        width * 0.5,
        height * 0.5,
        Math.max(width, height) * 0.72
      );
      gradient.addColorStop(0, "#0b211a");
      gradient.addColorStop(1, "#040b09");
      context.fillStyle = gradient;
      context.fillRect(0, 0, width, height);

      context.strokeStyle = "rgba(119, 181, 157, 0.04)";
      for (let y = 0; y < height; y += 4) {
        context.beginPath();
        context.moveTo(0, y + 0.5);
        context.lineTo(width, y + 0.5);
        context.stroke();
      }
    }

    function drawEmpty(width, height) {
      context.fillStyle = sourceConnected ? "#a9bbb4" : "#687b74";
      context.font = "600 13px Inter, system-ui, sans-serif";
      context.textAlign = "center";
      context.fillText(sourceConnected ? "已连接，等待 HTTP 返回动捕点数据" : `等待${title}连接`, width / 2, height / 2 - 4);
      context.fillStyle = "#60736b";
      context.font = "11px ui-monospace, SFMono-Regular, Menlo, monospace";
      context.fillText("xyz + wxyz", width / 2, height / 2 + 20);
    }

    function draw() {
      const rect = canvas.getBoundingClientRect();
      const width = rect.width;
      const height = rect.height;
      if (width < 2 || height < 2) return;

      context.clearRect(0, 0, width, height);
      drawBackground(width, height);
      hitPoints = [];

      if (!frame || !frame.points.length) {
        drawEmpty(width, height);
        return;
      }

      const points = frame.points;
      const root = points[0] || { x: 0, y: 0, z: 0 };
      const floorZ = Math.min(...points.map(point => point.z));
      const displayPoints = points.map(point => ({
        x: point.x - root.x,
        y: -(point.y - root.y),
        z: point.z - floorZ,
        raw: point
      }));
      const xValues = displayPoints.map(point => point.x);
      const yValues = displayPoints.map(point => point.y);
      const zValues = displayPoints.map(point => point.z);
      const span = Math.max(
        0.8,
        Math.max(...xValues) - Math.min(...xValues),
        Math.max(...yValues) - Math.min(...yValues),
        Math.max(...zValues) - Math.min(...zValues)
      );
      const centerZ = (Math.max(...zValues) + Math.min(...zValues)) * 0.5;
      const scale = Math.min(width * 0.66, height * 0.72) / span * zoom;
      const projectPoint = point => project(point, centerZ, scale, width, height);
      const projected = displayPoints.map(projectPoint);
      const edges = skeletonEdges[frame.boneVersion] || [];
      const gridRange = Math.max(1.25, Math.ceil(span * 1.3 * 2) / 2);

      drawGrid(projectPoint, gridRange);

      if (frame.boneVersion === "Cyborg15v1" && projected.length >= 15) {
        const torso = [projected[1], projected[5], projected[12], projected[9]];
        context.beginPath();
        context.moveTo(torso[0].x, torso[0].y);
        torso.slice(1).forEach(point => context.lineTo(point.x, point.y));
        context.closePath();
        context.fillStyle = "rgba(40, 111, 88, 0.16)";
        context.fill();
      }

      context.lineCap = "round";
      const sortedEdges = edges
        .filter(([from, to]) => projected[from] && projected[to])
        .sort(([aFrom, aTo], [bFrom, bTo]) =>
          (projected[aFrom].depth + projected[aTo].depth)
          - (projected[bFrom].depth + projected[bTo].depth));
      for (const [from, to] of sortedEdges) {
        if (!projected[from] || !projected[to]) continue;
        drawLine(projected[from], projected[to], "rgba(0, 0, 0, 0.4)", 7);
        drawLine(projected[from], projected[to], "rgba(87, 211, 193, 0.82)", 3.5);
      }

      if (showAxes) {
        const axisLength = span * 0.08;
        const axes = [
          { vector: { x: axisLength, y: 0, z: 0 }, color: "rgba(255, 101, 95, 0.9)" },
          { vector: { x: 0, y: axisLength, z: 0 }, color: "rgba(74, 222, 128, 0.9)" },
          { vector: { x: 0, y: 0, z: axisLength }, color: "rgba(91, 168, 255, 0.9)" }
        ];
        displayPoints.forEach((point, index) => {
          for (const axis of axes) {
            const rotated = rotateByQuaternion(point.raw, axis.vector);
            const end = projectPoint({
              x: point.x + rotated.x,
              y: point.y - rotated.y,
              z: point.z + rotated.z
            });
            drawLine(projected[index], end, axis.color, 1.5);
          }
        });
      }

      const sorted = projected
        .map((point, index) => ({ ...point, index }))
        .sort((a, b) => a.depth - b.depth);
      for (const point of sorted) {
        const radius = point.index === 0 ? 5.5 : point.index === hoverIndex ? 5 : 3.8;
        context.shadowColor = point.index === 0 ? "#f5c451" : "#4ade80";
        context.shadowBlur = point.index === hoverIndex ? 14 : 7;
        context.fillStyle = point.index === 0 ? "#f5c451" : "#62e995";
        context.beginPath();
        context.arc(point.x, point.y, radius, 0, Math.PI * 2);
        context.fill();
        context.shadowBlur = 0;
        hitPoints.push(point);
      }

      if (hoverIndex >= 0 && points[hoverIndex] && projected[hoverIndex]) {
        const value = points[hoverIndex];
        const screen = projected[hoverIndex];
        const label = `#${hoverIndex}  ${value.x.toFixed(3)}, ${value.y.toFixed(3)}, ${value.z.toFixed(3)}`;
        context.font = "10px ui-monospace, SFMono-Regular, Menlo, monospace";
        const labelWidth = context.measureText(label).width + 14;
        const labelX = Math.min(width - labelWidth - 8, screen.x + 10);
        const labelY = Math.max(30, screen.y - 12);
        context.fillStyle = "rgba(4, 13, 10, 0.9)";
        context.fillRect(labelX, labelY - 17, labelWidth, 23);
        context.strokeStyle = "rgba(74, 222, 128, 0.35)";
        context.strokeRect(labelX, labelY - 17, labelWidth, 23);
        context.fillStyle = "#dff8eb";
        context.fillText(label, labelX + 7, labelY - 2);
      }

      context.fillStyle = "rgba(237, 247, 242, 0.7)";
      context.font = "11px ui-monospace, SFMono-Regular, Menlo, monospace";
      context.textAlign = "left";
      context.fillText(`${points.length} POINTS  ·  ${frame.boneVersion || "UNKNOWN"}  ·  ${Number(frame.fps || 0).toFixed(1)} FPS`, 12, 20);
      context.fillStyle = "rgba(151, 177, 166, 0.62)";
      context.textAlign = "right";
      context.fillText("拖拽旋转 · 滚轮缩放 · 双击复位", width - 12, height - 12);
    }

    canvas.addEventListener("pointerdown", event => {
      if (event.button !== 0) return;
      drag = { x: event.clientX, y: event.clientY, yaw, pitch };
      canvas.setPointerCapture?.(event.pointerId);
    });

    canvas.addEventListener("pointermove", event => {
      if (drag) {
        yaw = drag.yaw - (event.clientX - drag.x) * 0.008;
        pitch = Math.max(-1.1, Math.min(1.1, drag.pitch + (event.clientY - drag.y) * 0.008));
        draw();
        return;
      }

      const rect = canvas.getBoundingClientRect();
      const x = event.clientX - rect.left;
      const y = event.clientY - rect.top;
      let nextHover = -1;
      let nearest = 12;
      for (const point of hitPoints) {
        const distance = Math.hypot(point.x - x, point.y - y);
        if (distance < nearest) {
          nearest = distance;
          nextHover = point.index;
        }
      }
      if (nextHover !== hoverIndex) {
        hoverIndex = nextHover;
        draw();
      }
    });

    const endDrag = event => {
      drag = null;
      if (event && canvas.hasPointerCapture?.(event.pointerId)) {
        canvas.releasePointerCapture(event.pointerId);
      }
    };
    canvas.addEventListener("pointerup", endDrag);
    canvas.addEventListener("pointercancel", endDrag);
    canvas.addEventListener("pointerleave", () => {
      if (!drag && hoverIndex !== -1) {
        hoverIndex = -1;
        draw();
      }
    });
    canvas.addEventListener("wheel", event => {
      event.preventDefault();
      zoom = Math.max(0.55, Math.min(3.2, zoom * Math.exp(-event.deltaY * 0.001)));
      draw();
    }, { passive: false });
    canvas.addEventListener("dblclick", reset);

    window.addEventListener("resize", resize);

    return {
      setFrame(nextFrame, isConnected) {
        if (nextFrame) frame = nextFrame;
        sourceConnected = isConnected;
        resize();
      },
      resize,
      reset,
      toggleAxes() {
        showAxes = !showAxes;
        draw();
        return showAxes;
      }
    };
  }

  $("connectButton").addEventListener("click", connect);
  $("accessToken").addEventListener("keydown", event => {
    if (event.key === "Enter") connect();
  });
  $("clearLogButton").addEventListener("click", () => {
    $("eventLog").replaceChildren();
  });

  document.querySelectorAll("[data-command]").forEach(button => {
    button.addEventListener("click", () => sendCommand(button.dataset.command));
  });

  document.querySelectorAll("[data-viewer-reset]").forEach(button => {
    button.addEventListener("click", () => viewers[button.dataset.viewerReset]?.reset());
  });

  document.querySelectorAll("[data-viewer-axes]").forEach(button => {
    button.addEventListener("click", () => {
      const enabled = viewers[button.dataset.viewerAxes]?.toggleAxes();
      button.textContent = enabled ? "隐藏坐标轴" : "显示坐标轴";
    });
  });

  document.querySelectorAll("[data-mocap-source]").forEach(button => {
    button.addEventListener("click", () => selectMocapSource(button.dataset.mocapSource));
  });

  document.addEventListener("visibilitychange", () => {
    if (!document.hidden && connected) {
      refreshRuntime();
      refreshMocap();
    }
  });

  const savedToken = localStorage.getItem("panel-access-token");
  $("gatewayUrl").value = window.location.origin;
  if (savedToken) $("accessToken").value = savedToken;

  Object.values(viewers).forEach(viewer => viewer.resize());
  connect();
})();

