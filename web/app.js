import init, { WasmSim } from './pkg/dbd_wasm.js';
import {
  Renderer,
  chassisToWorld,
  mat4LookAt,
  mat4Mul,
  mat4Perspective,
  quatRotate,
} from './renderer.js';

const SLOT_LABELS = [
  'LEFT BULKHEAD',
  'LEFT DASH',
  'CENTER CONSOLE',
  'RIGHT DASH',
  'OVERHEAD RAIL',
];

const MODULE_LABELS = {
  workbench: '1:10 HOLO-BENCH',
  radar_hex: 'COMPROMISE HEX',
  biostasis_pod: 'BIOSTASIS TANK',
  panic_box: 'QUICKLOAD LEVER',
  empty: '— OPEN RAIL —',
};

const TOOL_HINTS = {
  move: 'DRAG NODE: Left-drag any gold node on X/Z (hold Shift while dragging to raise stilts or slam height!).',
  extrude: 'PULL TUBE: Drag from any gold node to weld a 0.25m steel beam — triangulate glowing red cantilevers so they stop sagging!',
  wheel: '3D WHEEL: Click any frame node to bolt on or cycle Small → Standard → Monster 3D cylinder-torus tires.',
  suspension: 'SUSPENSION LINKAGE: Click any wheel to cycle COILOVER (cyan) → TRAILING ARM (orange anti-squat) → SOLID LIVE AXLE + ARB (red)!',
  tire: '3D TIRE CARCASS: Click any wheel to toggle PNEUMATIC BALLOON (cushions curbs, high grip) ↔ SOLID SCRAP RIM (stiff, hammers frame stress)!',
  track: 'TRACK BELT: Click Wheel 1, then Wheel 2 on the same side to wrap/unwrap a shared Tank Track!',
  cab: 'MOVE BIOSTASIS CAB: Click any frame node to relocate your sealed cockpit (roof stilts, nose cab-over, sidecar!).',
  motor: 'MOTOR: Click a frame node to bolt on (or remove) a scrap V-twin Motor block.',
  weight: '200KG SLAB: Click a frame node to bolt on (or remove) a 200 kg ballast slab to shift CoM and test beam bending!',
  chain: 'DRIVE CHAIN: Click a green Motor block, then click any Wheel/Sprocket to wire power!',
  steer: 'STEER ROD: Click any unwrapped Wheel to attach a Steering Tie-Rod (2nd click inverts for 4WS counter-steer, 3rd removes).',
  delete: 'STRIP / CUT: Click a node once to strip its wheel/organ; click a bare node to cut it and its tubes.',
};

async function boot() {
  await init();
  const sim = new WasmSim();

  const canvas = document.getElementById('glCanvas');
  const renderer = new Renderer(canvas, sim);

  const btnModeToggle = document.getElementById('btnModeToggle');
  const btnCamera = document.getElementById('btnCamera');
  const btnEnterVR = document.getElementById('btnEnterVR');
  const gamepadBadge = document.getElementById('gamepadBadge');
  const chkSymmetry = document.getElementById('chkSymmetry');
  const btnUndo = document.getElementById('btnUndo');
  const btnQuicksave = document.getElementById('btnQuicksave');
  const btnQuickload = document.getElementById('btnQuickload');
  const btnResetBay = document.getElementById('btnResetBay');
  const verdictBanner = document.getElementById('verdictBanner');
  const builderBar = document.getElementById('builderBar');
  const toolHint = document.getElementById('toolHint');
  const radarCanvas = document.getElementById('radarCanvas');
  const radarCtx = radarCanvas.getContext('2d');
  const statsReadout = document.getElementById('statsReadout');
  const warningList = document.getElementById('warningList');
  const cockpitSlotsEl = document.getElementById('cockpitSlots');
  const txtJson = document.getElementById('txtJson');
  const btnExportJson = document.getElementById('btnExportJson');
  const btnImportJson = document.getElementById('btnImportJson');
  const lblSpeed = document.getElementById('lblSpeed');
  const lblSurface = document.getElementById('lblSurface');
  const lblAttitude = document.getElementById('lblAttitude');
  const lblBioStatus = document.getElementById('lblBioStatus');
  const comfortVignette = document.getElementById('comfortVignette');
  const btnStartCircuit = document.getElementById('btnStartCircuit');
  const btnAutopilot = document.getElementById('btnAutopilot');
  const btnRunBenchmark = document.getElementById('btnRunBenchmark');
  const circuitLiveBox = document.getElementById('circuitLiveBox');
  const benchmarkWrap = document.getElementById('benchmarkWrap');
  const benchmarkBody = document.getElementById('benchmarkBody');

  // Physics v1 Lab Controls
  const selDiff = document.getElementById('selDiff');
  const rngSpring = document.getElementById('rngSpring');
  const valSpring = document.getElementById('valSpring');
  const rngDamp = document.getElementById('rngDamp');
  const valDamp = document.getElementById('valDamp');
  const rngGrip = document.getElementById('rngGrip');
  const valGrip = document.getElementById('valGrip');
  const rngWeld = document.getElementById('rngWeld');
  const valWeld = document.getElementById('valWeld');
  const chkFlex = document.getElementById('chkFlex');
  const chkFracture = document.getElementById('chkFracture');

  const uiState = {
    mode: 'build',
    camMode: 'orbit',
    insideCab: false,
    tool: 'move',
    selectedNodeId: null,
    hoverNodeId: null,
    pendingMotorId: null,
    pendingWheelId: null,
    selectedCockpitSlot: null,
    previewExtrude: null,
    steerVisual: 0,
    autopilot: false,
  };

  const cam = {
    yaw: 0.62,
    pitch: 0.34,
    dist: 6.4,
    cabLookYaw: 0,
    cabLookPitch: -0.06,
    orbiting: false,
    lastX: 0,
    lastY: 0,
  };

  let activeDrag = null;
  let latestSnap = JSON.parse(sim.state_json());
  let prevBrokenGantry = 0;
  let prevBrokenProps = 0;
  let prevCollapsed = false;
  let lastProjMatrix = null;
  let lastEyePos = [0, 2, 5];
  let lastTargetPos = [0, 1, 0];

  function pushTuningToSim() {
    valSpring.textContent = Number(rngSpring.value).toFixed(1) + '×';
    valDamp.textContent = Number(rngDamp.value).toFixed(1) + '×';
    valGrip.textContent = Number(rngGrip.value).toFixed(2) + '×';
    valWeld.textContent = Number(rngWeld.value).toFixed(2) + '×';
    sim.set_physics_tuning(
      selDiff.value,
      Number(rngSpring.value),
      Number(rngDamp.value),
      Number(rngGrip.value),
      chkFlex.checked,
      chkFracture.checked,
      Number(rngWeld.value)
    );
    refreshSnapshot(true);
  }

  function syncLabInputsFromBlueprint(bp) {
    const t = bp.tuning;
    if (!t) return;
    selDiff.value = t.diff === 'open' ? 'open' : (t.diff === 'locked' ? 'locked' : 'lsd');
    rngSpring.value = t.spring_scale;
    rngDamp.value = t.damping_scale;
    rngGrip.value = t.grip_scale;
    rngWeld.value = t.weld_toughness;
    chkFlex.checked = t.frame_flex;
    chkFracture.checked = t.allow_fracture;
    valSpring.textContent = Number(t.spring_scale).toFixed(1) + '×';
    valDamp.textContent = Number(t.damping_scale).toFixed(1) + '×';
    valGrip.textContent = Number(t.grip_scale).toFixed(2) + '×';
    valWeld.textContent = Number(t.weld_toughness).toFixed(2) + '×';
  }

  [selDiff, rngSpring, rngDamp, rngGrip, rngWeld, chkFlex, chkFracture].forEach((el) => {
    el.addEventListener('input', pushTuningToSim);
    el.addEventListener('change', pushTuningToSim);
  });

  const keys = new Set();
  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'TEXTAREA' || e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
    const k = e.key.toLowerCase();
    keys.add(k);

    if (k === 'enter') {
      e.preventDefault();
      toggleBuildDrive();
    } else if (k === 'c') {
      cycleCamera();
    } else if (k === 'q') {
      doQuicksave();
    } else if (k === 'r') {
      doQuickload();
    } else if (k === 'b') {
      returnToBay();
    } else if (k === 'p') {
      startProvingCircuit();
    } else if (k === 'm') {
      chkSymmetry.checked = !chkSymmetry.checked;
      sim.set_symmetry(chkSymmetry.checked);
      refreshSnapshot(true);
    } else if ((e.metaKey || e.ctrlKey) && k === 'z') {
      e.preventDefault();
      if (sim.undo()) refreshSnapshot(true);
    } else if (uiState.mode === 'build') {
      const toolMap = {
        '1': 'move', '2': 'extrude', '3': 'wheel', 'f': 'suspension', 't': 'tire',
        '4': 'track', '5': 'cab', '6': 'motor', '7': 'weight', '8': 'chain',
        '9': 'steer', '0': 'delete', 'x': 'delete',
      };
      if (toolMap[k]) selectTool(toolMap[k]);
    }
  });
  window.addEventListener('keyup', (e) => keys.delete(e.key.toLowerCase()));

  function selectTool(tool) {
    uiState.tool = tool;
    uiState.pendingMotorId = null;
    uiState.pendingWheelId = null;
    uiState.previewExtrude = null;
    document.querySelectorAll('.tool-btn').forEach((b) => {
      b.classList.toggle('active', b.dataset.tool === tool);
    });
    toolHint.textContent = TOOL_HINTS[tool] || '';
  }

  document.querySelectorAll('.tool-btn').forEach((btn) => {
    btn.addEventListener('click', () => selectTool(btn.dataset.tool));
  });

  function toggleBuildDrive() {
    if (uiState.mode === 'build') {
      uiState.mode = 'drive';
      document.body.classList.add('mode-drive');
      builderBar.classList.add('hidden');
      btnModeToggle.textContent = 'BACK TO WORKBENCH ⏎';
      btnModeToggle.classList.add('driving');
      if (uiState.camMode === 'orbit') {
        uiState.camMode = 'cab';
        cam.cabLookYaw = 0;
        cam.cabLookPitch = -0.05;
      }
      sim.quicksave();
    } else {
      uiState.mode = 'build';
      document.body.classList.remove('mode-drive');
      builderBar.classList.remove('hidden');
      btnModeToggle.textContent = 'DROP BAY & DRIVE ⏎';
      btnModeToggle.classList.remove('driving');
      sim.return_to_bay();
      setAutopilot(false);
      uiState.camMode = 'orbit';
    }
    updateCameraButtonLabel();
    refreshSnapshot(true);
  }

  function cycleCamera() {
    const order = uiState.mode === 'build' ? ['orbit', 'cab'] : ['cab', 'chase', 'orbit'];
    const idx = order.indexOf(uiState.camMode);
    uiState.camMode = order[(idx + 1) % order.length];
    cam.cabLookYaw = 0;
    cam.cabLookPitch = -0.05;
    updateCameraButtonLabel();
  }

  function updateCameraButtonLabel() {
    const labels = {
      orbit: 'CAM: WORKBENCH ORBIT (C)',
      cab: 'CAM: SEALED BIOSTASIS CAB (C)',
      chase: 'CAM: 3RD-PERSON DEBUG (C)',
    };
    btnCamera.textContent = labels[uiState.camMode] || 'CAM (C)';
  }

  function doQuicksave() {
    try {
      sim.quicksave();
      flashBanner('QUICKSAVED RIG, FRAME STATE & POSE!', false);
    } catch (err) {
      flashBanner('Quicksave failed: ' + err, true);
    }
  }

  function doQuickload() {
    try {
      sim.quickload();
      refreshSnapshot(true);
      flashBanner('QUICKLOADED LAST SAVE!', false);
    } catch (err) {
      flashBanner('Quickload error: ' + err, true);
    }
  }

  function setAutopilot(enabled) {
    uiState.autopilot = !!enabled;
    if (btnAutopilot) {
      btnAutopilot.textContent = uiState.autopilot ? 'AUTO-DRIVER: ON' : 'AUTO-DRIVER: OFF';
      btnAutopilot.classList.toggle('autopilot-on', uiState.autopilot);
    }
  }

  function startProvingCircuit() {
    sim.start_proving_circuit();
    if (uiState.mode === 'build') {
      uiState.mode = 'drive';
      document.body.classList.add('mode-drive');
      builderBar.classList.add('hidden');
      btnModeToggle.textContent = 'BACK TO WORKBENCH ⏎';
      btnModeToggle.classList.add('driving');
      uiState.camMode = 'chase';
      updateCameraButtonLabel();
    }
    refreshSnapshot(true);
    flashBanner('PROVING CIRCUIT START — CLEAR ALL 6 OBSTACLE STATIONS!', false);
  }

  function runFleetBenchmarkUI() {
    flashBanner('RUNNING 120Hz HEADLESS FLEET STRESS-TEST…', false);
    requestAnimationFrame(() => {
      const rows = JSON.parse(sim.run_fleet_benchmark_json() || '[]');
      if (!benchmarkBody || !benchmarkWrap) return;
      benchmarkBody.innerHTML = '';
      for (const r of rows) {
        const tr = document.createElement('tr');
        tr.className = r.completed ? 'row-pass' : 'row-fail';
        tr.title = r.outcome_verdict;
        const th = document.createElement('th');
        th.scope = 'row';
        th.textContent = r.name;
        const tdStn = document.createElement('td');
        tdStn.textContent = `${r.stations_cleared}/6`;
        const tdTime = document.createElement('td');
        tdTime.textContent = r.completed ? `${r.total_time_sec.toFixed(1)}s` : 'DNF';
        const tdStress = document.createElement('td');
        tdStress.textContent = `${Math.round(r.peak_stress_pct)}%`;
        const tdScrape = document.createElement('td');
        tdScrape.textContent = `${r.belly_scrape_ticks}`;
        tr.append(th, tdStn, tdTime, tdStress, tdScrape);
        benchmarkBody.appendChild(tr);
      }
      benchmarkWrap.hidden = false;
      const top = rows[0];
      if (top) {
        flashBanner(`${top.name}: ${top.outcome_verdict}`, !top.completed);
      }
    });
  }

  function returnToBay() {
    setAutopilot(false);
    sim.return_to_bay();
    if (uiState.mode === 'drive') {
      toggleBuildDrive();
    } else {
      refreshSnapshot(true);
    }
  }

  let flashTimer = null;
  function flashBanner(msg, isErr) {
    verdictBanner.textContent = msg;
    verdictBanner.classList.toggle('danger', !!isErr);
    clearTimeout(flashTimer);
    flashTimer = setTimeout(() => updateHudFromSnapshot(latestSnap, true), 2000);
  }

  btnModeToggle.addEventListener('click', toggleBuildDrive);
  btnCamera.addEventListener('click', cycleCamera);
  chkSymmetry.addEventListener('change', () => {
    sim.set_symmetry(chkSymmetry.checked);
    refreshSnapshot(true);
  });
  btnUndo.addEventListener('click', () => {
    if (sim.undo()) refreshSnapshot(true);
  });
  btnQuicksave.addEventListener('click', doQuicksave);
  btnQuickload.addEventListener('click', doQuickload);
  btnResetBay.addEventListener('click', returnToBay);
  btnStartCircuit?.addEventListener('click', startProvingCircuit);
  btnAutopilot?.addEventListener('click', () => {
    const next = !uiState.autopilot;
    if (next && (uiState.mode === 'build' || (!latestSnap.circuit?.active && !latestSnap.circuit?.completed))) {
      startProvingCircuit();
    }
    setAutopilot(next);
  });
  btnRunBenchmark?.addEventListener('click', runFleetBenchmarkUI);

  document.querySelectorAll('[data-preset]').forEach((btn) => {
    btn.addEventListener('click', () => {
      sim.load_preset(btn.dataset.preset);
      const snap = JSON.parse(sim.state_json());
      chkSymmetry.checked = snap.blueprint.symmetry_x;
      syncLabInputsFromBlueprint(snap.blueprint);
      refreshSnapshot(true);
    });
  });

  btnExportJson.addEventListener('click', () => {
    txtJson.value = sim.export_blueprint_json();
    txtJson.select();
  });

  btnImportJson.addEventListener('click', () => {
    const raw = txtJson.value.trim();
    if (!raw) return;
    try {
      if (raw.includes('"save_version"')) {
        sim.import_quicksave_json(raw);
      } else {
        sim.import_blueprint_json(raw);
      }
      refreshSnapshot(true);
      syncLabInputsFromBlueprint(latestSnap.blueprint);
      flashBanner('IMPORTED PORTABLE JSON!', false);
    } catch (err) {
      flashBanner('Invalid JSON: ' + err, true);
    }
  });

  function projectWorldToPixel(worldPt) {
    if (!lastProjMatrix) return null;
    const m = lastProjMatrix;
    const [x, y, z] = worldPt;
    const cx = m[0] * x + m[4] * y + m[8] * z + m[12];
    const cy = m[1] * x + m[5] * y + m[9] * z + m[13];
    const cz = m[2] * x + m[6] * y + m[10] * z + m[14];
    const cw = m[3] * x + m[7] * y + m[11] * z + m[15];
    if (cw <= 0.05) return null;
    const rect = canvas.getBoundingClientRect();
    return {
      px: ((cx / cw) * 0.5 + 0.5) * rect.width,
      py: (-(cy / cw) * 0.5 + 0.5) * rect.height,
      depth: cz / cw,
    };
  }

  function deformedNodePosMap(snap) {
    const map = new Map();
    if (snap.deformed_nodes) {
      for (const [id, pos] of snap.deformed_nodes) map.set(id, pos);
    } else {
      for (const n of snap.blueprint.nodes) map.set(n.id, n.pos);
    }
    return map;
  }

  function pickNearestNode(px, py, maxDistPx = 28) {
    const dmap = deformedNodePosMap(latestSnap);
    let best = null;
    let bestScore = Infinity;
    for (const n of latestSnap.blueprint.nodes) {
      const lp = dmap.get(n.id) || n.pos;
      const wp = chassisToWorld(latestSnap, lp);
      const pr = projectWorldToPixel(wp);
      if (!pr) continue;
      const d = Math.hypot(pr.px - px, pr.py - py);
      if (d <= maxDistPx && d + pr.depth * 2 < bestScore) {
        bestScore = d + pr.depth * 2;
        best = { node: n, worldPos: wp };
      }
    }
    return best;
  }

  function pickNearestWheel(px, py, maxDistPx = 38) {
    let best = null;
    let bestD = Infinity;
    const wheelTelem = new Map(latestSnap.wheels.map((wt) => [wt.wheel_id, wt]));
    for (const w of latestSnap.blueprint.wheels) {
      const wt = wheelTelem.get(w.id);
      const wp = wt ? wt.hub_world : chassisToWorld(latestSnap, [0, 0.5, 0]);
      const pr = projectWorldToPixel(wp);
      if (!pr) continue;
      const d = Math.hypot(pr.px - px, pr.py - py);
      if (d <= maxDistPx && d < bestD) {
        bestD = d;
        best = w;
      }
    }
    return best;
  }

  function pickNearestMotor(px, py, maxDistPx = 34) {
    let best = null;
    let bestD = Infinity;
    const nodeMap = deformedNodePosMap(latestSnap);
    for (const m of latestSnap.blueprint.mounts) {
      if (m.kind !== 'motor') continue;
      const np = nodeMap.get(m.node_id);
      if (!np) continue;
      const wp = chassisToWorld(latestSnap, [np[0], np[1] + 0.24, np[2]]);
      const pr = projectWorldToPixel(wp);
      if (!pr) continue;
      const d = Math.hypot(pr.px - px, pr.py - py);
      if (d <= maxDistPx && d < bestD) {
        bestD = d;
        best = m;
      }
    }
    return best;
  }

  function screenRay(px, py) {
    const rect = canvas.getBoundingClientRect();
    const nx = (px / rect.width) * 2 - 1;
    const ny = 1 - (py / rect.height) * 2;
    const aspect = rect.width / Math.max(1, rect.height);
    const tanHalf = Math.tan(((64 * Math.PI) / 180) * 0.5);

    const f = normalize3([
      lastTargetPos[0] - lastEyePos[0],
      lastTargetPos[1] - lastEyePos[1],
      lastTargetPos[2] - lastEyePos[2],
    ]);
    const r = normalize3(cross3(f, [0, 1, 0]));
    const u = cross3(r, f);
    return {
      origin: lastEyePos,
      dir: normalize3([
        f[0] + r[0] * nx * aspect * tanHalf + u[0] * ny * tanHalf,
        f[1] + r[1] * nx * aspect * tanHalf + u[1] * ny * tanHalf,
        f[2] + r[2] * nx * aspect * tanHalf + u[2] * ny * tanHalf,
      ]),
    };
  }

  function worldToChassisLocal(snap, worldPt) {
    const dx = worldPt[0] - snap.pos[0];
    const dy = worldPt[1] - snap.pos[1];
    const dz = worldPt[2] - snap.pos[2];
    const qConj = [-snap.rot[0], -snap.rot[1], -snap.rot[2], snap.rot[3]];
    const rel = quatRotate(qConj, [dx, dy, dz]);
    return [
      rel[0] + snap.com_local[0],
      rel[1] + snap.com_local[1],
      rel[2] + snap.com_local[2],
    ];
  }

  function dragWorldPoint(px, py, anchorWorld, verticalMode) {
    const ray = screenRay(px, py);
    if (!verticalMode) {
      if (Math.abs(ray.dir[1]) < 1e-3) return anchorWorld;
      const t = (anchorWorld[1] - ray.origin[1]) / ray.dir[1];
      if (t <= 0.1 || t > 40) return anchorWorld;
      return [ray.origin[0] + ray.dir[0] * t, anchorWorld[1], ray.origin[2] + ray.dir[2] * t];
    } else {
      const n = normalize3([lastEyePos[0] - anchorWorld[0], 0, lastEyePos[2] - anchorWorld[2]]);
      const denom = ray.dir[0] * n[0] + ray.dir[2] * n[2];
      if (Math.abs(denom) < 1e-3) return anchorWorld;
      const t = ((anchorWorld[0] - ray.origin[0]) * n[0] + (anchorWorld[2] - ray.origin[2]) * n[2]) / denom;
      if (t <= 0.1 || t > 40) return anchorWorld;
      return [anchorWorld[0], ray.origin[1] + ray.dir[1] * t, anchorWorld[2]];
    }
  }

  canvas.addEventListener('contextmenu', (e) => e.preventDefault());

  canvas.addEventListener('pointerdown', (e) => {
    const rect = canvas.getBoundingClientRect();
    const px = e.clientX - rect.left;
    const py = e.clientY - rect.top;

    if (e.button === 2 || e.button === 1 || e.altKey || uiState.mode === 'drive') {
      cam.orbiting = true;
      cam.lastX = e.clientX;
      cam.lastY = e.clientY;
      canvas.setPointerCapture(e.pointerId);
      return;
    }

    const hitNode = pickNearestNode(px, py);
    const hitWheel = pickNearestWheel(px, py);
    const hitMotor = pickNearestMotor(px, py);

    if (uiState.tool === 'move' && hitNode) {
      sim.begin_drag_snapshot();
      activeDrag = {
        kind: 'move',
        nodeId: hitNode.node.id,
        anchorWorld: [...hitNode.worldPos],
        dragSnap: latestSnap,
      };
      uiState.selectedNodeId = hitNode.node.id;
      canvas.setPointerCapture(e.pointerId);
      return;
    } else if (uiState.tool === 'extrude' && hitNode) {
      activeDrag = {
        kind: 'extrude',
        fromNodeId: hitNode.node.id,
        fromLocal: [...hitNode.node.pos],
        anchorWorld: [...hitNode.worldPos],
        targetLocal: [...hitNode.node.pos],
      };
      uiState.selectedNodeId = hitNode.node.id;
      canvas.setPointerCapture(e.pointerId);
      return;
    } else if (uiState.tool === 'wheel') {
      const nid = hitNode ? hitNode.node.id : (hitWheel ? hitWheel.node_id : null);
      if (nid != null) {
        sim.place_wheel(nid, 'cycle');
        refreshSnapshot(true);
        return;
      }
    } else if (uiState.tool === 'suspension') {
      const w = hitWheel || (hitNode && latestSnap.blueprint.wheels.find((wh) => wh.node_id === hitNode.node.id));
      if (w) {
        sim.cycle_suspension(w.id);
        refreshSnapshot(true);
        const updated = latestSnap.blueprint.wheels.find((wh) => wh.id === w.id);
        flashBanner(`SUSPENSION → ${(updated?.suspension || 'coilover').toUpperCase().replace('_', ' ')}`, false);
        return;
      }
    } else if (uiState.tool === 'tire') {
      const w = hitWheel || (hitNode && latestSnap.blueprint.wheels.find((wh) => wh.node_id === hitNode.node.id));
      if (w) {
        sim.cycle_tire(w.id);
        refreshSnapshot(true);
        const updated = latestSnap.blueprint.wheels.find((wh) => wh.id === w.id);
        flashBanner(`3D TIRE → ${(updated?.tire || 'pneumatic').toUpperCase()}`, false);
        return;
      }
    } else if (uiState.tool === 'track') {
      const w = hitWheel || (hitNode && latestSnap.blueprint.wheels.find((wh) => wh.node_id === hitNode.node.id));
      if (w) {
        if (uiState.pendingWheelId == null) {
          uiState.pendingWheelId = w.id;
          flashBanner('Select a 2nd wheel on the SAME side to wrap/unwrap a Track Belt!', false);
        } else {
          sim.toggle_track_belt(uiState.pendingWheelId, w.id);
          uiState.pendingWheelId = null;
          refreshSnapshot(true);
        }
        return;
      }
    } else if (uiState.tool === 'cab' && hitNode) {
      sim.place_mount(hitNode.node.id, 'cab');
      refreshSnapshot(true);
      return;
    } else if (uiState.tool === 'motor' && hitNode) {
      sim.place_mount(hitNode.node.id, 'motor');
      refreshSnapshot(true);
      return;
    } else if (uiState.tool === 'weight' && hitNode) {
      sim.place_mount(hitNode.node.id, 'weight');
      refreshSnapshot(true);
      return;
    } else if (uiState.tool === 'chain') {
      const m = hitMotor || (hitNode && latestSnap.blueprint.mounts.find((mt) => mt.node_id === hitNode.node.id && mt.kind === 'motor'));
      const w = hitWheel || (hitNode && latestSnap.blueprint.wheels.find((wh) => wh.node_id === hitNode.node.id));
      if (m && uiState.pendingMotorId == null) {
        uiState.pendingMotorId = m.id;
        flashBanner('Motor selected — now click any Wheel/Sprocket to toggle Drive Chain!', false);
        return;
      }
      if (w) {
        const motorId = uiState.pendingMotorId ?? latestSnap.blueprint.mounts.find((mt) => mt.kind === 'motor')?.id;
        if (motorId != null) {
          sim.toggle_chain(motorId, w.id);
          uiState.pendingMotorId = null;
          refreshSnapshot(true);
        } else {
          flashBanner('Bolt on a Motor first (key 6)!', true);
        }
        return;
      }
    } else if (uiState.tool === 'steer') {
      const w = hitWheel || (hitNode && latestSnap.blueprint.wheels.find((wh) => wh.node_id === hitNode.node.id));
      if (w) {
        if (latestSnap.blueprint.tracks.some((t) => t.wheel_ids.includes(w.id))) {
          flashBanner('Track-wrapped hubs cannot knuckle-steer — tracks auto skid-steer!', true);
        } else {
          sim.toggle_steer_rod(w.id);
          refreshSnapshot(true);
        }
        return;
      }
    } else if (uiState.tool === 'delete' && hitNode) {
      sim.delete_at_node(hitNode.node.id);
      refreshSnapshot(true);
      return;
    }

    cam.orbiting = true;
    cam.lastX = e.clientX;
    cam.lastY = e.clientY;
    canvas.setPointerCapture(e.pointerId);
  });

  canvas.addEventListener('pointermove', (e) => {
    const rect = canvas.getBoundingClientRect();
    const px = e.clientX - rect.left;
    const py = e.clientY - rect.top;

    if (activeDrag) {
      if (activeDrag.kind === 'move') {
        const wp = dragWorldPoint(px, py, activeDrag.anchorWorld, e.shiftKey);
        const lp = worldToChassisLocal(activeDrag.dragSnap, wp);
        sim.move_node_live(activeDrag.nodeId, lp[0], lp[1], lp[2]);
        refreshSnapshot(true);
      } else if (activeDrag.kind === 'extrude') {
        const hitOther = pickNearestNode(px, py, 24);
        if (hitOther && hitOther.node.id !== activeDrag.fromNodeId) {
          activeDrag.snapToNodeId = hitOther.node.id;
          activeDrag.targetLocal = [...hitOther.node.pos];
        } else {
          activeDrag.snapToNodeId = null;
          const wp = dragWorldPoint(px, py, activeDrag.anchorWorld, e.shiftKey);
          activeDrag.targetLocal = worldToChassisLocal(latestSnap, wp).map((v) => Math.round(v / 0.25) * 0.25);
        }
        uiState.previewExtrude = { fromPos: activeDrag.fromLocal, toPos: activeDrag.targetLocal };
      }
      return;
    }

    if (cam.orbiting) {
      const dx = e.clientX - cam.lastX;
      const dy = e.clientY - cam.lastY;
      cam.lastX = e.clientX;
      cam.lastY = e.clientY;
      if (uiState.camMode === 'cab') {
        cam.cabLookYaw = clamp(cam.cabLookYaw - dx * 0.0045, -1.45, 1.45);
        cam.cabLookPitch = clamp(cam.cabLookPitch - dy * 0.0045, -0.75, 0.65);
      } else {
        cam.yaw -= dx * 0.0065;
        cam.pitch = clamp(cam.pitch + dy * 0.0065, 0.06, 1.38);
      }
      return;
    }

    if (uiState.mode === 'build') {
      const h = pickNearestNode(px, py);
      uiState.hoverNodeId = h ? h.node.id : null;
    }
  });

  window.addEventListener('pointerup', () => {
    if (activeDrag) {
      if (activeDrag.kind === 'extrude') {
        if (activeDrag.snapToNodeId != null) {
          sim.connect_nodes(activeDrag.fromNodeId, activeDrag.snapToNodeId);
        } else {
          const d = Math.hypot(
            activeDrag.targetLocal[0] - activeDrag.fromLocal[0],
            activeDrag.targetLocal[1] - activeDrag.fromLocal[1],
            activeDrag.targetLocal[2] - activeDrag.fromLocal[2]
          );
          if (d >= 0.20) {
            sim.extrude_strut(
              activeDrag.fromNodeId,
              activeDrag.targetLocal[0],
              activeDrag.targetLocal[1],
              activeDrag.targetLocal[2]
            );
          }
        }
        uiState.previewExtrude = null;
        refreshSnapshot(true);
      }
      activeDrag = null;
    }
    cam.orbiting = false;
  });

  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    cam.dist = clamp(cam.dist + e.deltaY * 0.005, 2.5, 16.0);
  }, { passive: false });

  function drawRadarHex(radar) {
    const w = radarCanvas.width, h = radarCanvas.height;
    radarCtx.clearRect(0, 0, w, h);
    const cx = w * 0.5, cy = h * 0.52, R = 62;
    const labels = ['PUNCH', 'CLIMB', 'NIMBLE', 'PLANTED', 'CLEAR', 'HEFT'];
    const vals = [radar.punch, radar.climb, radar.nimble, radar.planted, radar.clearance, radar.heft];

    for (const ring of [0.33, 0.66, 1.0]) {
      radarCtx.strokeStyle = ring === 1.0 ? '#4b5563' : '#262b38';
      radarCtx.lineWidth = 1;
      radarCtx.beginPath();
      for (let i = 0; i < 6; i++) {
        const a = (i / 6) * Math.PI * 2 - Math.PI * 0.5;
        const x = cx + Math.cos(a) * R * ring;
        const y = cy + Math.sin(a) * R * ring;
        if (i === 0) radarCtx.moveTo(x, y); else radarCtx.lineTo(x, y);
      }
      radarCtx.closePath();
      radarCtx.stroke();
    }

    radarCtx.font = 'bold 10px monospace';
    radarCtx.textAlign = 'center';
    for (let i = 0; i < 6; i++) {
      const a = (i / 6) * Math.PI * 2 - Math.PI * 0.5;
      radarCtx.strokeStyle = '#2d3343';
      radarCtx.beginPath();
      radarCtx.moveTo(cx, cy);
      radarCtx.lineTo(cx + Math.cos(a) * R, cy + Math.sin(a) * R);
      radarCtx.stroke();
      radarCtx.fillStyle = vals[i] < 0.28 ? '#f87171' : '#d1d5db';
      radarCtx.fillText(labels[i], cx + Math.cos(a) * (R + 21), cy + Math.sin(a) * (R + 14) + 3);
    }

    const risky = radar.planted < 0.35 || (radar.structural_rigidity || 1) < 0.42;
    radarCtx.fillStyle = risky ? 'rgba(239, 68, 68, 0.34)' : 'rgba(250, 204, 21, 0.30)';
    radarCtx.strokeStyle = risky ? '#ef4444' : '#facc15';
    radarCtx.lineWidth = 2.2;
    radarCtx.beginPath();
    for (let i = 0; i < 6; i++) {
      const a = (i / 6) * Math.PI * 2 - Math.PI * 0.5;
      const v = clamp(vals[i], 0.06, 1.0);
      const x = cx + Math.cos(a) * R * v;
      const y = cy + Math.sin(a) * R * v;
      if (i === 0) radarCtx.moveTo(x, y); else radarCtx.lineTo(x, y);
    }
    radarCtx.closePath();
    radarCtx.fill();
    radarCtx.stroke();
  }

  function renderCockpitSlotButtons(snap) {
    const slots = snap.blueprint.cockpit?.slots || [];
    cockpitSlotsEl.innerHTML = '';
    slots.forEach((mod, idx) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'slot-btn' + (uiState.selectedCockpitSlot === idx ? ' selected' : '');
      btn.innerHTML = `<span>${SLOT_LABELS[idx]}</span><b>${MODULE_LABELS[mod] || mod}</b>`;
      btn.addEventListener('click', () => {
        if (uiState.selectedCockpitSlot == null) {
          uiState.selectedCockpitSlot = idx;
          renderCockpitSlotButtons(latestSnap);
        } else {
          if (uiState.selectedCockpitSlot !== idx) {
            sim.swap_cockpit_slots(uiState.selectedCockpitSlot, idx);
          }
          uiState.selectedCockpitSlot = null;
          refreshSnapshot(true);
        }
      });
      cockpitSlotsEl.appendChild(btn);
    });
  }

  function updateHudFromSnapshot(snap, updateStructuralDom) {
    const s = snap.summary;
    lblSpeed.textContent = Math.round(snap.speed_mps * 3.6);
    lblSurface.textContent = snap.surface_label;
    const stressPct = Math.round((snap.max_stress_ratio || 0) * 100);
    lblAttitude.textContent = `ROLL ${Math.round(snap.roll_deg)}° · STRESS ${stressPct}%`;

    if (snap.broken_struts > 0) {
      lblBioStatus.textContent = `WELD SNAPPED (${snap.broken_struts}) — R=QUICKLOAD!`;
      lblBioStatus.className = 'bio-crit';
    } else if (snap.rolled_over) {
      lblBioStatus.textContent = 'POD INVERTED — PRESS R TO QUICKLOAD!';
      lblBioStatus.className = 'bio-crit';
    } else if (snap.permanently_bent || stressPct > 75 || snap.impact_g > 2.4) {
      lblBioStatus.textContent = snap.permanently_bent ? 'FRAME BENT (PLASTIC YIELD!)' : `HIGH BEAM STRESS ${stressPct}%`;
      lblBioStatus.className = 'bio-warn';
    } else {
      lblBioStatus.textContent = 'BIOSTASIS NOMINAL';
      lblBioStatus.className = 'bio-ok';
    }

    if (circuitLiveBox && snap.circuit) {
      const c = snap.circuit;
      if (c.completed) {
        circuitLiveBox.className = 'circuit-live pass';
        circuitLiveBox.innerHTML = `<b>✓ CIRCUIT COMPLETE (6/6)</b> in <b>${c.elapsed_sec.toFixed(1)}s</b> · Peak Stress <b>${Math.round(c.peak_stress_pct)}%</b> · Scrapes <b>${c.belly_scrape_ticks}</b> · Cones <b>${c.chicane_cones_hit}</b>`;
      } else if (c.failed_reason) {
        circuitLiveBox.className = 'circuit-live fail';
        circuitLiveBox.innerHTML = `<b>✕ ${c.failed_reason}</b> (${c.stations_cleared}/6 · ${c.elapsed_sec.toFixed(1)}s)`;
      } else if (c.active) {
        circuitLiveBox.className = 'circuit-live';
        circuitLiveBox.innerHTML = `<b>${c.current_station_label}</b> (${c.stations_cleared}/6) · <b>${c.elapsed_sec.toFixed(1)}s</b> · Stress <b>${Math.round(c.peak_stress_pct)}%</b> · Scrapes <b>${c.belly_scrape_ticks}</b>`;
      } else {
        circuitLiveBox.className = 'circuit-live';
        circuitLiveBox.innerHTML = '<b>FREE ROAM</b> · Press <b>DRIVE CIRCUIT (P)</b> or <b>AUTO-DRIVER</b> to test on the 6-obstacle loop.';
      }
    }

    if (uiState.camMode === 'cab') {
      const vig = snap.rolled_over ? 0.55 : clamp((Math.abs(snap.roll_deg) - 24) / 50, 0, 0.5);
      comfortVignette.style.opacity = vig.toFixed(2);
    } else {
      comfortVignette.style.opacity = '0';
    }

    if (updateStructuralDom) {
      verdictBanner.textContent = `${snap.blueprint.name.toUpperCase()} — ${s.radar.verdict}`;
      verdictBanner.classList.toggle('danger', s.radar.warnings.length > 0 && (s.static_tip_angle_deg < 26 || (s.radar.structural_rigidity || 1) < 0.45));
      btnUndo.disabled = !snap.can_undo;
      drawRadarHex(s.radar);

      statsReadout.innerHTML = [
        `<span>Mass: <b>${Math.round(s.gross_mass)} kg</b></span>`,
        `<span>Tip Angle: <b>${Math.round(s.static_tip_angle_deg)}°</b></span>`,
        `<span>Peak Stress: <b>${stressPct}%</b></span>`,
        `<span>Rigidity: <b>${Math.round((s.radar.structural_rigidity || 0.5) * 100)}%</b></span>`,
        `<span>Clearance: <b>${s.clearance_m.toFixed(2)} m</b></span>`,
        `<span>Axle Split: <b>${Math.round(s.static_front_load_pct)}/${Math.round(s.static_rear_load_pct)}%</b></span>`,
      ].join('');

      warningList.innerHTML = s.radar.warnings.map((w) => `<li>${w}</li>`).join('');
      renderCockpitSlotButtons(snap);
    }
  }

  function refreshSnapshot(updateDom = false) {
    latestSnap = JSON.parse(sim.state_json());
    if (updateDom) {
      prevBrokenGantry = latestSnap.broken_gantry_joints || 0;
      prevBrokenProps = latestSnap.broken_workshop_joints || 0;
      prevCollapsed = !!latestSnap.workshop_collapsed;
    }
    updateHudFromSnapshot(latestSnap, updateDom);
  }
  syncLabInputsFromBlueprint(latestSnap.blueprint);
  refreshSnapshot(true);

  let xrSession = null;
  let xrRefSpace = null;
  if (navigator.xr && navigator.xr.isSessionSupported) {
    navigator.xr.isSessionSupported('immersive-vr').then((supported) => {
      if (supported) btnEnterVR.hidden = false;
    }).catch(() => {});
  }

  btnEnterVR.addEventListener('click', async () => {
    if (!navigator.xr) return;
    if (xrSession) {
      await xrSession.end();
      return;
    }
    try {
      const session = await navigator.xr.requestSession('immersive-vr', { optionalFeatures: ['local-floor'] });
      xrSession = session;
      btnEnterVR.textContent = 'EXIT VR';
      await renderer.gl.makeXRCompatible();
      session.updateRenderState({ baseLayer: new XRWebGLLayer(session, renderer.gl) });
      if (session.supportedFrameRates?.includes(90) && session.updateTargetFrameRate) {
        session.updateTargetFrameRate(90).catch(() => {});
      }
      xrRefSpace = await session.requestReferenceSpace('local').catch(() => session.requestReferenceSpace('viewer'));
      session.addEventListener('end', () => {
        xrSession = null;
        xrRefSpace = null;
        btnEnterVR.textContent = 'ENTER QUEST VR';
        requestAnimationFrame(desktopLoop);
      });
      session.requestAnimationFrame(xrLoop);
    } catch (err) {
      flashBanner('WebXR start failed: ' + err.message, true);
    }
  });

  // --- USB-C / HTML5 Standard Gamepad Controller + Dual-Rumble Haptics ---
  const PRESET_ORDER = [
    'compact_hatch',
    'muscle_coupe',
    'pickup_4x4',
    'baja_buggy',
    'cargo_6x6',
    'yard_skate',
    'cantilever_noodle',
    'stilt_tower',
    'half_track',
    'doom_dozer',
    'sidecar_weirdo',
  ];
  const TOOL_ORDER = [
    'move', 'extrude', 'wheel', 'suspension', 'tire', 'track',
    'cab', 'motor', 'weight', 'chain', 'steer', 'delete',
  ];
  let currentPresetIdx = 0;
  const padLatches = {};
  let activePadIndex = null;
  let lastRumbleMs = 0;
  let prevBrokenCount = 0;

  function cleanPadName(id) {
    if (!id) return 'USB GAMEPAD';
    const stripped = id.replace(/\s*\([^)]*\)/g, '').trim();
    return (stripped.length > 22 ? stripped.slice(0, 22) + '…' : stripped) || 'USB GAMEPAD';
  }

  function applyDeadzoneCurve(val, dz = 0.11, exp = 1.35) {
    const a = Math.abs(val);
    if (a <= dz) return 0;
    const norm = Math.min(1, (a - dz) / (1 - dz));
    return Math.sign(val) * Math.pow(norm, exp);
  }

  function pulseGamepadRumble(gp, strong, weak, durationMs) {
    const act = gp?.vibrationActuator;
    if (!act || typeof act.playEffect !== 'function') return;
    act.playEffect('dual-rumble', {
      startDelay: 0,
      duration: durationMs,
      strongMagnitude: clamp(strong, 0, 1),
      weakMagnitude: clamp(weak, 0, 1),
    }).catch(() => {});
  }

  function updateGamepadBadge(gp, hasInput) {
    if (!gamepadBadge) return;
    if (!gp) {
      gamepadBadge.textContent = 'PAD: PRESS BUTTON';
      gamepadBadge.classList.remove('connected', 'active-input');
      return;
    }
    gamepadBadge.textContent = `PAD: ${cleanPadName(gp.id).toUpperCase()}`;
    gamepadBadge.classList.add('connected');
    gamepadBadge.classList.toggle('active-input', !!hasInput);
  }

  window.addEventListener('gamepadconnected', (e) => {
    activePadIndex = e.gamepad.index;
    updateGamepadBadge(e.gamepad, true);
    pulseGamepadRumble(e.gamepad, 0.45, 0.75, 110);
    flashBanner(`USB-C CONTROLLER READY: ${cleanPadName(e.gamepad.id)}`, false);
  });

  window.addEventListener('gamepaddisconnected', (e) => {
    if (activePadIndex === e.gamepad.index) activePadIndex = null;
    updateGamepadBadge(null, false);
    flashBanner('Gamepad disconnected', true);
  });

  function getActiveUsbGamepad() {
    if (!navigator.getGamepads) return null;
    const pads = navigator.getGamepads();
    if (!pads) return null;
    if (activePadIndex != null && pads[activePadIndex]?.connected) {
      return pads[activePadIndex];
    }
    for (const p of pads) {
      if (p && p.connected) {
        activePadIndex = p.index;
        return p;
      }
    }
    return null;
  }

  function latchButton(name, pressed, action) {
    if (pressed && !padLatches[name]) {
      padLatches[name] = true;
      action();
    } else if (!pressed) {
      padLatches[name] = false;
    }
  }

  function pollUsbGamepadFrame(dtSec) {
    const gp = getActiveUsbGamepad();
    if (!gp) {
      updateGamepadBadge(null, false);
      return null;
    }

    const b = gp.buttons || [];
    const ax = gp.axes || [];
    const btnPressed = (i) => !!(b[i] && (b[i].pressed || b[i].value > 0.55));
    const btnVal = (i) => (b[i] ? b[i].value : 0);

    // Edge-triggered global actions (work in both Build & Drive!)
    latchButton('start', btnPressed(9), () => toggleBuildDrive());
    latchButton('back', btnPressed(8), () => returnToBay());
    latchButton('camY', btnPressed(3), () => cycleCamera());
    latchButton('saveX', btnPressed(2), () => doQuicksave());
    latchButton('loadB', btnPressed(1), () => doQuickload());
    latchButton('r3', btnPressed(11), () => {
      cam.cabLookYaw = 0;
      cam.cabLookPitch = -0.05;
      cam.yaw = 0.62;
      cam.pitch = 0.34;
    });

    // LB / RB preset cycling in Build mode
    if (uiState.mode === 'build') {
      latchButton('lb', btnPressed(4), () => {
        currentPresetIdx = (currentPresetIdx - 1 + PRESET_ORDER.length) % PRESET_ORDER.length;
        sim.load_preset(PRESET_ORDER[currentPresetIdx]);
        syncLabInputsFromBlueprint(JSON.parse(sim.state_json()).blueprint);
        refreshSnapshot(true);
      });
      latchButton('rb', btnPressed(5), () => {
        currentPresetIdx = (currentPresetIdx + 1) % PRESET_ORDER.length;
        sim.load_preset(PRESET_ORDER[currentPresetIdx]);
        syncLabInputsFromBlueprint(JSON.parse(sim.state_json()).blueprint);
        refreshSnapshot(true);
      });
      latchButton('dleft', btnPressed(14), () => {
        const idx = (TOOL_ORDER.indexOf(uiState.tool) - 1 + TOOL_ORDER.length) % TOOL_ORDER.length;
        selectTool(TOOL_ORDER[idx]);
      });
      latchButton('dright', btnPressed(15), () => {
        const idx = (TOOL_ORDER.indexOf(uiState.tool) + 1) % TOOL_ORDER.length;
        selectTool(TOOL_ORDER[idx]);
      });
      if (btnPressed(12)) cam.dist = clamp(cam.dist - 5.5 * dtSec, 2.5, 16.0);
      if (btnPressed(13)) cam.dist = clamp(cam.dist + 5.5 * dtSec, 2.5, 16.0);
    }

    // Right Stick smooth camera look (1st-person Biostasis Cab head-turn OR 3D Orbit!)
    const lookX = applyDeadzoneCurve(ax[2] || 0, 0.12, 1.25);
    const lookY = applyDeadzoneCurve(ax[3] || 0, 0.12, 1.25);
    if (Math.abs(lookX) > 0 || Math.abs(lookY) > 0) {
      if (uiState.camMode === 'cab') {
        cam.cabLookYaw = clamp(cam.cabLookYaw - lookX * 2.4 * dtSec, -1.45, 1.45);
        cam.cabLookPitch = clamp(cam.cabLookPitch - lookY * 1.9 * dtSec, -0.75, 0.65);
      } else {
        cam.yaw -= lookX * 2.4 * dtSec;
        cam.pitch = clamp(cam.pitch + lookY * 1.8 * dtSec, 0.06, 1.38);
      }
    }

    // Analog Driving Inputs: RT (7) = Throttle, LT (6) = Brake/Reverse, L-Stick X (0) = Steer, A (0)/RB (5) = Drift
    const stickSteer = applyDeadzoneCurve(ax[0] || 0, 0.10, 1.35);
    const dpadSteer = (uiState.mode === 'drive')
      ? ((btnPressed(15) ? 1 : 0) - (btnPressed(14) ? 1 : 0))
      : 0;
    const steer = Math.abs(stickSteer) >= Math.abs(dpadSteer) ? stickSteer : dpadSteer;

    const rt = btnVal(7);
    const lt = btnVal(6);
    const dpadGas = (uiState.mode === 'drive' && btnPressed(12)) ? 1 : 0;
    const dpadBrake = (uiState.mode === 'drive' && btnPressed(13)) ? 1 : 0;
    const throttle = clamp(Math.max(rt, dpadGas), 0, 1);
    const brake = clamp(Math.max(lt, dpadBrake), 0, 1);
    const handbrake = uiState.mode === 'drive' && (btnPressed(0) || btnPressed(5));

    const anyActivity = throttle > 0.04 || brake > 0.04 || Math.abs(steer) > 0.04
      || Math.abs(lookX) > 0.04 || Math.abs(lookY) > 0.04 || handbrake;
    updateGamepadBadge(gp, anyActivity);

    // Physical USB-C Dual-Rumble Feedback during Drive!
    const nowMs = performance.now();
    if (latestSnap.broken_struts > prevBrokenCount) {
      pulseGamepadRumble(gp, 1.0, 1.0, 260);
    }
    prevBrokenCount = latestSnap.broken_struts || 0;

    if ((latestSnap.broken_gantry_joints || 0) > prevBrokenGantry) {
      pulseGamepadRumble(gp, 1.0, 0.92, 280);
    } else if ((latestSnap.broken_workshop_joints || 0) > prevBrokenProps) {
      pulseGamepadRumble(gp, 0.65, 0.45, 115);
    }

    if (uiState.mode === 'drive' && nowMs - lastRumbleMs > 75) {
      const shock = clamp((latestSnap.impact_g - 1.1) / 4.5, 0, 1);
      const stressBuzz = clamp(((latestSnap.max_stress_ratio || 0) - 0.72) * 2.2, 0, 0.65);
      const curbOrSlide = (latestSnap.surface_label === 'CURB WASHBOARD' && latestSnap.speed_mps > 1.5)
        ? 0.35
        : ((handbrake && latestSnap.speed_mps > 3.0) ? 0.25 : 0);
      const strong = Math.max(shock, latestSnap.rolled_over ? 0.35 : 0);
      const weak = Math.max(stressBuzz, curbOrSlide, throttle * 0.08);
      if (strong > 0.05 || weak > 0.07) {
        pulseGamepadRumble(gp, strong, weak, 85);
        lastRumbleMs = nowMs;
      }
    }

    return { throttle, brake, steer, handbrake };
  }

  function readDriveControls(xrInputSources, usbPadCtrl) {
    let throttle = (keys.has('w') || keys.has('arrowup')) ? 1 : 0;
    let brake = (keys.has('s') || keys.has('arrowdown')) ? 1 : 0;
    let steer = ((keys.has('d') || keys.has('arrowright')) ? 1 : 0)
              - ((keys.has('a') || keys.has('arrowleft')) ? 1 : 0);
    let handbrake = keys.has(' ');

    if (usbPadCtrl) {
      throttle = Math.max(throttle, usbPadCtrl.throttle);
      brake = Math.max(brake, usbPadCtrl.brake);
      if (Math.abs(usbPadCtrl.steer) > Math.abs(steer)) steer = usbPadCtrl.steer;
      if (usbPadCtrl.handbrake) handbrake = true;
    }

    if (xrInputSources) {
      for (const src of xrInputSources) {
        const gp = src.gamepad;
        if (!gp) continue;
        if (src.handedness === 'right') {
          throttle = Math.max(throttle, gp.buttons[0]?.value || 0);
          if (gp.axes.length >= 4 && Math.abs(gp.axes[2]) > 0.1) steer = gp.axes[2];
          if (gp.buttons[4]?.pressed) handbrake = true;
          if (gp.buttons[5]?.pressed && !uiState._vrQuickloadLatch) {
            uiState._vrQuickloadLatch = true;
            doQuickload();
          } else if (!gp.buttons[5]?.pressed) {
            uiState._vrQuickloadLatch = false;
          }
        } else if (src.handedness === 'left') {
          brake = Math.max(brake, gp.buttons[0]?.value || 0);
          if (gp.axes.length >= 4 && Math.abs(gp.axes[2]) > 0.1) steer = gp.axes[2];
          if (gp.buttons[1]?.pressed && !uiState._vrModeLatch) {
            uiState._vrModeLatch = true;
            toggleBuildDrive();
          } else if (!gp.buttons[1]?.pressed) {
            uiState._vrModeLatch = false;
          }
        }
      }
    }
    uiState.steerVisual = steer;
    return { throttle, brake, steer, handbrake };
  }

  let lastTime = performance.now();
  let accum = 0;

  function stepSimulation(now, xrInputs) {
    const dt = Math.min(0.05, (now - lastTime) / 1000);
    lastTime = now;
    const usbPadCtrl = pollUsbGamepadFrame(dt);
    accum += dt;
    const fixedDt = 1 / 120;
    const ticks = Math.floor(accum / fixedDt);
    if (ticks > 0) {
      accum -= ticks * fixedDt;
      const isDriving = uiState.mode === 'drive';
      const ctrl = isDriving
        ? readDriveControls(xrInputs, usbPadCtrl)
        : { throttle: 0, brake: 0, steer: 0, handbrake: false };
      sim.step_ticks(
        ticks,
        ctrl.throttle,
        ctrl.brake,
        ctrl.steer,
        ctrl.handbrake,
        isDriving,
        uiState.autopilot
      );
      refreshSnapshot(false);

      const curGantry = latestSnap.broken_gantry_joints || 0;
      const curProps = latestSnap.broken_workshop_joints || 0;
      const curCollapsed = !!latestSnap.workshop_collapsed;
      if (isDriving) {
        if (curCollapsed && !prevCollapsed) {
          flashBanner('WORKSHOP GANTRY COLLAPSED — ROOF FRAME DOWN!', true);
        } else if (curGantry > prevBrokenGantry) {
          flashBanner('GANTRY POST SHEARED OFF ITS ANCHOR BOLTS!', false);
        } else if (curProps > prevBrokenProps) {
          flashBanner('YARD BOLLARD SMASHED!', false);
        }
      }
      prevBrokenGantry = curGantry;
      prevBrokenProps = curProps;
      prevCollapsed = curCollapsed;
    }
  }

  function desktopLoop(now) {
    if (xrSession) return;
    stepSimulation(now, null);

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.floor(canvas.clientWidth * dpr);
    const h = Math.floor(canvas.clientHeight * dpr);
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }

    const gl = renderer.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.enable(gl.DEPTH_TEST);
    gl.clearColor(0.11, 0.13, 0.18, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    uiState.insideCab = uiState.camMode === 'cab';
    renderer.updateDynamicScene(latestSnap, uiState);

    const proj = mat4Perspective((64 * Math.PI) / 180, w / Math.max(1, h), 0.08, 180.0);

    let eye, target, up = [0, 1, 0];
    if (uiState.camMode === 'cab') {
      eye = chassisToWorld(latestSnap, latestSnap.cab_eye_local);
      const cy = Math.cos(cam.cabLookYaw), sy = Math.sin(cam.cabLookYaw);
      const cp = Math.cos(cam.cabLookPitch), sp = Math.sin(cam.cabLookPitch);
      const worldDir = quatRotate(latestSnap.rot, [-sy * cp, sp, -cy * cp]);
      target = [eye[0] + worldDir[0], eye[1] + worldDir[1], eye[2] + worldDir[2]];
      up = quatRotate(latestSnap.rot, [0, 1, 0]);
    } else if (uiState.camMode === 'chase') {
      const fwd = quatRotate(latestSnap.rot, [0, 0, -1]);
      const flatF = normalize3([fwd[0], 0, fwd[2]]);
      target = [latestSnap.pos[0], latestSnap.pos[1] + 0.7, latestSnap.pos[2]];
      eye = [target[0] - flatF[0] * 6.5, target[1] + 2.6, target[2] - flatF[2] * 6.5];
    } else {
      target = [latestSnap.pos[0], Math.max(0.85, latestSnap.pos[1]), latestSnap.pos[2]];
      eye = [
        target[0] + Math.sin(cam.yaw) * Math.cos(cam.pitch) * cam.dist,
        target[1] + Math.sin(cam.pitch) * cam.dist,
        target[2] + Math.cos(cam.yaw) * Math.cos(cam.pitch) * cam.dist,
      ];
    }

    lastEyePos = eye;
    lastTargetPos = target;
    lastProjMatrix = mat4Mul(proj, mat4LookAt(eye, target, up));
    renderer.renderView(lastProjMatrix, eye, { x: 0, y: 0, width: w, height: h });

    requestAnimationFrame(desktopLoop);
  }

  function xrLoop(now, frame) {
    const session = frame.session;
    session.requestAnimationFrame(xrLoop);
    stepSimulation(now, session.inputSources);

    const pose = frame.getViewerPose(xrRefSpace);
    if (!pose) return;

    uiState.insideCab = true;
    renderer.updateDynamicScene(latestSnap, uiState);

    const gl = renderer.gl;
    const glLayer = session.renderState.baseLayer;
    gl.bindFramebuffer(gl.FRAMEBUFFER, glLayer.framebuffer);
    gl.enable(gl.DEPTH_TEST);
    gl.clearColor(0.11, 0.13, 0.18, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    const seatWorld = chassisToWorld(latestSnap, latestSnap.cab_eye_local);
    for (const view of pose.views) {
      const vp = glLayer.getViewport(view);
      const hp = view.transform.position;
      const headOffset = quatRotate(latestSnap.rot, [hp.x, hp.y, hp.z]);
      const eyeWorld = [seatWorld[0] + headOffset[0], seatWorld[1] + headOffset[1], seatWorld[2] + headOffset[2]];
      const hq = view.transform.orientation;
      const combinedRot = [
        latestSnap.rot[3] * hq.x + latestSnap.rot[0] * hq.w + latestSnap.rot[1] * hq.z - latestSnap.rot[2] * hq.y,
        latestSnap.rot[3] * hq.y - latestSnap.rot[0] * hq.z + latestSnap.rot[1] * hq.w + latestSnap.rot[2] * hq.x,
        latestSnap.rot[3] * hq.z + latestSnap.rot[0] * hq.y - latestSnap.rot[1] * hq.x + latestSnap.rot[2] * hq.w,
        latestSnap.rot[3] * hq.w - latestSnap.rot[0] * hq.x - latestSnap.rot[1] * hq.y - latestSnap.rot[2] * hq.z,
      ];
      const fwd = quatRotate(combinedRot, [0, 0, -1]);
      const up = quatRotate(combinedRot, [0, 1, 0]);
      const viewMat = mat4LookAt(eyeWorld, [eyeWorld[0] + fwd[0], eyeWorld[1] + fwd[1], eyeWorld[2] + fwd[2]], up);
      renderer.renderView(mat4Mul(view.projectionMatrix, viewMat), eyeWorld, vp);
    }
  }

  requestAnimationFrame(desktopLoop);
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function cross3(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

function normalize3(v) {
  const l = Math.hypot(v[0], v[1], v[2]) || 1;
  return [v[0] / l, v[1] / l, v[2] / l];
}

boot().catch((err) => {
  const b = document.getElementById('verdictBanner');
  if (b) {
    b.textContent = 'Boot error: ' + err.message;
    b.classList.add('danger');
  }
  console.error(err);
});
