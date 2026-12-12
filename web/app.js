import init, { WasmSim } from './pkg/dbd_wasm.js';
import {
  Renderer,
  SWATCH_PALETTE,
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
  sculpt: 'SCULPT HULL: Click any glowing face to sprout a 0.50m block/wedge & auto-solve internal 3D Warren trusses! Hold Shift+Click to carve.',
  wheel: 'RESIZABLE 3D WHEEL: Click any hull side to slap on wishbone wheels, or drag an existing wheel (Up/Down = Radius, Left/Right = Width)!',
  engine: 'VOLUMETRIC ENGINE (L×W×H): Click anywhere (nose, mid, tail, roof, twin!) to drop/select an engine; scale W×H×L for Torque + Alternator kW!',
  gear: 'HARDPOINT GEAR: Click any surface on the Cab or hull to bolt on Night Floodlights (4.5 kW), Starter Winch (3 kW), or Radar/Cam Pod (8 kW).',
  strip: 'STRIP / CARVE: Click any wheel, engine, floodlight/winch/cam, or hull block to strip it off cleanly.',
  move: 'PRO DRAG NODE: Left-drag any gold frame node on X/Z (hold Shift while dragging to raise stilts or slam height!).',
  extrude: 'PRO WELD TUBE: Drag from any gold node to hand-weld a 0.25m steel beam.',
  track: 'WRAP TRACK BELT: Click Wheel 1, then Wheel 2 on the same side to wrap/unwrap a Tank Track!',
  cab: 'RELOCATE CAB: Click any frame node to relocate your Sealed Biostasis Cockpit.',
};

const DRIVETRAIN_LABELS = {
  fwd: 'FRONT PULL (FWD)',
  rwd: 'REAR PUSH (RWD)',
  awd_lsd: 'ALL-WHEEL (AWD)',
  locked4x4: 'LOCKED CRAWLER',
};

const SUSP_LABELS = {
  coilover: 'STREET COIL',
  trailing_arm: 'BAJA TRAILING',
  live_axle: 'SOLID AXLE + ARB',
};

const TIRE_LABELS = {
  pneumatic: 'BALLOON GRIP',
  solid: 'SOLID SCRAP RIM',
};

const PLATING_LABELS = {
  bare_skeleton: 'BARE SKELETON',
  sheet_skin: 'SCRAP SHEET SKIN',
  heavy_armor: 'HEAVY ARMOR',
};

async function boot() {
  await init();
  const sim = new WasmSim();

  const canvas = document.getElementById('glCanvas');
  const renderer = new Renderer(canvas, sim);
  const topBarEl = document.querySelector('.top-bar');
  if (topBarEl && typeof ResizeObserver !== 'undefined') {
    const syncTopBarHeight = () => {
      document.documentElement.style.setProperty('--topbar-h', `${topBarEl.offsetHeight}px`);
    };
    syncTopBarHeight();
    new ResizeObserver(syncTopBarHeight).observe(topBarEl);
  }

  const btnModeToggle = document.getElementById('btnModeToggle');
  const btnCamera = document.getElementById('btnCamera');
  const btnNightMode = document.getElementById('btnNightMode');
  const btnCareerToggle = document.getElementById('btnCareerToggle');
  const btnEnterVR = document.getElementById('btnEnterVR');
  const salvageReticle = document.getElementById('salvageReticle');
  const reticleRing = document.getElementById('reticleRing');
  const reticleReadout = document.getElementById('reticleReadout');
  const winchDriveBar = document.getElementById('winchDriveBar');
  const btnWinchMode = document.getElementById('btnWinchMode');
  const btnWinchFire = document.getElementById('btnWinchFire');
  const btnWinchDrop = document.getElementById('btnWinchDrop');
  const btnDeployCrew = document.getElementById('btnDeployCrew');
  const lblJunkBits = document.getElementById('lblJunkBits');
  const lblRecycleYield = document.getElementById('lblRecycleYield');
  const lblRigCost = document.getElementById('lblRigCost');
  const lblStealthSig = document.getElementById('lblStealthSig');
  const valWinchTier = document.getElementById('valWinchTier');
  const btnWinchTierPrev = document.getElementById('btnWinchTierPrev');
  const btnWinchTierNext = document.getElementById('btnWinchTierNext');
  const byteUnlockList = document.getElementById('byteUnlockList');
  const btnScrapeByte = document.getElementById('btnScrapeByte');
  const btnRespawnSalvage = document.getElementById('btnRespawnSalvage');
  const gamepadBadge = document.getElementById('gamepadBadge');
  const btnNucleus = document.getElementById('btnNucleus');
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

  // Sub-bar & Stepper DOM references
  const subSculpt = document.getElementById('subSculpt');
  const subWheel = document.getElementById('subWheel');
  const subEngine = document.getElementById('subEngine');
  const subGear = document.getElementById('subGear');
  const subProTubes = document.getElementById('subProTubes');
  const btnProTubesToggle = document.getElementById('btnProTubesToggle');

  const rngWheelRadius = document.getElementById('rngWheelRadius');
  const rngWheelWidth = document.getElementById('rngWheelWidth');
  const lblWheelR = document.getElementById('lblWheelR');
  const lblWheelW = document.getElementById('lblWheelW');

  const rngEngW = document.getElementById('rngEngW');
  const rngEngH = document.getElementById('rngEngH');
  const rngEngL = document.getElementById('rngEngL');
  const lblEngW = document.getElementById('lblEngW');
  const lblEngH = document.getElementById('lblEngH');
  const lblEngL = document.getElementById('lblEngL');
  const lblEngSpec = document.getElementById('lblEngSpec');

  const valStepDrive = document.getElementById('valStepDrive');
  const valStepSusp = document.getElementById('valStepSusp');
  const valStepTire = document.getElementById('valStepTire');
  const valStepPlate = document.getElementById('valStepPlate');
  const valStepPaint = document.getElementById('valStepPaint');
  const rowStepPaint = document.getElementById('rowStepPaint');
  const lblPowerKw = document.getElementById('lblPowerKw');
  const barPowerFill = document.getElementById('barPowerFill');
  const lblVisPct = document.getElementById('lblVisPct');
  const barVisFill = document.getElementById('barVisFill');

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
    nightMode: false,
    tool: 'sculpt',
    sculptShape: 'block',
    gearKind: 'floodlight',
    wheelRadius: 0.44,
    wheelWidth: 0.34,
    engSize: [2, 1, 2],
    selectedWheelMountId: null,
    selectedGridWheelId: null,
    selectedMotorMountId: null,
    selectedGridEngineId: null,
    selectedNodeId: null,
    hoverNodeId: null,
    hoverGhost: null,
    pendingWheelId: null,
    selectedCockpitSlot: null,
    previewExtrude: null,
    showRawNodes: false,
    proDrawerOpen: false,
    steerVisual: 0,
    autopilot: false,
    holdWinchReel: false,
  };

  const cam = {
    yaw: 0.64,
    pitch: 0.36,
    dist: 6.2,
    cabLookYaw: 0,
    cabLookPitch: -0.06,
    orbiting: false,
    lastX: 0,
    lastY: 0,
  };

  let activeDrag = null;
  let latestSnap = JSON.parse(sim.state_json());
  let ghostRadarVals = null;
  let prevRadarVals = extractRadarArray(latestSnap.summary.radar);
  let prevBrokenGantry = 0;
  let prevBrokenProps = 0;
  let prevCollapsed = false;
  let lastProjMatrix = null;
  let lastEyePos = [0, 2, 5];
  let lastTargetPos = [0, 1, 0];

  function extractRadarArray(r) {
    return [r.punch, r.climb, r.nimble, r.planted, r.clearance, r.heft];
  }

  function snapshotRadarBeforeEdit() {
    ghostRadarVals = [...prevRadarVals];
  }

  function toggleNightMode() {
    uiState.nightMode = !uiState.nightMode;
    btnNightMode.textContent = uiState.nightMode ? '🌙 PITCH NIGHT (L)' : '☀ DAYLIGHT (L)';
    btnNightMode.classList.toggle('is-night', uiState.nightMode);
    const lights = latestSnap.summary?.floodlight_count || 0;
    if (uiState.nightMode) {
      flashBanner(
        lights > 0
          ? `PITCH NIGHT ACTIVE — ${lights} FLOODLIGHT${lights > 1 ? 'S' : ''} ILLUMINATING PROVING YARD!`
          : 'PITCH NIGHT ACTIVE — NO FLOODLIGHTS MOUNTED! SELECT GEAR (4) TO BOLT ON LIGHTS!',
        lights === 0
      );
    } else {
      flashBanner('DAYLIGHT RESTORED', false);
    }
  }
  btnNightMode.addEventListener('click', toggleNightMode);

  let lastSalvageEvent = null;
  btnCareerToggle?.addEventListener('click', () => {
    snapshotRadarBeforeEdit();
    const isCareer = sim.toggle_career_mode();
    if (uiState.mode === 'drive') {
      toggleBuildDrive();
    } else {
      refreshSnapshot(true);
    }
    syncLabInputsFromBlueprint(latestSnap.blueprint);
    flashBanner(
      isCareer
        ? 'SALVAGE RUN ACTIVE — 540 JUNK BITS · 60% RECYCLE YIELD · HAUL INTACT SALVAGE BYTES!'
        : 'SANDBOX MODE — UNLIMITED PARTS & ALL WINCH TIERS UNLOCKED!',
      false
    );
  });

  btnWinchMode?.addEventListener('click', () => {
    sim.toggle_winch_mode();
    refreshSnapshot(true);
  });
  btnWinchFire?.addEventListener('pointerdown', () => {
    sim.trigger_winch_fire();
    uiState.holdWinchReel = true;
  });
  window.addEventListener('pointerup', () => {
    uiState.holdWinchReel = false;
  });
  btnWinchDrop?.addEventListener('click', () => {
    sim.trigger_winch_release();
  });
  btnDeployCrew?.addEventListener('click', () => {
    sim.trigger_deploy_crew();
  });
  btnWinchTierPrev?.addEventListener('click', () => {
    sim.step_winch_tier(-1);
    refreshSnapshot(true);
  });
  btnWinchTierNext?.addEventListener('click', () => {
    sim.step_winch_tier(1);
    refreshSnapshot(true);
  });
  btnScrapeByte?.addEventListener('click', () => {
    sim.scrape_together_unlock();
    refreshSnapshot(true);
  });
  btnRespawnSalvage?.addEventListener('click', () => {
    sim.reset_salvage_expedition();
    refreshSnapshot(true);
  });

  btnNucleus.addEventListener('click', () => {
    snapshotRadarBeforeEdit();
    sim.strip_to_cab_nucleus();
    selectTool('sculpt');
    refreshSnapshot(true);
    flashBanner('SEALED BIOSTASIS CAB NUCLEUS READY — CLICK ANY FACE TO SPROUT YOUR RIG!', false);
  });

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

  function updateEngineSpecLabel() {
    const [w, h, l] = uiState.engSize;
    const vol = w * h * l;
    const kw = Math.round(8 + 10 * vol);
    const kg = Math.round(95 * Math.pow(vol, 0.84));
    const cylName = vol <= 1 ? 'PIT 2-CYL' : (vol <= 2 ? 'INLINE-4' : (vol <= 4 ? 'SCRAP V8' : (vol <= 8 ? 'BLOWN V12' : 'LEVIATHAN DIESEL')));
    lblEngW.textContent = String(w);
    lblEngH.textContent = String(h);
    lblEngL.textContent = String(l);
    lblEngSpec.textContent = `${w}×${h}×${l} ${cylName} · ${kw} kW · ${kg} kg`;
  }
  updateEngineSpecLabel();

  // Sub-bar interactions
  document.querySelectorAll('[data-shape]').forEach((btn) => {
    btn.addEventListener('click', () => {
      uiState.sculptShape = btn.dataset.shape;
      document.querySelectorAll('[data-shape]').forEach((b) => b.classList.toggle('active', b === btn));
    });
  });

  document.querySelectorAll('[data-gear]').forEach((btn) => {
    btn.addEventListener('click', () => {
      uiState.gearKind = btn.dataset.gear;
      document.querySelectorAll('[data-gear]').forEach((b) => b.classList.toggle('active', b === btn));
    });
  });

  function applyWheelSliderEdit(recordUndo) {
    uiState.wheelRadius = Number(rngWheelRadius.value);
    uiState.wheelWidth = Number(rngWheelWidth.value);
    lblWheelR.textContent = uiState.wheelRadius.toFixed(2) + 'm';
    lblWheelW.textContent = uiState.wheelWidth.toFixed(2) + 'm';

    const targetId = uiState.selectedGridWheelId ?? uiState.selectedWheelMountId;
    if (targetId != null) {
      if (recordUndo) snapshotRadarBeforeEdit();
      sim.resize_wheel_live(targetId, uiState.wheelRadius, uiState.wheelWidth, recordUndo);
      refreshSnapshot(true);
    }
  }
  rngWheelRadius.addEventListener('pointerdown', () => snapshotRadarBeforeEdit());
  rngWheelWidth.addEventListener('pointerdown', () => snapshotRadarBeforeEdit());
  rngWheelRadius.addEventListener('input', () => applyWheelSliderEdit(false));
  rngWheelWidth.addEventListener('input', () => applyWheelSliderEdit(false));
  rngWheelRadius.addEventListener('change', () => applyWheelSliderEdit(true));
  rngWheelWidth.addEventListener('change', () => applyWheelSliderEdit(true));

  document.querySelectorAll('[data-wheel-preset]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const [r, w] = btn.dataset.wheelPreset.split(',').map(Number);
      uiState.wheelRadius = r;
      uiState.wheelWidth = w;
      rngWheelRadius.value = String(r);
      rngWheelWidth.value = String(w);
      lblWheelR.textContent = r.toFixed(2) + 'm';
      lblWheelW.textContent = w.toFixed(2) + 'm';
      snapshotRadarBeforeEdit();
      sim.resize_all_wheels_live(r, w, true);
      refreshSnapshot(true);
    });
  });

  function applyEngineSliderEdit(recordUndo) {
    uiState.engSize = [Number(rngEngW.value), Number(rngEngH.value), Number(rngEngL.value)];
    updateEngineSpecLabel();
    let eid = uiState.selectedGridEngineId;
    if (eid == null && latestSnap.blueprint.grid_spec?.engines?.length) {
      eid = latestSnap.blueprint.grid_spec.engines[0].id;
      uiState.selectedGridEngineId = eid;
    }
    if (eid != null) {
      if (recordUndo) snapshotRadarBeforeEdit();
      sim.resize_engine_live(eid, uiState.engSize[0], uiState.engSize[1], uiState.engSize[2], recordUndo);
      refreshSnapshot(true);
    }
  }
  [rngEngW, rngEngH, rngEngL].forEach((el) => {
    el.addEventListener('pointerdown', () => snapshotRadarBeforeEdit());
    el.addEventListener('input', () => applyEngineSliderEdit(false));
    el.addEventListener('change', () => applyEngineSliderEdit(true));
  });

  // Compromise Radar Left/Right (`◀ OPTION ▶`) Trade-Off Steppers!
  document.querySelectorAll('[data-step-cat]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const cat = btn.dataset.stepCat;
      const dir = Number(btn.dataset.stepDir) || 1;
      snapshotRadarBeforeEdit();
      sim.step_archetype_option(cat, dir);
      refreshSnapshot(true);
      syncLabInputsFromBlueprint(latestSnap.blueprint);
    });
  });

  btnProTubesToggle.addEventListener('click', () => {
    uiState.proDrawerOpen = !uiState.proDrawerOpen;
    btnProTubesToggle.classList.toggle('active', uiState.proDrawerOpen);
    updateSubBarVisibility();
  });

  function updateSubBarVisibility() {
    const t = uiState.tool;
    subSculpt.hidden = t !== 'sculpt';
    subWheel.hidden = t !== 'wheel';
    subEngine.hidden = t !== 'engine';
    subGear.hidden = t !== 'gear';
    const isProTool = ['move', 'extrude', 'track', 'cab'].includes(t);
    subProTubes.hidden = !(uiState.proDrawerOpen || isProTool);
    uiState.showRawNodes = isProTool || uiState.proDrawerOpen;
  }

  function selectTool(tool) {
    uiState.tool = tool;
    uiState.pendingWheelId = null;
    uiState.previewExtrude = null;
    uiState.hoverGhost = null;

    // Auto-select first wheel or engine when switching to Wheel / Engine tools so sliders work immediately!
    if (tool === 'wheel') {
      const gw = latestSnap.blueprint.grid_spec?.wheels?.[0];
      const bw = latestSnap.blueprint.wheels?.[0];
      if (gw && uiState.selectedGridWheelId == null) {
        uiState.selectedGridWheelId = gw.id;
        uiState.wheelRadius = gw.radius_m;
        uiState.wheelWidth = gw.width_m;
      } else if (bw && uiState.selectedWheelMountId == null) {
        uiState.selectedWheelMountId = bw.id;
        uiState.wheelRadius = bw.custom_radius_m ?? (bw.size === 'small' ? 0.28 : (bw.size === 'monster' ? 0.70 : 0.42));
        uiState.wheelWidth = bw.custom_width_m ?? (bw.size === 'small' ? 0.22 : (bw.size === 'monster' ? 0.54 : 0.32));
      }
      rngWheelRadius.value = String(uiState.wheelRadius);
      rngWheelWidth.value = String(uiState.wheelWidth);
      lblWheelR.textContent = uiState.wheelRadius.toFixed(2) + 'm';
      lblWheelW.textContent = uiState.wheelWidth.toFixed(2) + 'm';
    } else if (tool === 'engine') {
      const ge = latestSnap.blueprint.grid_spec?.engines?.[0];
      const bm = latestSnap.blueprint.mounts?.find((m) => m.kind === 'motor');
      if (ge) {
        uiState.selectedGridEngineId = ge.id;
        uiState.engSize = [...ge.size_cells];
        rngEngW.value = String(ge.size_cells[0]);
        rngEngH.value = String(ge.size_cells[1]);
        rngEngL.value = String(ge.size_cells[2]);
        updateEngineSpecLabel();
      }
      if (bm) uiState.selectedMotorMountId = bm.id;
    }

    document.querySelectorAll('.tool-row .tool-btn').forEach((b) => {
      b.classList.toggle('active', b.dataset.tool === tool);
    });
    document.querySelectorAll('#subProTubes [data-tool]').forEach((b) => {
      b.classList.toggle('active', b.dataset.tool === tool);
    });
    updateSubBarVisibility();
    toolHint.textContent = TOOL_HINTS[tool] || '';
  }

  document.querySelectorAll('[data-tool]').forEach((btn) => {
    btn.addEventListener('click', () => selectTool(btn.dataset.tool));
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
    } else if (k === 'l') {
      toggleNightMode();
    } else if (k === 'q') {
      doQuicksave();
    } else if (k === 'r') {
      doQuickload();
    } else if (k === 'b') {
      returnToBay();
    } else if (k === 'p') {
      startProvingCircuit();
    } else if (k === 'v') {
      sim.toggle_winch_mode();
      refreshSnapshot(true);
    } else if (k === 'f' && uiState.mode === 'drive' && !e.repeat) {
      sim.trigger_winch_fire();
    } else if (k === 'x' && uiState.mode === 'drive' && !e.repeat) {
      sim.trigger_winch_release();
    } else if (k === 'h' && uiState.mode === 'drive' && !e.repeat) {
      sim.trigger_deploy_crew();
    } else if (k === 'm') {
      chkSymmetry.checked = !chkSymmetry.checked;
      sim.set_symmetry(chkSymmetry.checked);
      refreshSnapshot(true);
    } else if ((e.metaKey || e.ctrlKey) && k === 'z') {
      e.preventDefault();
      snapshotRadarBeforeEdit();
      if (sim.undo()) refreshSnapshot(true);
    } else if (uiState.mode === 'build') {
      const toolMap = {
        '1': 'sculpt',
        '2': 'wheel',
        '3': 'engine',
        '4': 'gear',
        '5': 'strip',
        'x': 'strip',
        '0': 'strip',
      };
      if (toolMap[k]) selectTool(toolMap[k]);
    }
  });
  window.addEventListener('keyup', (e) => keys.delete(e.key.toLowerCase()));

  function toggleBuildDrive() {
    if (uiState.mode === 'build') {
      sim.commit_welds_for_drive();
      uiState.mode = 'drive';
      uiState.hoverGhost = null;
      document.body.classList.add('mode-drive');
      builderBar.classList.add('hidden');
      if (salvageReticle) salvageReticle.hidden = false;
      if (winchDriveBar) winchDriveBar.hidden = false;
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
      if (salvageReticle) salvageReticle.hidden = true;
      if (winchDriveBar) winchDriveBar.hidden = true;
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
      chase: 'CAM: 3RD-PERSON CHASE (C)',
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
      uiState.hoverGhost = null;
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
  function flashBanner(msg, isErr, holdMs = 2200) {
    verdictBanner.textContent = msg;
    verdictBanner.classList.toggle('danger', !!isErr);
    clearTimeout(flashTimer);
    flashTimer = setTimeout(() => updateHudFromSnapshot(latestSnap, true), holdMs);
  }

  btnModeToggle.addEventListener('click', toggleBuildDrive);
  btnCamera.addEventListener('click', cycleCamera);
  chkSymmetry.addEventListener('change', () => {
    sim.set_symmetry(chkSymmetry.checked);
    refreshSnapshot(true);
  });
  btnUndo.addEventListener('click', () => {
    snapshotRadarBeforeEdit();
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
      snapshotRadarBeforeEdit();
      sim.load_preset(btn.dataset.preset);
      uiState.selectedGridWheelId = null;
      uiState.selectedWheelMountId = null;
      uiState.selectedGridEngineId = null;
      uiState.selectedMotorMountId = null;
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
      snapshotRadarBeforeEdit();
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

  // --- 3D Raycasting & Exact Voxel-Face / Part Picking ---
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

  function worldDirToChassisLocal(snap, worldDir) {
    const qConj = [-snap.rot[0], -snap.rot[1], -snap.rot[2], snap.rot[3]];
    return quatRotate(qConj, worldDir);
  }

  function intersectRayAABB(orig, dir, minB, maxB) {
    let tmin = 0.05;
    let tmax = 45.0;
    let hitNormal = [0, 1, 0];
    for (let axis = 0; axis < 3; axis++) {
      const invD = Math.abs(dir[axis]) > 1e-6 ? 1.0 / dir[axis] : 1e6;
      let t0 = (minB[axis] - orig[axis]) * invD;
      let t1 = (maxB[axis] - orig[axis]) * invD;
      let nSign = -1;
      if (invD < 0) {
        const tmp = t0; t0 = t1; t1 = tmp;
        nSign = 1;
      }
      if (t0 > tmin) {
        tmin = t0;
        hitNormal = [0, 0, 0];
        hitNormal[axis] = nSign;
      }
      if (t1 < tmax) tmax = t1;
      if (tmax < tmin) return null;
    }
    return {
      t: tmin,
      normal: hitNormal,
      point: [orig[0] + dir[0] * tmin, orig[1] + dir[1] * tmin, orig[2] + dir[2] * tmin],
    };
  }

  // Raycast all sculpted 0.50m GridCells + Sealed Biostasis Cab Nucleus (or virtual node cells on legacy presets!)
  function pickHullCellFace(px, py) {
    const rayW = screenRay(px, py);
    const origL = worldToChassisLocal(latestSnap, rayW.origin);
    const dirL = worldDirToChassisLocal(latestSnap, rayW.dir);
    const bp = latestSnap.blueprint;
    const grid = bp.grid_spec;

    const candidateCells = [];
    const seen = new Set();
    const pushCell = (c, isCab = false) => {
      const k = `${c[0]},${c[1]},${c[2]}`;
      if (!seen.has(k)) {
        seen.add(k);
        candidateCells.push({ cell: c, isCab });
      }
    };

    if (grid) {
      const cc = grid.cab_cell || [0, 0, 0];
      // Biostasis Cab Nucleus spans 3x2x3 visual footprint; include core + side/top cells for effortless face sprouting!
      for (const dx of [-1, 0, 1]) {
        for (const dy of [0, 1]) {
          for (const dz of [-1, 0, 1]) {
            if (dx === 0 && dz === 0) pushCell([cc[0], cc[1] + dy, cc[2]], true);
          }
        }
      }
      for (const c of grid.cells) pushCell(c.pos, c.pos[0] === cc[0] && c.pos[1] === cc[1] && c.pos[2] === cc[2]);
    } else {
      for (const n of bp.nodes) {
        const c = [
          Math.round(n.pos[0] / 0.5),
          Math.round((n.pos[1] - 0.75) / 0.5),
          Math.round(n.pos[2] / 0.5),
        ];
        pushCell(c, false);
      }
    }

    let best = null;
    // Also check full Biostasis Cab exterior bounding box so clicking any side of the blue Cab pod sprouts cleanly!
    const cabC = latestSnap.cab_center_local;
    const cabHit = intersectRayAABB(
      origL,
      dirL,
      [cabC[0] - 0.62, cabC[1] - 0.56, cabC[2] - 0.66],
      [cabC[0] + 0.62, cabC[1] + 0.56, cabC[2] + 0.66]
    );
    if (cabHit) {
      const surfCell = [
        Math.round((cabHit.point[0] + cabHit.normal[0] * 0.24) / 0.5),
        Math.round((cabHit.point[1] + cabHit.normal[1] * 0.24 - 0.75) / 0.5),
        Math.round((cabHit.point[2] + cabHit.normal[2] * 0.24) / 0.5),
      ];
      best = {
        t: cabHit.t,
        hitCell: grid?.cab_cell || [0, 0, 0],
        adjacentCell: surfCell,
        normal: cabHit.normal,
        pointLocal: cabHit.point,
        isCab: true,
      };
    }

    for (const item of candidateCells) {
      const [gx, gy, gz] = item.cell;
      const cx = gx * 0.5, cy = 0.75 + gy * 0.5, cz = gz * 0.5;
      const hit = intersectRayAABB(
        origL,
        dirL,
        [cx - 0.25, cy - 0.25, cz - 0.25],
        [cx + 0.25, cy + 0.25, cz + 0.25]
      );
      if (hit && (!best || hit.t < best.t)) {
        best = {
          t: hit.t,
          hitCell: item.cell,
          adjacentCell: [gx + hit.normal[0], gy + hit.normal[1], gz + hit.normal[2]],
          normal: hit.normal,
          pointLocal: hit.point,
          isCab: item.isCab,
        };
      }
    }
    return best;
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

  function pickNearestWheel(px, py, maxDistPx = 44) {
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

  function findGridWheelMatchingMount(wheelMount) {
    const gwList = latestSnap.blueprint.grid_spec?.wheels;
    if (!gwList || !wheelMount) return null;
    const np = latestSnap.blueprint.nodes.find((n) => n.id === wheelMount.node_id)?.pos;
    if (!np) return gwList[0] || null;
    const hx = np[0] + (wheelMount.hub_lateral_offset_m || 0);
    let best = null;
    let bestDist = Infinity;
    for (const gw of gwList) {
      const d = Math.hypot(gw.pos[0] - hx, gw.pos[1] - np[1], gw.pos[2] - np[2]);
      if (d < bestDist) {
        bestDist = d;
        best = gw;
      }
    }
    return best;
  }

  function pickNearestMotor(px, py, maxDistPx = 42) {
    let best = null;
    let bestD = Infinity;
    const nodeMap = deformedNodePosMap(latestSnap);
    for (const m of latestSnap.blueprint.mounts) {
      if (m.kind !== 'motor') continue;
      const np = nodeMap.get(m.node_id);
      if (!np) continue;
      const off = m.offset_override || [0, 0.24, 0];
      const wp = chassisToWorld(latestSnap, [np[0] + off[0], np[1] + off[1], np[2] + off[2]]);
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

  function findGridEngineMatchingMount(motorMount) {
    const geList = latestSnap.blueprint.grid_spec?.engines;
    if (!geList || !motorMount) return null;
    const np = latestSnap.blueprint.nodes.find((n) => n.id === motorMount.node_id)?.pos;
    if (!np) return geList[0] || null;
    const c = [Math.round(np[0] / 0.5), Math.round((np[1] - 0.75) / 0.5), Math.round(np[2] / 0.5)];
    return geList.find((e) => e.cell[0] === c[0] && e.cell[1] === c[1] && e.cell[2] === c[2]) || geList[0] || null;
  }

  function pickNearestAccessory(px, py, maxDistPx = 32) {
    const nodeMap = deformedNodePosMap(latestSnap);
    let best = null;
    let bestD = Infinity;
    for (const m of latestSnap.blueprint.mounts) {
      if (!['floodlight', 'radar_cam', 'winch', 'deckhand_berth'].includes(m.kind)) continue;
      const np = nodeMap.get(m.node_id);
      if (!np) continue;
      const off = m.offset_override || [0, 0.14, 0];
      const lp = [np[0] + off[0], np[1] + off[1], np[2] + off[2]];
      const pr = projectWorldToPixel(chassisToWorld(latestSnap, lp));
      if (!pr) continue;
      const d = Math.hypot(pr.px - px, pr.py - py);
      if (d <= maxDistPx && d < bestD) {
        bestD = d;
        best = { mount: m, localPos: lp };
      }
    }
    return best;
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

    const faceHit = pickHullCellFace(px, py);
    const hitWheel = pickNearestWheel(px, py);
    const hitMotor = pickNearestMotor(px, py);
    const hitAcc = pickNearestAccessory(px, py);
    const hitNode = uiState.showRawNodes ? pickNearestNode(px, py) : null;

    // 1. SCULPT HULL (Voxel Silhouette -> Live Auto-Solved 3D Spaceframe Truss!)
    if (uiState.tool === 'sculpt' && faceHit) {
      snapshotRadarBeforeEdit();
      if (e.shiftKey) {
        if (!faceHit.isCab) {
          sim.remove_grid_cell(faceHit.hitCell[0], faceHit.hitCell[1], faceHit.hitCell[2]);
          refreshSnapshot(true);
        } else {
          flashBanner('Sealed Biostasis Cab Nucleus cannot be deleted — sculpt around it!', true);
        }
      } else {
        const [gx, gy, gz] = faceHit.adjacentCell;
        sim.add_grid_cell(gx, gy, gz, uiState.sculptShape);
        refreshSnapshot(true);
      }
      return;
    }

    // 2. RESIZABLE 3D WHEEL (Click existing wheel to drag-resize Radius & Width; click hull side to slap on wheels!)
    if (uiState.tool === 'wheel') {
      if (hitWheel) {
        const gw = findGridWheelMatchingMount(hitWheel);
        uiState.selectedWheelMountId = hitWheel.id;
        uiState.selectedGridWheelId = gw ? gw.id : hitWheel.id;
        const startR = hitWheel.custom_radius_m ?? (hitWheel.size === 'small' ? 0.28 : (hitWheel.size === 'monster' ? 0.70 : 0.42));
        const startW = hitWheel.custom_width_m ?? (hitWheel.size === 'small' ? 0.22 : (hitWheel.size === 'monster' ? 0.54 : 0.32));
        uiState.wheelRadius = startR;
        uiState.wheelWidth = startW;
        rngWheelRadius.value = String(startR);
        rngWheelWidth.value = String(startW);
        lblWheelR.textContent = startR.toFixed(2) + 'm';
        lblWheelW.textContent = startW.toFixed(2) + 'm';

        snapshotRadarBeforeEdit();
        sim.begin_drag_snapshot();
        activeDrag = {
          kind: 'resize_wheel',
          targetId: uiState.selectedGridWheelId,
          startX: e.clientX,
          startY: e.clientY,
          startR,
          startW,
        };
        canvas.setPointerCapture(e.pointerId);
        refreshSnapshot(false);
        return;
      }
      if (faceHit) {
        snapshotRadarBeforeEdit();
        const pt = faceHit.pointLocal;
        const sideSign = Math.abs(faceHit.normal[0]) > 0.5
          ? faceHit.normal[0]
          : (pt[0] < -0.05 ? -1 : 1);
        const wx = Math.abs(pt[0]) < 0.45 ? sideSign * 0.85 : pt[0] + sideSign * (uiState.wheelWidth * 0.45 + 0.15);
        const wy = Math.max(0.50, Math.round(pt[1] / 0.25) * 0.25);
        const wz = Math.round(pt[2] / 0.25) * 0.25;
        const newId = sim.place_or_update_wheel(wx, wy, wz, uiState.wheelRadius, uiState.wheelWidth);
        uiState.selectedGridWheelId = newId;
        refreshSnapshot(true);
        return;
      }
    }

    // 3. VOLUMETRIC L*W*H ENGINE (Drop anywhere or drag-scale existing engine!)
    if (uiState.tool === 'engine') {
      if (hitMotor) {
        uiState.selectedMotorMountId = hitMotor.id;
        const ge = findGridEngineMatchingMount(hitMotor);
        if (ge) {
          uiState.selectedGridEngineId = ge.id;
          uiState.engSize = [...ge.size_cells];
          rngEngW.value = String(ge.size_cells[0]);
          rngEngH.value = String(ge.size_cells[1]);
          rngEngL.value = String(ge.size_cells[2]);
          updateEngineSpecLabel();

          snapshotRadarBeforeEdit();
          sim.begin_drag_snapshot();
          activeDrag = {
            kind: 'resize_engine',
            engineId: ge.id,
            startX: e.clientX,
            startY: e.clientY,
            startSize: [...ge.size_cells],
          };
          canvas.setPointerCapture(e.pointerId);
        }
        refreshSnapshot(false);
        return;
      }
      if (faceHit) {
        snapshotRadarBeforeEdit();
        const [gx, gy, gz] = faceHit.adjacentCell;
        const [w, h, l] = uiState.engSize;
        const newId = sim.place_or_resize_engine(gx, gy, gz, w, h, l);
        uiState.selectedGridEngineId = newId;
        refreshSnapshot(true);
        flashBanner(`MOUNTED ${lblEngSpec.textContent}!`, false);
        return;
      }
    }

    // 4. HARDPOINT GEAR (Night Floodlights, Starter Winch, Radar/Thermal Camera Pod, Deckhand Berth)
    if (uiState.tool === 'gear') {
      const matchMountKind = uiState.gearKind === 'deckhand' ? 'deckhand_berth' : uiState.gearKind;
      if (hitAcc && hitAcc.mount.kind === matchMountKind) {
        snapshotRadarBeforeEdit();
        const ga = latestSnap.blueprint.grid_spec?.accessories?.find(
          (a) => Math.hypot(a.pos[0] - hitAcc.localPos[0], a.pos[1] - hitAcc.localPos[1], a.pos[2] - hitAcc.localPos[2]) < 0.28
        );
        sim.remove_accessory(ga ? ga.id : hitAcc.mount.id);
        refreshSnapshot(true);
        return;
      }
      if (faceHit) {
        snapshotRadarBeforeEdit();
        const p = [
          faceHit.pointLocal[0] + faceHit.normal[0] * 0.12,
          faceHit.pointLocal[1] + faceHit.normal[1] * 0.12,
          faceHit.pointLocal[2] + faceHit.normal[2] * 0.12,
        ];
        sim.toggle_accessory(p[0], p[1], p[2], uiState.gearKind);
        refreshSnapshot(true);
        return;
      }
    }

    // 5. STRIP / CARVE
    if (uiState.tool === 'strip') {
      snapshotRadarBeforeEdit();
      if (hitAcc) {
        const ga = latestSnap.blueprint.grid_spec?.accessories?.find(
          (a) => Math.hypot(a.pos[0] - hitAcc.localPos[0], a.pos[1] - hitAcc.localPos[1], a.pos[2] - hitAcc.localPos[2]) < 0.30
        );
        sim.remove_accessory(ga ? ga.id : hitAcc.mount.id);
        refreshSnapshot(true);
        return;
      }
      if (hitWheel) {
        const gw = findGridWheelMatchingMount(hitWheel);
        if (gw) sim.remove_grid_wheel(gw.id);
        else sim.delete_at_node(hitWheel.node_id);
        refreshSnapshot(true);
        return;
      }
      if (hitMotor) {
        const ge = findGridEngineMatchingMount(hitMotor);
        if (ge) sim.remove_engine(ge.id);
        else sim.delete_at_node(hitMotor.node_id);
        refreshSnapshot(true);
        return;
      }
      if (faceHit && !faceHit.isCab) {
        sim.remove_grid_cell(faceHit.hitCell[0], faceHit.hitCell[1], faceHit.hitCell[2]);
        refreshSnapshot(true);
        return;
      }
      if (hitNode) {
        sim.delete_at_node(hitNode.node.id);
        refreshSnapshot(true);
        return;
      }
    }

    // Optional Pro Manual Tube / Track Tools
    if (uiState.tool === 'move' && hitNode) {
      snapshotRadarBeforeEdit();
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
    } else if (uiState.tool === 'track' && hitWheel) {
      if (uiState.pendingWheelId == null) {
        uiState.pendingWheelId = hitWheel.id;
        flashBanner('Select a 2nd wheel on the SAME side to wrap/unwrap a Tank Track Belt!', false);
      } else {
        snapshotRadarBeforeEdit();
        sim.toggle_track_belt(uiState.pendingWheelId, hitWheel.id);
        uiState.pendingWheelId = null;
        refreshSnapshot(true);
      }
      return;
    } else if (uiState.tool === 'cab' && hitNode) {
      snapshotRadarBeforeEdit();
      sim.place_mount(hitNode.node.id, 'cab');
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
      if (activeDrag.kind === 'resize_wheel') {
        const dy = activeDrag.startY - e.clientY; // Drag UP = larger radius
        const dx = e.clientX - activeDrag.startX; // Drag RIGHT = wider tire
        const nextR = clamp(Math.round((activeDrag.startR + dy * 0.0028) * 50) / 50, 0.20, 0.90);
        const nextW = clamp(Math.round((activeDrag.startW + dx * 0.0024) * 50) / 50, 0.14, 0.72);
        if (nextR !== uiState.wheelRadius || nextW !== uiState.wheelWidth) {
          uiState.wheelRadius = nextR;
          uiState.wheelWidth = nextW;
          rngWheelRadius.value = String(nextR);
          rngWheelWidth.value = String(nextW);
          lblWheelR.textContent = nextR.toFixed(2) + 'm';
          lblWheelW.textContent = nextW.toFixed(2) + 'm';
          sim.resize_wheel_live(activeDrag.targetId, nextR, nextW, false);
          refreshSnapshot(true);
        }
      } else if (activeDrag.kind === 'resize_engine') {
        const dy = activeDrag.startY - e.clientY;
        const dx = e.clientX - activeDrag.startX;
        const nextW = clamp(activeDrag.startSize[0] + Math.round(dx / 45), 1, 4);
        const nextH = clamp(activeDrag.startSize[1] + (e.shiftKey ? Math.round(dy / 40) : 0), 1, 4);
        const nextL = clamp(activeDrag.startSize[2] + (!e.shiftKey ? Math.round(dy / 40) : 0), 1, 4);
        if (nextW !== uiState.engSize[0] || nextH !== uiState.engSize[1] || nextL !== uiState.engSize[2]) {
          uiState.engSize = [nextW, nextH, nextL];
          rngEngW.value = String(nextW);
          rngEngH.value = String(nextH);
          rngEngL.value = String(nextL);
          updateEngineSpecLabel();
          sim.resize_engine_live(activeDrag.engineId, nextW, nextH, nextL, false);
          refreshSnapshot(true);
        }
      } else if (activeDrag.kind === 'move') {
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
      if (uiState.showRawNodes) {
        const h = pickNearestNode(px, py);
        uiState.hoverNodeId = h ? h.node.id : null;
      }
      if (uiState.tool === 'sculpt' || uiState.tool === 'strip') {
        const fh = pickHullCellFace(px, py);
        if (fh) {
          const carve = uiState.tool === 'strip' || e.shiftKey;
          uiState.hoverGhost = {
            kind: 'cell',
            cell: carve ? fh.hitCell : fh.adjacentCell,
            carve,
          };
        } else {
          uiState.hoverGhost = null;
        }
      } else if (uiState.tool === 'engine') {
        const fh = pickHullCellFace(px, py);
        uiState.hoverGhost = fh ? { kind: 'cell', cell: fh.adjacentCell, carve: false } : null;
      } else if (uiState.tool === 'gear' || uiState.tool === 'wheel') {
        const fh = pickHullCellFace(px, py);
        uiState.hoverGhost = fh ? { kind: 'point', pos: fh.pointLocal } : null;
      } else {
        uiState.hoverGhost = null;
      }
    }
  });

  window.addEventListener('pointerup', () => {
    if (activeDrag) {
      if (activeDrag.kind === 'extrude') {
        snapshotRadarBeforeEdit();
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

  // Pokémon 6-Axis Compromise Radar with Ghost Previous-Polygon Comparison!
  function drawRadarHex(radar) {
    const w = radarCanvas.width, h = radarCanvas.height;
    radarCtx.clearRect(0, 0, w, h);
    const cx = w * 0.5, cy = h * 0.52, R = 60;
    const labels = ['PUNCH', 'CLIMB', 'NIMBLE', 'PLANTED', 'CLEAR', 'HEFT'];
    const vals = extractRadarArray(radar);
    prevRadarVals = vals;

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

    // Draw dashed cyan GHOST polygon from before the last stepper/build edit so trade-off pulls pop visually!
    if (ghostRadarVals) {
      radarCtx.save();
      radarCtx.setLineDash([4, 3]);
      radarCtx.strokeStyle = 'rgba(34, 211, 238, 0.78)';
      radarCtx.lineWidth = 1.6;
      radarCtx.beginPath();
      for (let i = 0; i < 6; i++) {
        const a = (i / 6) * Math.PI * 2 - Math.PI * 0.5;
        const v = clamp(ghostRadarVals[i], 0.06, 1.0);
        const x = cx + Math.cos(a) * R * v;
        const y = cy + Math.sin(a) * R * v;
        if (i === 0) radarCtx.moveTo(x, y); else radarCtx.lineTo(x, y);
      }
      radarCtx.closePath();
      radarCtx.stroke();
      radarCtx.restore();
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

      const delta = ghostRadarVals ? (vals[i] - ghostRadarVals[i]) : 0;
      let tag = labels[i];
      if (Math.abs(delta) >= 0.025) {
        tag += delta > 0 ? ' ▲' : ' ▼';
        radarCtx.fillStyle = delta > 0 ? '#4ade80' : '#fb923c';
      } else {
        radarCtx.fillStyle = vals[i] < 0.28 ? '#f87171' : '#d1d5db';
      }
      radarCtx.fillText(tag, cx + Math.cos(a) * (R + 25), cy + Math.sin(a) * (R + 14) + 3);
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

  function inferArchetypeLabels(snap) {
    const bp = snap.blueprint;
    const g = bp.grid_spec;
    if (g) {
      const swatch = SWATCH_PALETTE[(g.paint_swatch || 0) % SWATCH_PALETTE.length];
      return {
        drive: DRIVETRAIN_LABELS[g.drivetrain] || 'ALL-WHEEL (AWD)',
        susp: SUSP_LABELS[g.suspension] || 'STREET COIL',
        tire: TIRE_LABELS[g.tire] || 'BALLOON GRIP',
        plate: PLATING_LABELS[g.plating] || 'BARE SKELETON',
        swatchName: swatch.name,
        isPlated: g.plating !== 'bare_skeleton',
      };
    }
    // Infer for hand-built reference fleet & tracked contraptions
    const totalW = Math.max(1, bp.wheels.length);
    const drivenW = bp.summary ? snap.summary.driven_wheel_count : bp.chains.length;
    let drive = 'ALL-WHEEL (AWD)';
    if (bp.tracks?.length >= 2) {
      drive = 'DUAL TRACK SKID';
    } else if (drivenW >= totalW) {
      drive = bp.tuning?.diff === 'locked' ? 'LOCKED CRAWLER' : 'ALL-WHEEL (AWD)';
    } else {
      drive = snap.summary.static_front_load_pct > 54 && bp.tuning?.diff === 'open'
        ? 'FRONT PULL (FWD)'
        : 'REAR PUSH (RWD)';
    }
    const w0 = bp.wheels[0];
    const armorMounts = bp.mounts.filter((m) => m.kind === 'armor').length;
    return {
      drive,
      susp: SUSP_LABELS[w0?.suspension] || 'STREET COIL',
      tire: TIRE_LABELS[w0?.tire] || 'BALLOON GRIP',
      plate: armorMounts > 8 ? 'HEAVY ARMOR' : (armorMounts > 0 ? 'SCRAP SHEET SKIN' : 'BARE SKELETON'),
      swatchName: 'RAW STEEL',
      isPlated: armorMounts > 0,
    };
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
    } else if ((s.power_efficiency ?? 1) < 0.98) {
      lblBioStatus.textContent = `ALTERNATOR BROWNOUT (${Math.round((s.power_efficiency || 1) * 100)}%)`;
      lblBioStatus.className = 'bio-warn';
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
      const armorVig = clamp((100 - (s.visibility_pct ?? 100)) / 95, 0, 0.52);
      const rollVig = snap.rolled_over ? 0.55 : clamp((Math.abs(snap.roll_deg) - 24) / 50, 0, 0.5);
      comfortVignette.style.opacity = Math.max(armorVig, rollVig).toFixed(2);
    } else {
      comfortVignette.style.opacity = '0';
    }

    if (updateStructuralDom) {
      verdictBanner.textContent = `${snap.blueprint.name.toUpperCase()} — ${s.radar.verdict}`;
      verdictBanner.classList.toggle(
        'danger',
        s.radar.warnings.length > 0 && (s.static_tip_angle_deg < 26 || (s.radar.structural_rigidity || 1) < 0.45 || (s.power_efficiency ?? 1) < 0.95)
      );
      btnUndo.disabled = !snap.can_undo;
      drawRadarHex(s.radar);

      const arch = inferArchetypeLabels(snap);
      valStepDrive.textContent = arch.drive;
      valStepSusp.textContent = arch.susp;
      valStepTire.textContent = arch.tire;
      valStepPlate.textContent = arch.plate;
      valStepPaint.textContent = arch.swatchName;
      rowStepPaint.style.opacity = arch.isPlated ? '1' : '0.45';

      // Alternator kW Power Budget Bar
      const usedKw = s.used_kw ?? 6.0;
      const genKw = s.generated_kw ?? 28.0;
      const kwRatio = genKw > 0.1 ? (usedKw / genKw) : 1.5;
      const overload = usedKw > genKw + 0.1;
      lblPowerKw.textContent = overload
        ? `${usedKw.toFixed(1)} / ${genKw.toFixed(0)} kW (BROWNOUT!)`
        : `${usedKw.toFixed(1)} / ${genKw.toFixed(0)} kW`;
      barPowerFill.style.width = `${Math.min(100, Math.round(kwRatio * 100))}%`;
      barPowerFill.className = 'meter-fill ' + (overload ? 'crit' : (kwRatio > 0.82 ? 'warn' : 'ok'));

      // Biostasis Cockpit Sightline Meter
      const vis = Math.round(s.visibility_pct ?? 100);
      const hasCam = snap.blueprint.mounts.some((m) => m.kind === 'radar_cam');
      lblVisPct.textContent = `${vis}%${hasCam ? ' (+RADAR)' : (vis >= 95 ? ' SKELETAL' : ' SHUTTERED')}`;
      barVisFill.style.width = `${vis}%`;
      barVisFill.className = 'meter-fill ' + (vis < 60 ? 'warn' : 'cyan');

      statsReadout.innerHTML = [
        `<span>Mass: <b>${Math.round(s.gross_mass)} kg</b></span>`,
        `<span>Tip Angle: <b>${Math.round(s.static_tip_angle_deg)}°</b></span>`,
        `<span>Rigidity: <b>${Math.round((s.radar.structural_rigidity || 0.5) * 100)}%</b></span>`,
        `<span>Clearance: <b>${s.clearance_m.toFixed(2)} m</b></span>`,
        `<span>Axle Split: <b>${Math.round(s.static_front_load_pct)}/${Math.round(s.static_rear_load_pct)}%</b></span>`,
        `<span>Floodlights: <b>${s.floodlight_count ?? 0}</b></span>`,
      ].join('');

      warningList.innerHTML = s.radar.warnings.map((w) => `<li>${w}</li>`).join('');
      renderCockpitSlotButtons(snap);
    }

    // Live Salvage / Winch / Deckhand / Bits-vs-Bytes Foundry HUD (60 Hz + Structural)
    const salv = snap.salvage;
    if (salv) {
      if (salv.last_event && salv.last_event !== lastSalvageEvent) {
        lastSalvageEvent = salv.last_event;
        const isWarn = salv.last_event.includes('LOCKED')
          || salv.last_event.includes('NEED ')
          || salv.last_event.includes('SNAPPED')
          || salv.last_event.includes('INTERRUPTED')
          || salv.last_event.includes('SHATTERED');
        flashBanner(salv.last_event, isWarn);
      } else if (!salv.last_event) {
        lastSalvageEvent = null;
      }

      const c = salv.career;
      const w = salv.winch;
      if (btnCareerToggle) {
        btnCareerToggle.textContent = c.career_mode
          ? `⚙ SALVAGE RUN (${c.junk_bits} BITS)`
          : '⚙ MODE: SANDBOX';
        btnCareerToggle.classList.toggle('is-career', !!c.career_mode);
      }
      if (btnWinchMode) {
        btnWinchMode.textContent = w.mode === 'manual_skill'
          ? 'WINCH: MANUAL SKILL (V)'
          : 'WINCH: AUTO-MAG (V)';
      }
      if (btnDeployCrew) {
        const cs = salv.crew?.status || 'no_berth';
        const crewLbl = cs === 'no_berth'
          ? '👷 NO BERTH'
          : (cs === 'aboard'
            ? '👷 DEPLOY CREW (H)'
            : (cs === 'knocked_down' ? '👷 CREW DOWN!' : '👷 RECALL CREW (H)'));
        btnDeployCrew.textContent = crewLbl;
      }

      if (salvageReticle && winchDriveBar) {
        const showSalvHud = uiState.mode === 'drive' && !snap.circuit?.active;
        salvageReticle.hidden = !showSalvHud;
        winchDriveBar.hidden = !showSalvHud;
        if (showSalvHud) {
          const ph = w.phase;
          const aimedPod = w.aim_target_id != null
            ? salv.pods.find((p) => p.id === w.aim_target_id)
            : null;
          reticleRing.className = 'reticle-ring';
          if (ph && typeof ph === 'object' && ph.tethered) {
            reticleRing.classList.add('tethered');
            const tPod = salv.pods.find((p) => p.id === ph.tethered.pod_id);
            const pName = tPod ? `${tPod.name} (${Math.round(tPod.integrity_pct)}%)` : 'POD';
            reticleReadout.textContent = `🪝 HAULING ${pName} · TENSION ${w.tension_kn.toFixed(1)}/${w.break_load_kn.toFixed(0)} kN · RETURN TO BAY!`;
          } else if (ph && typeof ph === 'object' && ph.latching) {
            reticleRing.classList.add('locked');
            const pct = Math.round((ph.latching.progress || 0) * 100);
            const boost = w.crew_rigging_boost ? ' (👷 2.5× CREW!)' : '';
            reticleReadout.textContent = `⚡ MAG-LATCHING ${pct}%${boost} — HOLD RANGE & AVOID HITS!`;
          } else if (aimedPod) {
            reticleRing.classList.add(w.aim_in_range ? 'locked' : 'out-range');
            const actHint = w.aim_in_range
              ? (w.mode === 'manual_skill' ? 'PRESS [F] HARPOON!' : 'AUTO-MAG READY (SLOW DOWN)')
              : `APPROACH (${w.aim_target_dist_m.toFixed(1)}m)`;
            reticleReadout.textContent = `◎ ${aimedPod.name} · ${Math.round(aimedPod.integrity_pct)}% INTACT · ${actHint}`;
          } else {
            const rem = salv.pods.filter((p) => p.state === 'in_field').length;
            reticleReadout.textContent = `AIM AT SALVAGE PODS (${rem} IN YARD) · SIG ${(salv.stealth_radius_m || 18.5).toFixed(1)}m`;
          }
        }
      }

      if (updateStructuralDom || snap.tick % 15 === 0) {
        if (lblJunkBits) lblJunkBits.textContent = c.career_mode ? `${c.junk_bits} BITS` : `∞ (${c.junk_bits})`;
        if (lblRecycleYield) lblRecycleYield.textContent = `${c.career_mode ? (c.unlocked_bytes.includes('cryo_foundry') ? 100 : (c.unlocked_bytes.includes('plasma_torch') ? 85 : 60)) : 100}%`;
        if (lblRigCost) {
          const dry = c.current_rig_cost > c.committed_rig_cost;
          lblRigCost.textContent = `${c.current_rig_cost}B${c.career_mode ? (dry ? ' (DRY)' : ' (WELD)') : ''}`;
        }
        if (lblStealthSig) {
          const sig = salv.stealth_radius_m || 18.5;
          lblStealthSig.textContent = sig < 11 ? `${sig.toFixed(1)}m STEALTH` : (sig > 25 ? `${sig.toFixed(1)}m LOUD` : `${sig.toFixed(1)}m`);
        }
        if (valWinchTier) {
          const shortTier = {
            mk1_scrap_wire: 'MK1 · WIRE (10.5m/16kN)',
            mk2_electro_hawser: 'MK2 · HAWSER (17m/28kN)',
            mk3_harpoon_crane: 'MK3 · HARPOON (25.5m/46kN)',
          };
          valWinchTier.textContent = shortTier[w.tier] || w.tier;
        }
        if (byteUnlockList) {
          const allBytes = [
            ['winch_mk2', '01 · Mag-Hawser Mk2 & Sheet Skin'],
            ['plasma_torch', '02 · Plasma Torch (85% Recycle)'],
            ['thermal_radar', '03 · Thermal Radar & Baja Arms'],
            ['locked_spool', '04 · Locked 4x4 & Monster Tires'],
            ['cryo_foundry', '05 · Master Foundry (100% + Mk3)'],
          ];
          byteUnlockList.innerHTML = allBytes.map(([slug, title]) => {
            const has = !c.career_mode || c.unlocked_bytes.includes(slug);
            return `<div class="byte-chip ${has ? 'unlocked' : ''}"><span>${title}</span><span>${has ? '✓ READY' : 'LOCKED'}</span></div>`;
          }).join('');
        }
      }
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
  let xrStarting = false;
  // Why VR can't start here, or '' when it can. The button stays visible either way so the reason can be read.
  let xrBlockedReason = 'Still checking for a headset. Try again in a moment.';

  function updateVrButton() {
    btnEnterVR.hidden = false;
    btnEnterVR.classList.toggle('unavailable', !!xrBlockedReason);
    btnEnterVR.textContent = xrSession ? 'EXIT VR' : (xrBlockedReason ? 'VR NOT AVAILABLE — WHY?' : 'ENTER QUEST VR');
  }

  async function checkVrSupport() {
    if (!window.isSecureContext) {
      xrBlockedReason = 'VR needs an https:// address. This page was opened without one.';
    } else if (!navigator.xr) {
      xrBlockedReason = 'This browser has no VR support. Open this page in the Meta Quest Browser on the headset.';
    } else {
      try {
        xrBlockedReason = (await navigator.xr.isSessionSupported('immersive-vr'))
          ? ''
          : 'This browser found no VR headset. Open this page in the Meta Quest Browser on the headset.';
      } catch (err) {
        xrBlockedReason = `The browser blocked VR on this page (${err.name}: ${err.message}).`;
      }
    }
    updateVrButton();
  }
  updateVrButton();
  checkVrSupport();
  navigator.xr?.addEventListener?.('devicechange', checkVrSupport);

  btnEnterVR.addEventListener('click', async () => {
    if (xrSession) {
      await xrSession.end();
      return;
    }
    if (xrStarting) return;
    if (xrBlockedReason) {
      flashBanner(xrBlockedReason, true, 12000);
      return;
    }
    xrStarting = true;
    let session = null;
    let step = 'asking the headset for a VR session';
    try {
      session = await navigator.xr.requestSession('immersive-vr', { optionalFeatures: ['local-floor'] });
      session.addEventListener('end', () => {
        if (xrSession !== session) return;
        xrSession = null;
        xrRefSpace = null;
        updateVrButton();
        startDesktopLoop();
      });
      step = 'sharing the graphics context with the headset';
      await renderer.gl.makeXRCompatible();
      step = 'creating the headset display layer';
      session.updateRenderState({ baseLayer: new XRWebGLLayer(session, renderer.gl) });
      if (session.supportedFrameRates?.includes(90) && session.updateTargetFrameRate) {
        session.updateTargetFrameRate(90).catch(() => {});
      }
      step = 'setting up head tracking';
      xrRefSpace = await session.requestReferenceSpace('local').catch(() => session.requestReferenceSpace('viewer'));
      step = 'starting the headset frame loop';
      session.requestAnimationFrame(xrLoop);
      // Only now does the desktop loop stand down, so a failure above leaves the page running.
      xrSession = session;
      updateVrButton();
      flashBanner('VR is running in the headset.', false);
    } catch (err) {
      console.error('VR start failed while ' + step, err);
      flashBanner(`VR failed while ${step}: ${err.name}: ${err.message}`, true, 20000);
      // Without this the headset stays on a loading screen.
      await session?.end().catch(() => {});
    } finally {
      xrStarting = false;
    }
  });

  // --- USB-C / HTML5 Standard Gamepad Controller + Dual-Rumble Haptics ---
  const PRESET_ORDER = [
    'skeletal_runner',
    'cab_nucleus',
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
  const TOOL_ORDER = ['sculpt', 'wheel', 'engine', 'gear', 'strip'];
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

    latchButton('start', btnPressed(9), () => toggleBuildDrive());
    latchButton('back', btnPressed(8), () => returnToBay());
    latchButton('camY', btnPressed(3), () => cycleCamera());
    latchButton('saveX', btnPressed(2), () => doQuicksave());
    latchButton('loadB', btnPressed(1), () => doQuickload());
    latchButton('l3', btnPressed(10), () => toggleNightMode());
    latchButton('r3', btnPressed(11), () => {
      cam.cabLookYaw = 0;
      cam.cabLookPitch = -0.05;
      cam.yaw = 0.64;
      cam.pitch = 0.36;
    });

    if (uiState.mode === 'drive') {
      latchButton('padFireWinch', btnPressed(4), () => sim.trigger_winch_fire());
    }
    if (uiState.mode === 'build') {
      latchButton('lb', btnPressed(4), () => {
        snapshotRadarBeforeEdit();
        currentPresetIdx = (currentPresetIdx - 1 + PRESET_ORDER.length) % PRESET_ORDER.length;
        sim.load_preset(PRESET_ORDER[currentPresetIdx]);
        syncLabInputsFromBlueprint(JSON.parse(sim.state_json()).blueprint);
        refreshSnapshot(true);
      });
      latchButton('rb', btnPressed(5), () => {
        snapshotRadarBeforeEdit();
        currentPresetIdx = (currentPresetIdx + 1) % PRESET_ORDER.length;
        sim.load_preset(PRESET_ORDER[currentPresetIdx]);
        syncLabInputsFromBlueprint(JSON.parse(sim.state_json()).blueprint);
        refreshSnapshot(true);
      });
      latchButton('dleft', btnPressed(14), () => {
        const cur = Math.max(0, TOOL_ORDER.indexOf(uiState.tool));
        selectTool(TOOL_ORDER[(cur - 1 + TOOL_ORDER.length) % TOOL_ORDER.length]);
      });
      latchButton('dright', btnPressed(15), () => {
        const cur = Math.max(0, TOOL_ORDER.indexOf(uiState.tool));
        selectTool(TOOL_ORDER[(cur + 1) % TOOL_ORDER.length]);
      });
      if (btnPressed(12)) cam.dist = clamp(cam.dist - 5.5 * dtSec, 2.5, 16.0);
      if (btnPressed(13)) cam.dist = clamp(cam.dist + 5.5 * dtSec, 2.5, 16.0);
    }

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

  // Left grip swaps build and drive. Polled in both modes: VR starts in build, where drive controls aren't read.
  function pollXrModeToggle(xrInputSources) {
    for (const src of xrInputSources || []) {
      if (src.handedness !== 'left' || !src.gamepad) continue;
      const pressed = !!src.gamepad.buttons[1]?.pressed;
      if (pressed && !uiState._vrModeLatch) toggleBuildDrive();
      uiState._vrModeLatch = pressed;
    }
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
    pollXrModeToggle(xrInputs);
    accum += dt;
    const fixedDt = 1 / 120;
    const ticks = Math.floor(accum / fixedDt);
    if (ticks > 0) {
      accum -= ticks * fixedDt;
      const isDriving = uiState.mode === 'drive';
      const ctrl = isDriving
        ? readDriveControls(xrInputs, usbPadCtrl)
        : { throttle: 0, brake: 0, steer: 0, handbrake: false };
      const aimDir = normalize3([
        lastTargetPos[0] - lastEyePos[0],
        lastTargetPos[1] - lastEyePos[1],
        lastTargetPos[2] - lastEyePos[2],
      ]);
      const reelIn = isDriving && (keys.has('f') || keys.has('e') || uiState.holdWinchReel);
      const payOut = isDriving && keys.has('g');
      sim.set_winch_frame_state(
        lastEyePos[0],
        lastEyePos[1],
        lastEyePos[2],
        aimDir[0],
        aimDir[1],
        aimDir[2],
        reelIn,
        payOut,
        !!uiState.nightMode
      );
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

  let desktopFrame = 0;
  function startDesktopLoop() {
    cancelAnimationFrame(desktopFrame);
    desktopFrame = requestAnimationFrame(desktopLoop);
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
    if (uiState.nightMode) {
      gl.clearColor(0.012, 0.015, 0.026, 1.0);
    } else {
      gl.clearColor(0.11, 0.13, 0.18, 1.0);
    }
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

    desktopFrame = requestAnimationFrame(desktopLoop);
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
    if (uiState.nightMode) {
      gl.clearColor(0.012, 0.015, 0.026, 1.0);
    } else {
      gl.clearColor(0.11, 0.13, 0.18, 1.0);
    }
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

  startDesktopLoop();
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
