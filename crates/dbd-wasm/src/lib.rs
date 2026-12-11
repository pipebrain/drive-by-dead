use dbd_core::sim::{TrackTelemetry, WheelTelemetry};
use dbd_core::{
    analyze_blueprint, benchmark_fleet, circuit_gate_visuals, compute_circuit_autopilot_input,
    run_standardized_circuit_benchmark, sample_proving_yard, AssemblySummary, Blueprint,
    CircuitProgress, ControlInput, DiffKind, MountKind, PropTelemetry, SimWorld, StrutTelemetry,
    SurfaceId, Vec3, WheelSize, DEFAULT_DT,
};
use serde::Serialize;
use wasm_bindgen::prelude::*;

#[derive(Serialize)]
struct LiveSnapshot<'a> {
    blueprint: &'a Blueprint,
    summary: &'a AssemblySummary,
    pos: [f32; 3],
    rot: [f32; 4],
    com_local: [f32; 3],
    cab_center_local: [f32; 3],
    cab_eye_local: [f32; 3],
    speed_mps: f32,
    forward_speed_mps: f32,
    roll_deg: f32,
    pitch_deg: f32,
    impact_g: f32,
    rolled_over: bool,
    surface_label: &'static str,
    can_undo: bool,
    tick: u64,
    deformed_nodes: Vec<(u32, [f32; 3], bool)>,
    struts: &'a [StrutTelemetry],
    max_stress_ratio: f32,
    broken_struts: usize,
    permanently_bent: bool,
    wheels: &'a [WheelTelemetry],
    tracks: &'a [TrackTelemetry],
    props: &'a [PropTelemetry],
    broken_workshop_joints: usize,
    broken_gantry_joints: usize,
    workshop_collapsed: bool,
    hull_scrape_ticks: u32,
    circuit: &'a CircuitProgress,
}

#[wasm_bindgen]
pub struct WasmSim {
    world: SimWorld,
    undo_stack: Vec<Blueprint>,
}

impl Default for WasmSim {
    fn default() -> Self {
        Self::new()
    }
}

#[wasm_bindgen]
impl WasmSim {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        let bp = Blueprint::preset_yard_skate();
        let mut world = SimWorld::new(bp);
        for _ in 0..36 {
            world.step(ControlInput::default(), DEFAULT_DT);
        }
        let _ = world.quicksave();
        Self {
            world,
            undo_stack: Vec::new(),
        }
    }

    fn push_undo(&mut self) {
        if self.undo_stack.len() >= 40 {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(self.world.blueprint.clone());
    }

    fn apply_blueprint_edit(&mut self, bp: Blueprint, settle_steps: u32) {
        let saved_frac = bp.tuning.allow_fracture;
        let mut settle_bp = bp;
        settle_bp.tuning.allow_fracture = false; // Show live elastic sag & stress glow on workbench without snapping mid-edit!
        self.world.rebuild_with_blueprint(settle_bp, true);
        self.world.workshop_breakable = false;
        for _ in 0..settle_steps {
            self.world.step(ControlInput::default(), DEFAULT_DT);
        }
        self.world.workshop_breakable = true;
        self.world.blueprint.tuning.allow_fracture = saved_frac;
    }

    pub fn begin_drag_snapshot(&mut self) {
        self.push_undo();
    }

    pub fn undo(&mut self) -> bool {
        if let Some(prev) = self.undo_stack.pop() {
            self.apply_blueprint_edit(prev, 32);
            true
        } else {
            false
        }
    }

    pub fn load_preset(&mut self, name: &str) {
        self.push_undo();
        let mut bp = Blueprint::from_preset_slug(name).unwrap_or_else(Blueprint::preset_yard_skate);
        bp.cockpit = self.world.blueprint.cockpit.clone();
        self.apply_blueprint_edit(bp, 48);
        let _ = self.world.quicksave();
    }

    pub fn set_symmetry(&mut self, enabled: bool) {
        self.world.blueprint.symmetry_x = enabled;
    }

    /// Update Physics v1 tuning knobs live without resetting vehicle position on the proving yard!
    #[allow(clippy::too_many_arguments)]
    pub fn set_physics_tuning(
        &mut self,
        diff: &str,
        spring_scale: f32,
        damping_scale: f32,
        grip_scale: f32,
        frame_flex: bool,
        allow_fracture: bool,
        weld_toughness: f32,
    ) {
        let dk = match diff {
            "open" => DiffKind::Open,
            "locked" => DiffKind::Locked,
            _ => DiffKind::LimitedSlip,
        };
        self.world.blueprint.tuning.diff = dk;
        self.world.blueprint.tuning.spring_scale = spring_scale.clamp(0.35, 2.5);
        self.world.blueprint.tuning.damping_scale = damping_scale.clamp(0.35, 2.5);
        self.world.blueprint.tuning.grip_scale = grip_scale.clamp(0.45, 2.0);
        self.world.blueprint.tuning.frame_flex = frame_flex;
        self.world.blueprint.tuning.allow_fracture = allow_fracture;
        self.world.blueprint.tuning.weld_toughness = weld_toughness.clamp(0.30, 4.0);
        self.world.summary = analyze_blueprint(&self.world.blueprint);
    }

    pub fn move_node_live(&mut self, node_id: u32, x: f32, y: f32, z: f32) {
        let mut bp = self.world.blueprint.clone();
        bp.move_node(node_id, Vec3::new(x, y, z));
        self.world.summary = analyze_blueprint(&bp);
        self.world.blueprint = bp;
        self.world.reset_on_pad(Vec3::ZERO, 0.0);
        for _ in 0..20 {
            self.world.step(ControlInput::default(), DEFAULT_DT);
        }
    }

    pub fn extrude_strut(&mut self, from_node: u32, x: f32, y: f32, z: f32) -> u32 {
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        let new_id = bp.extrude_strut(from_node, Vec3::new(x, y, z));
        self.apply_blueprint_edit(bp, 32);
        new_id
    }

    pub fn connect_nodes(&mut self, a: u32, b: u32) {
        if a == b {
            return;
        }
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.add_strut_unique(a, b);
        if bp.symmetry_x {
            if let (Some(ma), Some(mb)) = (
                bp.find_mirror_node(a).or(Some(a)),
                bp.find_mirror_node(b).or(Some(b)),
            ) {
                if ma != a || mb != b {
                    bp.add_strut_unique(ma, mb);
                }
            }
        }
        self.apply_blueprint_edit(bp, 32);
    }

    pub fn place_mount(&mut self, node_id: u32, kind: &str) {
        let Some(mk) = (match kind {
            "cab" => Some(MountKind::Cab),
            "motor" => Some(MountKind::Motor),
            "weight" => Some(MountKind::Weight),
            _ => None,
        }) else {
            return;
        };
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.place_mount(node_id, mk);
        self.apply_blueprint_edit(bp, 36);
    }

    pub fn place_wheel(&mut self, node_id: u32, size: &str) {
        let pref = match size {
            "small" => Some(WheelSize::Small),
            "standard" => Some(WheelSize::Standard),
            "monster" => Some(WheelSize::Monster),
            _ => None,
        };
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.place_or_cycle_wheel(node_id, pref);
        self.apply_blueprint_edit(bp, 36);
    }

    pub fn cycle_suspension(&mut self, wheel_id: u32) {
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.cycle_wheel_suspension(wheel_id);
        self.apply_blueprint_edit(bp, 32);
    }

    pub fn cycle_tire(&mut self, wheel_id: u32) {
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.cycle_wheel_tire(wheel_id);
        self.apply_blueprint_edit(bp, 32);
    }

    pub fn toggle_chain(&mut self, motor_id: u32, wheel_id: u32) {
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.toggle_drive_chain(motor_id, wheel_id);
        self.apply_blueprint_edit(bp, 24);
    }

    pub fn toggle_steer_rod(&mut self, wheel_id: u32) {
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.toggle_steer_rod(wheel_id);
        self.apply_blueprint_edit(bp, 24);
    }

    pub fn toggle_track_belt(&mut self, wheel_a: u32, wheel_b: u32) {
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.toggle_track_belt(wheel_a, wheel_b);
        self.apply_blueprint_edit(bp, 28);
    }

    pub fn delete_at_node(&mut self, node_id: u32) {
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        bp.delete_node_or_attachments(node_id);
        self.apply_blueprint_edit(bp, 28);
    }

    pub fn swap_cockpit_slots(&mut self, slot_a: usize, slot_b: usize) {
        self.push_undo();
        self.world.blueprint.cockpit.swap_slots(slot_a, slot_b);
    }

    pub fn return_to_bay(&mut self) {
        self.world.reset_on_pad(Vec3::ZERO, 0.0);
        for _ in 0..42 {
            self.world.step(ControlInput::default(), DEFAULT_DT);
        }
    }

    pub fn start_proving_circuit(&mut self) {
        self.world.start_proving_circuit();
        self.world.circuit.active = false;
        for _ in 0..36 {
            self.world.step(ControlInput::default(), DEFAULT_DT);
        }
        self.world.hull_scrape_ticks = 0;
        self.world.circuit = CircuitProgress::start_fresh();
        let _ = self.world.quicksave();
    }

    pub fn circuit_gates_json(&self) -> String {
        serde_json::to_string(&circuit_gate_visuals()).unwrap_or_default()
    }

    /// Run headless 6-station stress-test benchmark comparing current active vehicle + all 5 Real-World Reference Vehicles!
    pub fn run_fleet_benchmark_json(&self) -> String {
        let mut reports = Vec::with_capacity(7);
        let cur_name = self.world.blueprint.name.clone();
        let is_in_real_fleet = Blueprint::all_presets()
            .iter()
            .any(|(_, cat, bp)| *cat == "real_world" && bp == &self.world.blueprint);
        if !is_in_real_fleet {
            let mut cur_report = run_standardized_circuit_benchmark(
                "active_rig",
                "active",
                self.world.blueprint.clone(),
            );
            cur_report.name = format!("★ {}", cur_name);
            reports.push(cur_report);
        }
        for mut r in benchmark_fleet(false) {
            if r.name == cur_name && is_in_real_fleet {
                r.name = format!("★ {}", r.name);
            }
            reports.push(r);
        }
        serde_json::to_string(&reports).unwrap_or_default()
    }

    pub fn quicksave(&mut self) -> Result<String, JsValue> {
        self.world.quicksave().map_err(|e| JsValue::from_str(&e))
    }

    pub fn quickload(&mut self) -> Result<(), JsValue> {
        self.world.quickload().map_err(|e| JsValue::from_str(&e))
    }

    pub fn export_blueprint_json(&self) -> String {
        serde_json::to_string_pretty(&self.world.blueprint).unwrap_or_default()
    }

    pub fn import_blueprint_json(&mut self, json: &str) -> Result<(), JsValue> {
        let bp: Blueprint = serde_json::from_str(json)
            .map_err(|e| JsValue::from_str(&format!("JSON error: {e}")))?;
        bp.validate_for_drive()
            .map_err(|errs| JsValue::from_str(&errs.join(" ")))?;
        self.push_undo();
        self.apply_blueprint_edit(bp, 36);
        Ok(())
    }

    pub fn import_quicksave_json(&mut self, json: &str) -> Result<(), JsValue> {
        self.world
            .import_quicksave_json(json)
            .map_err(|e| JsValue::from_str(&e))
    }

    pub fn step_ticks(
        &mut self,
        ticks: u32,
        throttle: f32,
        brake: f32,
        steer: f32,
        handbrake: bool,
        in_drive_mode: bool,
        autopilot: bool,
    ) {
        let manual_input = ControlInput {
            throttle,
            brake,
            steer,
            handbrake,
        };
        let saved_frac = self.world.blueprint.tuning.allow_fracture;
        if !in_drive_mode {
            // On the Service Bay workbench, display live elastic sag & glowing stress without snapping welds!
            self.world.blueprint.tuning.allow_fracture = false;
            self.world.workshop_breakable = false;
        }
        let n = ticks.min(12);
        for _ in 0..n {
            let input = if in_drive_mode && autopilot {
                compute_circuit_autopilot_input(&self.world)
            } else {
                manual_input
            };
            self.world.step(input, DEFAULT_DT);
        }
        self.world.workshop_breakable = true;
        self.world.blueprint.tuning.allow_fracture = saved_frac;
    }

    pub fn state_json(&self) -> String {
        let (roll_deg, pitch_deg) = self.world.roll_pitch_deg();
        let snap = LiveSnapshot {
            blueprint: &self.world.blueprint,
            summary: &self.world.summary,
            pos: self.world.pos.to_array(),
            rot: self.world.rot.to_array(),
            com_local: self.world.summary.sprung.center_of_mass.to_array(),
            cab_center_local: self.world.blueprint.cab_center_local().to_array(),
            cab_eye_local: self.world.blueprint.cab_eye_local().to_array(),
            speed_mps: self.world.lin_vel.length(),
            forward_speed_mps: self.world.forward_speed_mps(),
            roll_deg,
            pitch_deg,
            impact_g: self.world.impact_g,
            rolled_over: self.world.is_rolled_over(),
            surface_label: self.world.active_surface.label(),
            can_undo: !self.undo_stack.is_empty(),
            tick: self.world.tick,
            deformed_nodes: self.world.deformed_nodes_local(),
            struts: self.world.strut_telemetry(),
            max_stress_ratio: self.world.flex.max_stress_ratio,
            broken_struts: self.world.flex.broken_count,
            permanently_bent: self.world.flex.permanently_bent,
            wheels: &self.world.wheels,
            tracks: &self.world.tracks,
            props: self.world.prop_telemetry(),
            broken_workshop_joints: self.world.rapier.broken_joint_count,
            broken_gantry_joints: self.world.rapier.broken_gantry_joints,
            workshop_collapsed: self.world.rapier.workshop_collapsed,
            hull_scrape_ticks: self.world.hull_scrape_ticks,
            circuit: &self.world.circuit,
        };
        serde_json::to_string(&snap).unwrap_or_default()
    }

    pub fn sample_terrain_grid(
        &self,
        x_min: f32,
        x_max: f32,
        z_min: f32,
        z_max: f32,
        nx: usize,
        nz: usize,
    ) -> Vec<f32> {
        let mut out = Vec::with_capacity((nx + 1) * (nz + 1) * 7);
        for iz in 0..=nz {
            let tz = iz as f32 / (nz.max(1) as f32);
            let z = z_min + (z_max - z_min) * tz;
            for ix in 0..=nx {
                let tx = ix as f32 / (nx.max(1) as f32);
                let x = x_min + (x_max - x_min) * tx;
                let s = sample_proving_yard(x, z);
                let code = match s.surface {
                    SurfaceId::ServiceBay => 0.0,
                    SurfaceId::DryTarmac => 1.0,
                    SurfaceId::OilSlick => 2.0,
                    SurfaceId::TiltBank => 3.0,
                    SurfaceId::CurbSteps => 4.0,
                    SurfaceId::JumpRamp => 5.0,
                    SurfaceId::DirtApron => 6.0,
                };
                out.extend_from_slice(&[x, s.height, z, s.normal.x, s.normal.y, s.normal.z, code]);
            }
        }
        out
    }
}
