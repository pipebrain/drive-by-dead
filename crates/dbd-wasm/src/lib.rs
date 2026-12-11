use dbd_core::sim::{TrackTelemetry, WheelTelemetry};
use dbd_core::{
    analyze_blueprint, benchmark_fleet, circuit_gate_visuals, compile_grid_blueprint,
    compute_circuit_autopilot_input, estimate_blueprint_junk_cost,
    run_standardized_circuit_benchmark, sample_proving_yard, AccessoryKind, AssemblySummary,
    Blueprint, CellShape, CircuitProgress, ControlInput, DiffKind, DriveChain, GridBlueprint,
    MountKind, PartMount, PropTelemetry, SalvageSnapshot, SimWorld, StrutTelemetry, SurfaceId,
    SuspensionKind, TechByte, TireKind, Vec3, WheelSize, WinchTier, DEFAULT_DT,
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
    salvage: SalvageSnapshot,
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
        let bp = Blueprint::preset_skeletal_runner();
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

    fn apply_blueprint_raw(&mut self, bp: Blueprint, settle_steps: u32) {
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

    fn apply_blueprint_edit(&mut self, bp: Blueprint, settle_steps: u32) -> bool {
        if self.world.salvage.career.career_mode {
            // Check part-specific Byte unlocks (Thermal Radar & Monster Rubber)
            let had_radar = self
                .world
                .blueprint
                .mounts
                .iter()
                .any(|m| m.kind == MountKind::RadarCam);
            let wants_radar = bp.mounts.iter().any(|m| m.kind == MountKind::RadarCam);
            if wants_radar && !had_radar && !self.world.salvage.career.has_byte(TechByte::ThermalRadar)
            {
                self.world.salvage.set_event(
                    "LOCKED BYTE: Extract Thermal Radar Pod (or craft for 750 Bits) to mount Radar/Cam!",
                );
                return false;
            }
            let max_r = bp
                .wheels
                .iter()
                .map(|w| w.radius_m())
                .fold(0.0_f32, f32::max);
            let old_max_r = self
                .world
                .blueprint
                .wheels
                .iter()
                .map(|w| w.radius_m())
                .fold(0.0_f32, f32::max);
            if max_r > 0.56
                && max_r > old_max_r + 0.005
                && !self.world.salvage.career.has_byte(TechByte::LockedSpool)
            {
                self.world.salvage.set_event(
                    "LOCKED BYTE: Extract Crawler Spool Pod to unlock >0.56m Monster Tires!",
                );
                return false;
            }

            if let Err(msg) = self.world.salvage.career.try_apply_build_cost(&bp) {
                self.world.salvage.set_event(msg);
                return false;
            }
        } else {
            self.world.salvage.career.current_rig_cost = estimate_blueprint_junk_cost(&bp);
        }
        self.apply_blueprint_raw(bp, settle_steps);
        true
    }

    pub fn begin_drag_snapshot(&mut self) {
        self.push_undo();
    }

    pub fn undo(&mut self) -> bool {
        if let Some(prev) = self.undo_stack.pop() {
            let _ = self.apply_blueprint_edit(prev, 32);
            true
        } else {
            false
        }
    }

    pub fn load_preset(&mut self, name: &str) {
        if self.world.salvage.career.career_mode && name != "cab_nucleus" {
            self.world.salvage.set_event(
                "SALVAGE RUN ACTIVE: Switch to SANDBOX in top bar to load free fleet presets, or sculpt with Junk!",
            );
            return;
        }
        self.push_undo();
        let mut bp = Blueprint::from_preset_slug(name).unwrap_or_else(Blueprint::preset_yard_skate);
        bp.cockpit = self.world.blueprint.cockpit.clone();
        if !self.apply_blueprint_edit(bp, 48) {
            self.undo_stack.pop();
        }
        let _ = self.world.quicksave();
    }

    pub fn set_symmetry(&mut self, enabled: bool) {
        self.world.blueprint.symmetry_x = enabled;
        if let Some(g) = &mut self.world.blueprint.grid_spec {
            g.symmetry_x = enabled;
        }
    }

    fn ensure_grid(&self) -> GridBlueprint {
        GridBlueprint::from_blueprint(&self.world.blueprint)
    }

    fn apply_grid_edit(&mut self, grid: GridBlueprint, settle_steps: u32, record_undo: bool) {
        let bp = compile_grid_blueprint(
            &grid,
            self.world.blueprint.cockpit.clone(),
            self.world.blueprint.tuning,
        );
        let prev = self.world.blueprint.clone();
        if self.apply_blueprint_edit(bp, settle_steps) && record_undo {
            if self.undo_stack.len() >= 40 {
                self.undo_stack.remove(0);
            }
            self.undo_stack.push(prev);
        }
    }

    /// Start fresh from the minimal Sealed Biostasis Cab Nucleus on the 4-post Service Bay lift.
    pub fn strip_to_cab_nucleus(&mut self) {
        self.push_undo();
        let mut bp = Blueprint::preset_cab_nucleus();
        bp.cockpit = self.world.blueprint.cockpit.clone();
        bp.symmetry_x = self.world.blueprint.symmetry_x;
        if let Some(g) = &mut bp.grid_spec {
            g.symmetry_x = bp.symmetry_x;
        }
        self.apply_blueprint_edit(bp, 42);
    }

    pub fn add_grid_cell(&mut self, gx: i32, gy: i32, gz: i32, shape: &str) {
        let mut grid = self.ensure_grid();
        grid.add_cell([gx, gy, gz], CellShape::from_slug(shape));
        self.apply_grid_edit(grid, 28, true);
    }

    pub fn remove_grid_cell(&mut self, gx: i32, gy: i32, gz: i32) {
        let mut grid = self.ensure_grid();
        grid.remove_cell([gx, gy, gz]);
        self.apply_grid_edit(grid, 28, true);
    }

    pub fn place_or_resize_engine(
        &mut self,
        gx: i32,
        gy: i32,
        gz: i32,
        w: u8,
        h: u8,
        l: u8,
    ) -> u32 {
        let mut grid = self.ensure_grid();
        let id = grid.place_or_resize_engine([gx, gy, gz], [w, h, l]);
        self.apply_grid_edit(grid, 30, true);
        id
    }

    pub fn resize_engine_live(
        &mut self,
        engine_id: u32,
        w: u8,
        h: u8,
        l: u8,
        record_undo: bool,
    ) {
        let mut grid = self.ensure_grid();
        grid.resize_engine_by_id(engine_id, [w, h, l]);
        self.apply_grid_edit(grid, 18, record_undo);
    }

    pub fn remove_engine(&mut self, engine_id: u32) {
        let mut grid = self.ensure_grid();
        grid.remove_engine(engine_id);
        self.apply_grid_edit(grid, 26, true);
    }

    pub fn place_or_update_wheel(
        &mut self,
        x: f32,
        y: f32,
        z: f32,
        radius_m: f32,
        width_m: f32,
    ) -> u32 {
        let mut grid = self.ensure_grid();
        let id = grid.place_or_update_wheel([x, y, z], radius_m, width_m);
        self.apply_grid_edit(grid, 30, true);
        id
    }

    pub fn resize_wheel_live(
        &mut self,
        wheel_id: u32,
        radius_m: f32,
        width_m: f32,
        record_undo: bool,
    ) {
        if self.world.blueprint.grid_spec.is_some() {
            let mut grid = self.ensure_grid();
            grid.resize_wheel_by_id(wheel_id, radius_m, width_m);
            self.apply_grid_edit(grid, 18, record_undo);
        } else {
            if record_undo {
                self.push_undo();
            }
            let mut bp = self.world.blueprint.clone();
            let r = radius_m.clamp(0.20, 0.90);
            let w = width_m.clamp(0.14, 0.72);
            let mirror_id = if bp.symmetry_x {
                bp.mirror_wheel(wheel_id)
            } else {
                None
            };
            for wh in &mut bp.wheels {
                if wh.id == wheel_id || Some(wh.id) == mirror_id {
                    wh.custom_radius_m = Some(r);
                    wh.custom_width_m = Some(w);
                }
            }
            self.apply_blueprint_edit(bp, 18);
        }
    }

    pub fn resize_all_wheels_live(&mut self, radius_m: f32, width_m: f32, record_undo: bool) {
        let r = radius_m.clamp(0.20, 0.90);
        let w = width_m.clamp(0.14, 0.72);
        if self.world.blueprint.grid_spec.is_some() {
            let mut grid = self.ensure_grid();
            for wh in &mut grid.wheels {
                wh.radius_m = r;
                wh.width_m = w;
            }
            self.apply_grid_edit(grid, 20, record_undo);
        } else {
            if record_undo {
                self.push_undo();
            }
            let mut bp = self.world.blueprint.clone();
            for wh in &mut bp.wheels {
                wh.custom_radius_m = Some(r);
                wh.custom_width_m = Some(w);
            }
            self.apply_blueprint_edit(bp, 20);
        }
    }

    pub fn remove_grid_wheel(&mut self, wheel_id: u32) {
        let mut grid = self.ensure_grid();
        grid.remove_wheel(wheel_id);
        self.apply_grid_edit(grid, 26, true);
    }

    pub fn toggle_accessory(&mut self, x: f32, y: f32, z: f32, kind: &str) {
        let Some(ak) = AccessoryKind::from_slug(kind) else {
            return;
        };
        if self.world.blueprint.grid_spec.is_some() {
            let mut grid = self.ensure_grid();
            grid.toggle_accessory([x, y, z], ak);
            self.apply_grid_edit(grid, 24, true);
        } else {
            self.push_undo();
            let mut bp = self.world.blueprint.clone();
            let target = Vec3::new(x, y, z);
            if let Some((nid, np)) = bp
                .nodes
                .iter()
                .map(|n| (n.id, n.vec()))
                .min_by(|a, b| {
                    (a.1 - target)
                        .length()
                        .partial_cmp(&(b.1 - target).length())
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
            {
                let mk = ak.mount_kind();
                let id = bp.next_id();
                bp.mounts.push(PartMount {
                    id,
                    node_id: nid,
                    kind: mk,
                    dims_override: None,
                    mass_override_kg: None,
                    offset_override: Some((target - np).to_array()),
                    power_scale: None,
                    alternator_kw: None,
                });
            }
            self.apply_blueprint_edit(bp, 24);
        }
    }

    pub fn remove_accessory(&mut self, acc_id: u32) {
        if self.world.blueprint.grid_spec.is_some() {
            let mut grid = self.ensure_grid();
            if let Some(pos) = grid
                .accessories
                .iter()
                .find(|a| a.id == acc_id)
                .map(|a| a.pos)
            {
                let mirror = Vec3::new(-pos[0], pos[1], pos[2]);
                let sym = grid.symmetry_x && pos[0].abs() > 0.18;
                grid.accessories.retain(|a| {
                    !(a.id == acc_id || (sym && (Vec3::from_array(a.pos) - mirror).length() < 0.24))
                });
                self.apply_grid_edit(grid, 22, true);
            }
        } else {
            self.push_undo();
            let mut bp = self.world.blueprint.clone();
            bp.mounts.retain(|m| m.id != acc_id);
            self.apply_blueprint_edit(bp, 22);
        }
    }

    /// Powers the `◀ OPTION ▶` Trade-Off Steppers directly under the Compromise Radar!
    pub fn step_archetype_option(&mut self, category: &str, delta: i32) {
        if self.world.blueprint.grid_spec.is_some() {
            let mut grid = self.ensure_grid();
            let mut lock_notice: Option<String> = None;
            for _ in 0..4 {
                grid.step_option(category, delta);
                let candidate = compile_grid_blueprint(
                    &grid,
                    self.world.blueprint.cockpit.clone(),
                    self.world.blueprint.tuning,
                );
                match self
                    .world
                    .salvage
                    .career
                    .is_option_unlocked(category, &candidate)
                {
                    Ok(()) => {
                        self.apply_grid_edit(grid, 26, true);
                        if let Some(msg) = lock_notice {
                            self.world.salvage.set_event(msg);
                        }
                        return;
                    }
                    Err(msg) => {
                        if lock_notice.is_none() {
                            lock_notice = Some(msg);
                        }
                    }
                }
            }
            if let Some(msg) = lock_notice {
                self.world.salvage.set_event(msg);
            }
            return;
        }

        // Direct non-destructive archetype stepping for hand-built reference & tracked presets
        self.push_undo();
        let mut bp = self.world.blueprint.clone();
        match category {
            "suspension" => {
                let all = [
                    SuspensionKind::Coilover,
                    SuspensionKind::TrailingArm,
                    SuspensionKind::LiveAxle,
                ];
                let cur = bp
                    .wheels
                    .first()
                    .map(|w| w.suspension)
                    .unwrap_or(SuspensionKind::Coilover);
                let idx = all.iter().position(|&x| x == cur).unwrap_or(0) as i32;
                let next = all[(idx + delta).rem_euclid(all.len() as i32) as usize];
                for w in &mut bp.wheels {
                    w.suspension = next;
                }
            }
            "tire" => {
                let cur = bp
                    .wheels
                    .first()
                    .map(|w| w.tire)
                    .unwrap_or(TireKind::Pneumatic);
                let next = if delta != 0 { cur.cycle_next() } else { cur };
                for w in &mut bp.wheels {
                    w.tire = next;
                }
            }
            "drivetrain" => {
                // Determine current effective mode: 0=FWD, 1=RWD, 2=AWD, 3=LOCKED
                let total_w = bp.wheels.len().max(1);
                let driven_w = bp
                    .wheels
                    .iter()
                    .filter(|w| bp.chains.iter().any(|c| c.wheel_id == w.id))
                    .count();
                let cur_idx: i32 = if driven_w >= total_w {
                    if bp.tuning.diff == DiffKind::Locked {
                        3
                    } else {
                        2
                    }
                } else {
                    let sum_z: f32 = bp
                        .wheels
                        .iter()
                        .filter(|w| bp.chains.iter().any(|c| c.wheel_id == w.id))
                        .filter_map(|w| bp.node_pos(w.node_id).map(|p| p.z))
                        .sum();
                    if sum_z < -0.05 {
                        0
                    } else {
                        1
                    }
                };
                let next_idx = (cur_idx + delta).rem_euclid(4);
                bp.tuning.diff = match next_idx {
                    0 => DiffKind::Open,
                    1 | 2 => DiffKind::LimitedSlip,
                    _ => DiffKind::Locked,
                };
                let motors: Vec<(u32, Vec3)> = bp
                    .mounts
                    .iter()
                    .filter(|m| m.kind == MountKind::Motor)
                    .filter_map(|m| bp.node_pos(m.node_id).map(|p| (m.id, p)))
                    .collect();
                if !motors.is_empty() && !bp.wheels.is_empty() {
                    let min_z = bp
                        .wheels
                        .iter()
                        .filter_map(|w| bp.node_pos(w.node_id).map(|p| p.z))
                        .fold(f32::INFINITY, f32::min);
                    let max_z = bp
                        .wheels
                        .iter()
                        .filter_map(|w| bp.node_pos(w.node_id).map(|p| p.z))
                        .fold(f32::NEG_INFINITY, f32::max);
                    let mid_z = 0.5 * (min_z + max_z);
                    bp.chains.clear();
                    for w in &bp.wheels {
                        let Some(wp) = bp.node_pos(w.node_id) else {
                            continue;
                        };
                        let drive_it = match next_idx {
                            0 => wp.z <= mid_z + 0.08,
                            1 => wp.z >= mid_z - 0.08,
                            _ => true,
                        };
                        if drive_it {
                            let mid = motors
                                .iter()
                                .min_by(|a, b| {
                                    (a.1 - wp)
                                        .length()
                                        .partial_cmp(&(b.1 - wp).length())
                                        .unwrap_or(std::cmp::Ordering::Equal)
                                })
                                .map(|m| m.0)
                                .unwrap();
                            bp.chains.push(DriveChain {
                                motor_id: mid,
                                wheel_id: w.id,
                                reversed: false,
                            });
                        }
                    }
                }
            }
            "plating" => {
                // 0 = BareSkeleton, 1 = SheetSkin, 2 = HeavyArmor
                let armor_mass: f32 = bp
                    .mounts
                    .iter()
                    .filter(|m| m.kind == MountKind::Armor)
                    .map(|m| m.effective_mass_kg())
                    .sum();
                let cur_idx: i32 = if armor_mass > 220.0 {
                    2
                } else if armor_mass > 10.0 {
                    1
                } else {
                    0
                };
                let next_idx = (cur_idx + delta).rem_euclid(3);
                bp.mounts.retain(|m| m.kind != MountKind::Armor);
                if next_idx > 0 {
                    let per_node = if next_idx == 1 { 18.0 } else { 52.0 };
                    let nids: Vec<u32> = bp.nodes.iter().map(|n| n.id).collect();
                    for nid in nids {
                        let id = bp.next_id();
                        bp.mounts.push(PartMount {
                            id,
                            node_id: nid,
                            kind: MountKind::Armor,
                            dims_override: Some([0.52, 0.42, 0.52]),
                            mass_override_kg: Some(per_node),
                            offset_override: Some([0.0, 0.10, 0.0]),
                            power_scale: None,
                            alternator_kw: None,
                        });
                    }
                }
            }
            _ => {}
        }
        self.apply_blueprint_edit(bp, 26);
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

    // --- Phase 2: Bits & Bytes Salvage Economy, Dual-Mode Winch & Deckhand Crew Controls ---
    pub fn toggle_career_mode(&mut self) -> bool {
        if !self.world.salvage.career.career_mode {
            let mut starter = Blueprint::preset_cab_nucleus();
            starter.cockpit = self.world.blueprint.cockpit.clone();
            self.undo_stack.clear();
            self.apply_blueprint_raw(starter.clone(), 42);
            self.world.salvage.start_career_mode(&starter);
            let _ = self.world.quicksave();
            true
        } else {
            self.world
                .salvage
                .set_sandbox_mode(&self.world.blueprint.clone());
            false
        }
    }

    pub fn commit_welds_for_drive(&mut self) {
        self.world.salvage.career.commit_welds_for_drive();
    }

    pub fn scrape_together_unlock(&mut self) -> bool {
        match self.world.salvage.career.scrape_together_next_byte() {
            Ok(byte) => {
                if byte == TechByte::WinchMk2
                    && self.world.salvage.winch_tier < WinchTier::Mk2ElectroHawser
                {
                    self.world.salvage.winch_tier = WinchTier::Mk2ElectroHawser;
                } else if byte == TechByte::CryoFoundry {
                    self.world.salvage.winch_tier = WinchTier::Mk3HarpoonCrane;
                }
                self.world.salvage.set_event(format!(
                    "FOUNDRY CRAFTED {} FROM 750 JUNK BITS!",
                    byte.title()
                ));
                true
            }
            Err(msg) => {
                self.world.salvage.set_event(msg);
                false
            }
        }
    }

    pub fn reset_salvage_expedition(&mut self) {
        self.world.salvage.reset_expedition_field();
        self.world
            .salvage
            .set_event("NEW SALVAGE EXPEDITION SPAWNED IN PROVING YARD!");
    }

    pub fn toggle_winch_mode(&mut self) {
        self.world.salvage.winch_mode = self.world.salvage.winch_mode.toggle();
        self.world.salvage.set_event(format!(
            "WINCH MODE → {}",
            self.world.salvage.winch_mode.label()
        ));
    }

    pub fn step_winch_tier(&mut self, delta: i32) {
        let max_t = self.world.salvage.career.max_unlocked_winch();
        self.world.salvage.winch_tier = self.world.salvage.winch_tier.step(delta, max_t);
        self.world.salvage.set_event(format!(
            "WINCH CABLE → {}",
            self.world.salvage.winch_tier.label()
        ));
    }

    pub fn trigger_winch_fire(&mut self) {
        self.world.winch_input.fire_edge = true;
    }

    pub fn trigger_winch_release(&mut self) {
        self.world.winch_input.release_edge = true;
    }

    pub fn trigger_deploy_crew(&mut self) {
        self.world.winch_input.deploy_crew_edge = true;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn set_winch_frame_state(
        &mut self,
        aim_ox: f32,
        aim_oy: f32,
        aim_oz: f32,
        aim_dx: f32,
        aim_dy: f32,
        aim_dz: f32,
        reel_in: bool,
        pay_out: bool,
        night_mode: bool,
    ) {
        self.world.winch_input.aim_origin = Vec3::new(aim_ox, aim_oy, aim_oz);
        self.world.winch_input.aim_dir = Vec3::new(aim_dx, aim_dy, aim_dz);
        self.world.winch_input.reel_in = reel_in;
        self.world.winch_input.pay_out = pay_out;
        self.world.winch_input.night_mode = night_mode;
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
            salvage: self.world.salvage.snapshot(),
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
