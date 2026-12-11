use crate::assembly::{analyze_blueprint, AssemblySummary};
use crate::blueprint::{Blueprint, MountKind, SuspensionKind};
use crate::circuit::{CircuitProgress, CIRCUIT_START_POS, CIRCUIT_START_YAW};
use crate::frame_flex::{FrameFlexSolver, StrutTelemetry};
use crate::math::{Mat3, Quat, Vec3};
use crate::salvage::{SalvageWorld, WinchInput};
use crate::terrain::{sample_proving_yard, SurfaceId, TerrainSample};
use crate::tire3d::{
    distribute_differential_torques, evaluate_dugoff_3d_forces,
    evaluate_suspension_and_tire_vertical, sample_cylinder_torus_3d_with_props,
    wheel_gyroscopic_torque,
};
use crate::world_props::{PropTelemetry, RapierWorld, WorldPropsSnapshot};
use rapier3d::prelude::RigidBodyHandle;
use serde::{Deserialize, Serialize};

pub const DEFAULT_DT: f32 = 1.0 / 120.0;
const GRAVITY: f32 = 9.81;

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct ControlInput {
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub handbrake: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WheelTelemetry {
    pub wheel_id: u32,
    pub hub_world: [f32; 3],
    pub anchor_world: [f32; 3],
    pub compression_m: f32,
    pub tire_squish_m: f32,
    pub camber_deg: f32,
    pub shoulder_offset_m: f32,
    pub steer_angle_rad: f32,
    pub spin_angle_rad: f32,
    pub rim_speed_mps: f32,
    pub normal_load_n: f32,
    pub grounded: bool,
    pub detached: bool,
    pub surface: SurfaceId,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrackTelemetry {
    pub track_id: u32,
    pub belt_speed_mps: f32,
    pub belt_offset_m: f32,
    pub grounded_spans: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Quicksave {
    pub save_version: u32,
    pub blueprint: Blueprint,
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub wheel_compression: Vec<f32>,
    pub wheel_spin: Vec<f32>,
    pub wheel_speed: Vec<f32>,
    pub track_speed: Vec<f32>,
    pub track_offset: Vec<f32>,
    pub flex: FrameFlexSolver,
    pub tick: u64,
    #[serde(default)]
    pub props: Option<WorldPropsSnapshot>,
}

pub struct SimWorld {
    pub blueprint: Blueprint,
    pub summary: AssemblySummary,
    pub flex: FrameFlexSolver,
    pub rapier: RapierWorld,
    pub workshop_breakable: bool,
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub tick: u64,
    pub smoothed_steer: f32,
    pub impact_g: f32,
    pub hull_scrape_ticks: u32,
    pub circuit: CircuitProgress,
    pub salvage: SalvageWorld,
    pub winch_input: WinchInput,
    pub active_surface: SurfaceId,
    pub wheels: Vec<WheelTelemetry>,
    pub tracks: Vec<TrackTelemetry>,
    wheel_relax_ux: Vec<f32>,
    wheel_relax_uy: Vec<f32>,
    quicksave_slot: Option<String>,
}

impl SimWorld {
    pub fn new(blueprint: Blueprint) -> Self {
        let summary = analyze_blueprint(&blueprint);
        let flex = FrameFlexSolver::from_blueprint(&blueprint);
        let n_wheels = blueprint.wheels.len();
        let mut world = Self {
            blueprint,
            summary,
            flex,
            rapier: RapierWorld::new(),
            workshop_breakable: true,
            pos: Vec3::ZERO,
            rot: Quat::IDENTITY,
            lin_vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
            tick: 0,
            smoothed_steer: 0.0,
            impact_g: 0.0,
            hull_scrape_ticks: 0,
            circuit: CircuitProgress::default(),
            salvage: SalvageWorld::new(),
            winch_input: WinchInput::default(),
            active_surface: SurfaceId::ServiceBay,
            wheels: Vec::new(),
            tracks: Vec::new(),
            wheel_relax_ux: vec![0.0; n_wheels],
            wheel_relax_uy: vec![0.0; n_wheels],
            quicksave_slot: None,
        };
        world.reset_on_pad(Vec3::ZERO, 0.0);
        let _ = world.quicksave();
        world
    }

    pub fn rebuild_with_blueprint(&mut self, blueprint: Blueprint, keep_in_bay: bool) {
        self.summary = analyze_blueprint(&blueprint);
        self.flex = FrameFlexSolver::from_blueprint(&blueprint);
        self.blueprint = blueprint;
        let spawn = if keep_in_bay {
            Vec3::ZERO
        } else {
            Vec3::new(self.pos.x, 0.0, self.pos.z)
        };
        self.reset_on_pad(spawn, 0.0);
    }

    pub fn reset_on_pad(&mut self, xz_origin: Vec3, yaw_rad: f32) {
        self.flex = FrameFlexSolver::from_blueprint(&self.blueprint);
        let ground = sample_proving_yard(xz_origin.x, xz_origin.z).height;
        let min_wheel_bottom = self
            .blueprint
            .wheels
            .iter()
            .filter_map(|w| {
                let np = self.blueprint.node_pos(w.node_id)?;
                Some(np.y - w.rest_travel_m() * 0.82 - w.radius_m())
            })
            .fold(f32::INFINITY, f32::min);
        let min_node_bottom = self
            .blueprint
            .nodes
            .iter()
            .map(|n| n.pos[1] - 0.12)
            .fold(f32::INFINITY, f32::min);
        let lowest = min_wheel_bottom.min(min_node_bottom);
        let spawn_y = ground - if lowest.is_finite() { lowest } else { -0.8 } + 0.04;

        let rot = Quat::from_axis_angle(Vec3::UP, yaw_rad);
        let com_local = self.summary.sprung.center_of_mass;
        self.pos = Vec3::new(xz_origin.x, spawn_y, xz_origin.z) + rot.rotate_vec3(com_local);
        self.rot = rot;
        self.lin_vel = Vec3::ZERO;
        self.ang_vel = Vec3::ZERO;
        self.smoothed_steer = 0.0;
        self.impact_g = 0.0;
        self.hull_scrape_ticks = 0;
        self.circuit = CircuitProgress::default();
        self.salvage.reset_on_bay_return();
        self.wheel_relax_ux = vec![0.0; self.blueprint.wheels.len()];
        self.wheel_relax_uy = vec![0.0; self.blueprint.wheels.len()];

        self.wheels = self
            .blueprint
            .wheels
            .iter()
            .map(|w| {
                let np = self.blueprint.node_pos(w.node_id).unwrap_or(Vec3::ZERO);
                let hub_anchor_local = np + Vec3::new(w.lateral_offset_m(), 0.0, 0.0);
                let anchor_w = self.local_to_world(np);
                let hub_local = hub_anchor_local - Vec3::new(0.0, w.rest_travel_m() * 0.75, 0.0);
                let hub_world = self.local_to_world(hub_local);
                WheelTelemetry {
                    wheel_id: w.id,
                    hub_world: hub_world.to_array(),
                    anchor_world: anchor_w.to_array(),
                    compression_m: w.rest_travel_m() * 0.25,
                    tire_squish_m: 0.0,
                    camber_deg: 0.0,
                    shoulder_offset_m: 0.0,
                    steer_angle_rad: 0.0,
                    spin_angle_rad: 0.0,
                    rim_speed_mps: 0.0,
                    normal_load_n: 0.0,
                    grounded: false,
                    detached: false,
                    surface: SurfaceId::ServiceBay,
                }
            })
            .collect();

        self.tracks = self
            .blueprint
            .tracks
            .iter()
            .map(|t| TrackTelemetry {
                track_id: t.id,
                belt_speed_mps: 0.0,
                belt_offset_m: 0.0,
                grounded_spans: 0,
            })
            .collect();

        self.rapier.reset_props();
        self.rapier
            .rebuild_vehicle_colliders(&self.blueprint, &self.summary, &self.flex);
    }

    /// Position vehicle on the Standardized 276m 6-Station Proving-Ground Circuit Start Gate.
    pub fn start_proving_circuit(&mut self) {
        self.reset_on_pad(CIRCUIT_START_POS, CIRCUIT_START_YAW);
        self.circuit = CircuitProgress::start_fresh();
    }

    #[inline]
    pub fn local_to_world(&self, local_pt: Vec3) -> Vec3 {
        let rel = local_pt - self.summary.sprung.center_of_mass;
        self.pos + self.rot.rotate_vec3(rel)
    }

    #[inline]
    pub fn world_to_local_vec(&self, world_vec: Vec3) -> Vec3 {
        self.rot.conjugate().rotate_vec3(world_vec)
    }

    #[inline]
    pub fn world_vel_at(&self, world_pt: Vec3) -> Vec3 {
        self.lin_vel + self.ang_vel.cross(world_pt - self.pos)
    }

    pub fn forward_speed_mps(&self) -> f32 {
        let fwd = self.rot.rotate_vec3(Vec3::FORWARD);
        self.lin_vel.dot(fwd)
    }

    pub fn is_rolled_over(&self) -> bool {
        let up = self.rot.rotate_vec3(Vec3::UP);
        up.y < 0.32
    }

    pub fn roll_pitch_deg(&self) -> (f32, f32) {
        let right = self.rot.rotate_vec3(Vec3::RIGHT);
        let fwd = self.rot.rotate_vec3(Vec3::FORWARD);
        let up = self.rot.rotate_vec3(Vec3::UP);
        let roll = right.y.atan2(up.y).to_degrees();
        let pitch = (-fwd.y).asin().to_degrees();
        (roll, pitch)
    }

    pub fn deformed_nodes_local(&self) -> Vec<(u32, [f32; 3], bool)> {
        self.flex
            .nodes
            .iter()
            .map(|n| {
                let p = n.rest_pos + n.plastic_offset + n.elastic_disp;
                (n.node_id, p.to_array(), n.connected_to_cab)
            })
            .collect()
    }

    pub fn strut_telemetry(&self) -> &[StrutTelemetry] {
        &self.flex.struts
    }

    pub fn prop_telemetry(&self) -> &[PropTelemetry] {
        &self.rapier.telemetry
    }

    // --- Atomic Portable Quicksave / Quickload (P06) ---

    pub fn export_quicksave_json(&self) -> Result<String, String> {
        let snap = Quicksave {
            save_version: 2,
            blueprint: self.blueprint.clone(),
            pos: self.pos,
            rot: self.rot,
            lin_vel: self.lin_vel,
            ang_vel: self.ang_vel,
            wheel_compression: self.wheels.iter().map(|w| w.compression_m).collect(),
            wheel_spin: self.wheels.iter().map(|w| w.spin_angle_rad).collect(),
            wheel_speed: self.wheels.iter().map(|w| w.rim_speed_mps).collect(),
            track_speed: self.tracks.iter().map(|t| t.belt_speed_mps).collect(),
            track_offset: self.tracks.iter().map(|t| t.belt_offset_m).collect(),
            flex: self.flex.clone(),
            tick: self.tick,
            props: Some(self.rapier.export_snapshot()),
        };
        serde_json::to_string_pretty(&snap).map_err(|e| e.to_string())
    }

    pub fn quicksave(&mut self) -> Result<String, String> {
        let json = self.export_quicksave_json()?;
        let _verified: Quicksave = serde_json::from_str(&json).map_err(|e| e.to_string())?;
        self.quicksave_slot = Some(json.clone());
        Ok(json)
    }

    pub fn import_quicksave_json(&mut self, json: &str) -> Result<(), String> {
        let snap: Quicksave =
            serde_json::from_str(json).map_err(|e| format!("Invalid quicksave JSON: {e}"))?;
        if snap.save_version != 1 && snap.save_version != 2 {
            return Err(format!("Unsupported quicksave version {}", snap.save_version));
        }
        snap.blueprint
            .validate_for_drive()
            .map_err(|errs| errs.join("; "))?;
        if !snap.pos.is_finite() || !snap.lin_vel.is_finite() || !snap.ang_vel.is_finite() {
            return Err("Quicksave contains non-finite simulation state.".into());
        }

        self.summary = analyze_blueprint(&snap.blueprint);
        self.blueprint = snap.blueprint;
        self.reset_on_pad(Vec3::ZERO, 0.0);
        self.pos = snap.pos;
        self.rot = snap.rot.normalize();
        self.lin_vel = snap.lin_vel;
        self.ang_vel = snap.ang_vel;
        self.flex = snap.flex;
        self.tick = snap.tick;
        self.smoothed_steer = 0.0;
        for (i, w) in self.wheels.iter_mut().enumerate() {
            if let Some(&c) = snap.wheel_compression.get(i) {
                w.compression_m = c;
            }
            if let Some(&s) = snap.wheel_spin.get(i) {
                w.spin_angle_rad = s;
            }
            if let Some(&v) = snap.wheel_speed.get(i) {
                w.rim_speed_mps = v;
            }
        }
        for (i, t) in self.tracks.iter_mut().enumerate() {
            if let Some(&v) = snap.track_speed.get(i) {
                t.belt_speed_mps = v;
            }
            if let Some(&o) = snap.track_offset.get(i) {
                t.belt_offset_m = o;
            }
        }
        if let Some(ref ps) = snap.props {
            self.rapier.restore_snapshot(ps);
        }
        self.rapier
            .sync_vehicle_deformed_colliders(&self.blueprint, &self.summary, &self.flex);
        Ok(())
    }

    pub fn quickload(&mut self) -> Result<(), String> {
        let Some(saved) = self.quicksave_slot.clone() else {
            return Err("No valid quicksave stored yet.".into());
        };
        self.import_quicksave_json(&saved)
    }

    // --- 120 Hz Physics v1 Step (3D Cylinder-Torus Dugoff Tires + Suspension Linkages + Differentials + 3D Beam Flex) ---

    pub fn step(&mut self, input: ControlInput, dt: f32) {
        self.step_internal(input, dt, &sample_proving_yard, true);
    }

    pub fn step_with_terrain<F>(&mut self, input: ControlInput, dt: f32, terrain: &F)
    where
        F: Fn(f32, f32) -> TerrainSample,
    {
        self.step_internal(input, dt, terrain, false);
    }

    fn step_internal<F>(
        &mut self,
        input: ControlInput,
        dt: f32,
        terrain: &F,
        use_world_props: bool,
    ) where
        F: Fn(f32, f32) -> TerrainSample,
    {
        let dt = dt.clamp(1.0 / 480.0, 1.0 / 30.0);
        let mass = self.summary.sprung.total_mass.max(50.0);
        let pre_vel = self.lin_vel;
        let tuning = self.blueprint.tuning;

        let chassis_right = self.rot.rotate_vec3(Vec3::RIGHT);
        let chassis_up = self.rot.rotate_vec3(Vec3::UP);
        let chassis_fwd = self.rot.rotate_vec3(Vec3::FORWARD);

        // 1. Driver Intent, Speed-Sensitive Steering & Counter-Steer Assist
        let fwd_speed = self.lin_vel.dot(chassis_fwd);
        let lat_speed = self.lin_vel.dot(chassis_right);
        let planar_speed = (fwd_speed * fwd_speed + lat_speed * lat_speed).sqrt();

        let speed_t = (planar_speed / 24.0).clamp(0.0, 1.0);
        let max_steer_rad = (37.0_f32.to_radians()) * (1.0 - 0.50 * speed_t);

        let slip_assist = if fwd_speed > 4.0 && !input.handbrake {
            let body_slip = lat_speed.atan2(fwd_speed).clamp(-0.55, 0.55);
            -body_slip * 0.28
        } else {
            0.0
        };

        let target_steer = (input.steer.clamp(-1.0, 1.0) + slip_assist).clamp(-1.0, 1.0);
        self.smoothed_steer += (target_steer - self.smoothed_steer) * (9.5 * dt).min(1.0);

        let (drive_cmd, service_brake) = if input.throttle > 0.02 && input.brake > 0.02 {
            (0.0, input.brake.clamp(0.0, 1.0))
        } else if input.brake > 0.02 {
            if fwd_speed > 1.1 {
                (0.0, input.brake.clamp(0.0, 1.0))
            } else {
                (-input.brake.clamp(0.0, 1.0) * 0.72, 0.0)
            }
        } else {
            (input.throttle.clamp(0.0, 1.0), 0.0)
        };

        // 2. Arbitrary-Axle Ackermann Turn-Center Geometry
        let center_angle = self.smoothed_steer * max_steer_rad;
        let mut unsteered_z_sum = 0.0_f32;
        let mut unsteered_cnt = 0usize;
        for w in &self.blueprint.wheels {
            if !self.flex.is_node_connected(w.node_id) {
                continue;
            }
            let is_steered = !self.blueprint.is_wheel_in_track(w.id)
                && self.blueprint.steer_rods.iter().any(|s| s.wheel_id == w.id);
            if !is_steered {
                if let Some(np) = self.flex.deformed_node_pos(w.node_id) {
                    unsteered_z_sum += np.z;
                    unsteered_cnt += 1;
                }
            }
        }
        let pivot_z = if unsteered_cnt > 0 {
            unsteered_z_sum / (unsteered_cnt as f32)
        } else {
            self.summary.sprung.center_of_mass.z
        };
        let ref_wb = self.summary.wheelbase_m.max(1.2);
        let turn_radius = if center_angle.abs() > 1e-3 {
            Some(ref_wb / center_angle.tan())
        } else {
            None
        };

        // 3. Pre-pass: Differential Torque Allocation for Independent Chained Wheels!
        let live_used_kw = self.summary.used_kw + self.salvage.active_draw_kw;
        let power_eff = if self.summary.motor_count == 0 {
            0.0
        } else if live_used_kw <= self.summary.generated_kw + 0.01 {
            1.0
        } else {
            (self.summary.generated_kw / live_used_kw.max(1.0)).clamp(0.45, 1.0)
        };
        let motor_torque_each = 4_100.0_f32 * power_eff;
        let has_steered_wheels = self.summary.steered_wheel_count > 0;
        let dual_tracks = self.blueprint.tracks.len() >= 2;

        // Collect all non-track driven wheel indices whose motor AND wheel nodes are still attached to the Cab!
        let mut driven_wheel_indices: Vec<usize> = Vec::new();
        let mut driven_omegas: Vec<f32> = Vec::new();
        let mut driven_grip_caps: Vec<f32> = Vec::new();
        let mut total_standalone_motor_torque = 0.0_f32;

        for (wi, wm) in self.blueprint.wheels.iter().enumerate() {
            if self.blueprint.is_wheel_in_track(wm.id) || !self.flex.is_node_connected(wm.node_id) {
                continue;
            }
            let active_chains: Vec<_> = self
                .blueprint
                .chains
                .iter()
                .filter(|c| {
                    c.wheel_id == wm.id
                        && self
                            .blueprint
                            .mounts
                            .iter()
                            .find(|m| m.id == c.motor_id)
                            .map(|m| self.flex.is_node_connected(m.node_id))
                            .unwrap_or(false)
                })
                .collect();
            if !active_chains.is_empty() {
                let r = wm.radius_m();
                let omega = self.wheels[wi].rim_speed_mps / r;
                let v_ratio = (self.wheels[wi].rim_speed_mps.abs() / 25.0).clamp(0.0, 1.15);
                let rev = if active_chains.iter().any(|c| c.reversed) {
                    -1.0
                } else {
                    1.0
                };
                let chain_power_sum: f32 = active_chains
                    .iter()
                    .map(|c| {
                        self.blueprint
                            .mounts
                            .iter()
                            .find(|m| m.id == c.motor_id)
                            .map(|m| m.effective_power_scale())
                            .unwrap_or(1.0)
                    })
                    .sum();
                // Contribute motor torque share per active chain (scaled by volumetric engine power!)
                total_standalone_motor_torque += chain_power_sum
                    * (motor_torque_each * 0.55)
                    * (1.0 - 0.68 * v_ratio).max(0.10)
                    * drive_cmd
                    * rev;
                let prev_grip_cap = if self.wheels[wi].grounded {
                    self.wheels[wi].surface.grip_mu()
                        * wm.tire.grip_multiplier()
                        * tuning.grip_scale
                        * self.wheels[wi].normal_load_n
                        * r
                } else {
                    25.0 // airborne wheel breaks traction immediately on an Open Diff!
                };
                driven_wheel_indices.push(wi);
                driven_omegas.push(omega);
                driven_grip_caps.push(prev_grip_cap);
            }
        }

        let diff_torques = distribute_differential_torques(
            tuning.diff,
            total_standalone_motor_torque,
            &driven_omegas,
            &driven_grip_caps,
        );
        let mut wheel_allocated_torque = vec![0.0_f32; self.blueprint.wheels.len()];
        for (k, &wi) in driven_wheel_indices.iter().enumerate() {
            wheel_allocated_torque[wi] = diff_torques[k];
        }

        // Track Loop Motor Torque Setup
        let mut track_net_long_force = vec![0.0_f32; self.tracks.len()];
        let mut track_drive_force = vec![0.0_f32; self.tracks.len()];
        let mut track_eff_mass = vec![35.0_f32; self.tracks.len()];
        for (ti, t) in self.blueprint.tracks.iter().enumerate() {
            self.tracks[ti].grounded_spans = 0;
            let mut m_eff = 24.0;
            let mut side_x = 0.0_f32;
            for &wid in &t.wheel_ids {
                if let Some(wm) = self.blueprint.wheels.iter().find(|w| w.id == wid) {
                    m_eff += 0.5 * wm.mass_kg();
                    if let Some(np) = self.flex.deformed_node_pos(wm.node_id) {
                        side_x += np.x + wm.lateral_offset_m();
                    }
                }
            }
            side_x /= t.wheel_ids.len().max(1) as f32;
            track_eff_mass[ti] = m_eff;

            let mut chain_power_on_track = 0.0_f32;
            let mut rev_sign = 1.0_f32;
            for c in &self.blueprint.chains {
                if let Some(motor) = self.blueprint.mounts.iter().find(|m| m.id == c.motor_id) {
                    if self.flex.is_node_connected(motor.node_id) && t.wheel_ids.contains(&c.wheel_id)
                    {
                        chain_power_on_track += motor.effective_power_scale();
                        if c.reversed {
                            rev_sign = -1.0;
                        }
                    }
                }
            }
            if chain_power_on_track > 0.0 {
                let side_sign = if side_x < -0.05 {
                    -1.0
                } else if side_x > 0.05 {
                    1.0
                } else {
                    0.0
                };
                let skid_cmd =
                    if !has_steered_wheels && dual_tracks && self.smoothed_steer.abs() > 0.03 {
                        if drive_cmd.abs() < 0.08 {
                            -side_sign * self.smoothed_steer * 0.85
                        } else {
                            drive_cmd
                                * (1.0 - side_sign * self.smoothed_steer * 0.85).clamp(-0.4, 1.35)
                        }
                    } else {
                        drive_cmd
                    };

                let avg_r = t
                    .wheel_ids
                    .iter()
                    .filter_map(|wid| self.blueprint.wheels.iter().find(|w| w.id == *wid))
                    .map(|w| w.radius_m())
                    .sum::<f32>()
                    / (t.wheel_ids.len().max(1) as f32);
                let v_ratio = (self.tracks[ti].belt_speed_mps.abs() / 22.0).clamp(0.0, 1.15);
                let torque = chain_power_on_track
                    * motor_torque_each
                    * (1.0 - 0.72 * v_ratio).max(0.08)
                    * skid_cmd
                    * rev_sign;
                track_drive_force[ti] = torque / avg_r.max(0.2);
            }
        }

        // 4. Accumulate 3D Forces, Torques & Per-Node Elastic Structural Loads
        let mut total_force = Vec3::new(0.0, -mass * GRAVITY, 0.0);
        total_force += -self.lin_vel * (0.42 * self.lin_vel.length() + 12.0);
        let mut total_torque = Vec3::ZERO;
        let mut node_ext_forces_local = vec![Vec3::ZERO; self.flex.nodes.len()];

        let prev_compressions: Vec<f32> = self.wheels.iter().map(|w| w.compression_m).collect();
        let mut grounded_wheel_hubs: Vec<(u32, Vec3, f32, Option<usize>)> =
            Vec::with_capacity(self.blueprint.wheels.len());
        let mut prop_reaction_impulses: Vec<(RigidBodyHandle, Vec3, Vec3)> = Vec::new();

        for (wi, wm) in self.blueprint.wheels.iter().enumerate() {
            let Some(node_idx) = self
                .flex
                .nodes
                .iter()
                .position(|n| n.node_id == wm.node_id)
            else {
                continue;
            };
            let connected = self.flex.nodes[node_idx].connected_to_cab;
            self.wheels[wi].detached = !connected;

            let node_local = self.flex.nodes[node_idx].rest_pos
                + self.flex.nodes[node_idx].plastic_offset
                + self.flex.nodes[node_idx].elastic_disp;
            let hub_mount_local = node_local + Vec3::new(wm.lateral_offset_m(), 0.0, 0.0);
            let node_theta = self.flex.nodes[node_idx].theta;

            let inner_anchor_world = self.local_to_world(node_local);
            let anchor_world = self.local_to_world(hub_mount_local);
            self.wheels[wi].anchor_world = inner_anchor_world.to_array();

            if !connected {
                // Severed wheel no longer supports or drives the vehicle!
                self.wheels[wi].grounded = false;
                self.wheels[wi].normal_load_n = 0.0;
                self.wheels[wi].hub_world =
                    (anchor_world - chassis_up * wm.rest_travel_m()).to_array();
                continue;
            }

            let track_idx = self
                .blueprint
                .tracks
                .iter()
                .position(|t| t.wheel_ids.contains(&wm.id));

            let steer_angle = if track_idx.is_none() {
                if let Some(rod) = self.blueprint.steer_rods.iter().find(|s| s.wheel_id == wm.id) {
                    let sign = if rod.inverted { -1.0 } else { 1.0 };
                    let dz = pivot_z - hub_mount_local.z;
                    if let Some(r_turn) = turn_radius {
                        let denom = r_turn - hub_mount_local.x;
                        let ack = if denom.abs() > 0.25 {
                            (dz / denom).atan()
                        } else {
                            center_angle * dz.signum()
                        };
                        (ack * sign).clamp(-max_steer_rad * 1.18, max_steer_rad * 1.18)
                    } else {
                        0.0
                    }
                } else {
                    0.0
                }
            } else {
                0.0
            };
            self.wheels[wi].steer_angle_rad = steer_angle;

            // LiveAxle / TrailingArm kinematic camber & axle tilt + elastic frame twist!
            let mut extra_camber_roll = node_theta.z;
            let mut anti_roll_force = 0.0_f32;
            if wm.suspension == SuspensionKind::LiveAxle {
                if let Some(partner_id) = self.blueprint.mirror_wheel(wm.id) {
                    if let Some(pi) = self
                        .blueprint
                        .wheels
                        .iter()
                        .position(|ow| ow.id == partner_id)
                    {
                        let diff_comp = prev_compressions[wi] - prev_compressions[pi];
                        // Anti-Roll Bar cross-wheel force transfer!
                        anti_roll_force = 15_500.0 * tuning.spring_scale * diff_comp;
                        let axle_span = (hub_mount_local.x.abs() * 2.0).max(0.8);
                        let sign_x = hub_mount_local.x.signum();
                        extra_camber_roll += (diff_comp * sign_x / axle_span).atan() * 0.65;
                    }
                }
            } else if wm.suspension == SuspensionKind::TrailingArm {
                // Swing-arm roll-camber compensation
                let stroke_frac = prev_compressions[wi] / wm.rest_travel_m().max(0.2);
                extra_camber_roll -= hub_mount_local.x.signum() * (stroke_frac - 0.3) * 0.10;
            }

            let q_steer = Quat::from_axis_angle(Vec3::UP, -steer_angle);
            let q_camber = Quat::from_axis_angle(Vec3::FORWARD, extra_camber_roll);
            let q_wheel_local = q_steer.mul_quat(q_camber);

            let wheel_fwd = self.rot.rotate_vec3(q_wheel_local.rotate_vec3(Vec3::FORWARD));
            let wheel_axle = self.rot.rotate_vec3(q_wheel_local.rotate_vec3(Vec3::RIGHT));
            let susp_up = self.rot.rotate_vec3(q_camber.rotate_vec3(Vec3::UP));

            let rest_len = wm.rest_travel_m();
            let radius = wm.radius_m();
            let width = wm.width_m();

            // Trailing-arm rearward arc swing under compression
            let trailing_shift = if wm.suspension == SuspensionKind::TrailingArm {
                let arm_l = 0.85_f32;
                let c = prev_compressions[wi].clamp(0.0, arm_l * 0.7);
                arm_l - (arm_l * arm_l - c * c).sqrt()
            } else {
                0.0
            };
            let eff_anchor_world = anchor_world - chassis_fwd * trailing_shift;

            // 3D Volumetric Cylinder-Torus Contact Sampling across width W and arc R (including fallen workshop rubble)!
            let c3d = sample_cylinder_torus_3d_with_props(
                eff_anchor_world,
                susp_up,
                wheel_fwd,
                wheel_axle,
                rest_len,
                radius,
                width,
                terrain,
                if use_world_props {
                    Some(&self.rapier)
                } else {
                    None
                },
            );

            if c3d.grounded {
                let clamped_comp = c3d.suspension_comp_m.clamp(0.0, rest_len * 1.22);
                let comp_vel = ((clamped_comp - prev_compressions[wi]) / dt).clamp(-7.5, 7.5);
                self.wheels[wi].compression_m = clamped_comp;
                self.wheels[wi].grounded = true;
                self.wheels[wi].surface = c3d.surface;
                self.wheels[wi].camber_deg = c3d.camber_rad.to_degrees();
                self.wheels[wi].shoulder_offset_m = c3d.shoulder_offset_m;
                self.active_surface = c3d.surface;

                let (base_normal_n, tire_squish) = evaluate_suspension_and_tire_vertical(
                    wm,
                    clamped_comp,
                    comp_vel,
                    tuning.spring_scale,
                    tuning.damping_scale,
                    mass * GRAVITY * 4.8,
                );
                let normal_n = (base_normal_n + anti_roll_force).clamp(0.0, mass * GRAVITY * 5.0);
                self.wheels[wi].normal_load_n = normal_n;
                self.wheels[wi].tire_squish_m = tire_squish;

                // Visual hub accounts for suspension travel minus radial tire squish
                let hub_world = eff_anchor_world - susp_up * (rest_len - clamped_comp + tire_squish * 0.6);
                self.wheels[wi].hub_world = hub_world.to_array();
                grounded_wheel_hubs.push((wm.id, hub_world, radius, track_idx));

                let v_contact = self.world_vel_at(c3d.contact_point_world);
                let t_fwd = (wheel_fwd - c3d.normal * wheel_fwd.dot(c3d.normal)).normalize_or_zero();
                let t_right =
                    (wheel_axle - c3d.normal * wheel_axle.dot(c3d.normal)).normalize_or_zero();
                let v_long = v_contact.dot(t_fwd);
                let v_lat = v_contact.dot(t_right);

                // Integrate wheel spin from allocated Differential Torque (or coupled TrackLoop belt!)
                let rim_v = if let Some(ti) = track_idx {
                    self.tracks[ti].grounded_spans += 1;
                    self.tracks[ti].belt_speed_mps
                } else {
                    let i_rot = wm.rotational_inertia();
                    let i_linear = (i_rot / (radius * radius)).max(8.0);
                    let mut wheel_v = self.wheels[wi].rim_speed_mps;

                    let alloc_tau = wheel_allocated_torque[wi];
                    if alloc_tau.abs() > 0.1 {
                        let skid_factor = if !has_steered_wheels && hub_mount_local.x.abs() > 0.1 {
                            1.0 - hub_mount_local.x.signum() * self.smoothed_steer * 0.55
                        } else {
                            1.0
                        };
                        wheel_v += ((alloc_tau * skid_factor / radius) / i_linear) * dt;
                    }
                    self.wheels[wi].rim_speed_mps = wheel_v;
                    wheel_v
                };

                let hb_rear = input.handbrake && hub_mount_local.z > pivot_z - 0.1;
                let (f_long, f_lat) = evaluate_dugoff_3d_forces(
                    wm,
                    c3d.surface,
                    normal_n,
                    rim_v,
                    v_long,
                    v_lat,
                    c3d.camber_rad,
                    tuning.grip_scale,
                    hb_rear,
                    &mut self.wheel_relax_ux[wi],
                    &mut self.wheel_relax_uy[wi],
                    dt,
                );

                if let Some(ti) = track_idx {
                    track_net_long_force[ti] += f_long;
                } else {
                    let i_rot = wm.rotational_inertia();
                    let i_linear = (i_rot / (radius * radius)).max(8.0);
                    let brake_level = service_brake.max(if hb_rear { 1.0 } else { 0.0 });
                    self.wheels[wi].rim_speed_mps -= (f_long / i_linear) * dt;
                    if brake_level > 0.01 {
                        let brake_force_cap = 3_400.0_f32;
                        let dv = (brake_level * (brake_force_cap / i_linear) * dt)
                            .min(self.wheels[wi].rim_speed_mps.abs());
                        self.wheels[wi].rim_speed_mps -=
                            self.wheels[wi].rim_speed_mps.signum() * dv;
                    } else if wheel_allocated_torque[wi].abs() < 0.5 {
                        self.wheels[wi].rim_speed_mps +=
                            (v_long - self.wheels[wi].rim_speed_mps) * (12.0 * dt).min(1.0);
                    }
                    self.wheels[wi].spin_angle_rad += (self.wheels[wi].rim_speed_mps / radius) * dt;

                    // 3D Gyroscopic Precession from spinning tire mass!
                    let omega_w = self.wheels[wi].rim_speed_mps / radius;
                    total_torque +=
                        wheel_gyroscopic_torque(self.ang_vel, wheel_axle, i_rot, omega_w);
                }

                // Trailing-arm anti-squat pitch reaction on drive thrust!
                let anti_squat_up = if wm.suspension == SuspensionKind::TrailingArm {
                    c3d.normal * (f_long * 0.16).clamp(-1_200.0, 1_800.0)
                } else {
                    Vec3::ZERO
                };

                let f_susp = c3d.normal * normal_n + anti_squat_up;
                let f_contact = f_susp + t_fwd * f_long + t_right * f_lat;

                // True 3D contact point includes outer +/-W/2 shoulder migration!
                let raw_arm = c3d.contact_point_world - self.pos;
                let force_pt = self.pos + Vec3::new(raw_arm.x, raw_arm.y * 0.80, raw_arm.z);
                total_force += f_contact;
                total_torque += (force_pt - self.pos).cross(f_contact);
                if let Some(prop_rb) = c3d.hit_prop_body {
                    prop_reaction_impulses.push((
                        prop_rb,
                        -f_contact * dt,
                        c3d.contact_point_world,
                    ));
                }

                // Feed suspension & curb-shock reaction into the 3D Frame Beam Stress Solver
                // (capped by polyurethane suspension mount bushing compliance)!
                let shock_boost = if comp_vel > 0.8 {
                    1.0 + (comp_vel - 0.8) * 0.30 * wm.tire.shock_transmission()
                } else {
                    1.0
                };
                let raw_mount_f = f_susp * shock_boost + t_fwd * (f_long * 0.5);
                let max_mount_f = mass * GRAVITY * 1.55;
                let mount_f_mag = raw_mount_f.length();
                let mount_f = if mount_f_mag > max_mount_f && mount_f_mag > 1e-3 {
                    raw_mount_f * (max_mount_f / mount_f_mag)
                } else {
                    raw_mount_f
                };
                node_ext_forces_local[node_idx] += self.world_to_local_vec(mount_f);
            } else {
                // Airborne wheel droops to rest stop; decay Dugoff carcass bristles
                self.wheels[wi].compression_m *= (1.0 - 12.0 * dt).max(0.0);
                self.wheels[wi].tire_squish_m = 0.0;
                self.wheels[wi].normal_load_n = 0.0;
                self.wheels[wi].grounded = false;
                self.wheel_relax_ux[wi] *= (1.0 - 10.0 * dt).max(0.0);
                self.wheel_relax_uy[wi] *= (1.0 - 10.0 * dt).max(0.0);

                let hub_world = eff_anchor_world - susp_up * rest_len;
                self.wheels[wi].hub_world = hub_world.to_array();
                grounded_wheel_hubs.push((wm.id, hub_world, radius, track_idx));

                if track_idx.is_none() {
                    let i_rot = wm.rotational_inertia();
                    let i_linear = (i_rot / (radius * radius)).max(8.0);
                    if wheel_allocated_torque[wi].abs() > 0.5 {
                        // On an Open Diff, an airborne wheel spins up rapidly while starving the grounded side!
                        self.wheels[wi].rim_speed_mps = (self.wheels[wi].rim_speed_mps
                            + ((wheel_allocated_torque[wi] / radius) / i_linear) * dt)
                            .clamp(-28.0, 32.0);
                    } else {
                        self.wheels[wi].rim_speed_mps *= (1.0 - 1.5 * dt).max(0.0);
                    }
                    self.wheels[wi].spin_angle_rad += (self.wheels[wi].rim_speed_mps / radius) * dt;
                    let omega_w = self.wheels[wi].rim_speed_mps / radius;
                    total_torque +=
                        wheel_gyroscopic_torque(self.ang_vel, wheel_axle, i_rot, omega_w);
                }
            }
        }

        // 5. Track Belt Span Bridge Contacts & Momentum Integration
        for (ti, t) in self.blueprint.tracks.iter().enumerate() {
            for pair in t.wheel_ids.windows(2) {
                let (id_a, id_b) = (pair[0], pair[1]);
                let Some(&(_, hub_a, r_a, _)) = grounded_wheel_hubs.iter().find(|x| x.0 == id_a)
                else {
                    continue;
                };
                let Some(&(_, hub_b, r_b, _)) = grounded_wheel_hubs.iter().find(|x| x.0 == id_b)
                else {
                    continue;
                };
                let bottom_a = hub_a - chassis_up * r_a;
                let bottom_b = hub_b - chassis_up * r_b;

                for &u in &[0.35_f32, 0.65_f32] {
                    let span_pt = bottom_a * (1.0 - u) + bottom_b * u;
                    let mut samp = terrain(span_pt.x, span_pt.z);
                    let mut span_prop = None;
                    if use_world_props {
                        if let Some((py, pn, prb)) = self.rapier.sample_rubble_surface(
                            span_pt.y + 0.52,
                            samp.height,
                            span_pt.x,
                            span_pt.z,
                        ) {
                            samp.height = py;
                            samp.normal = pn;
                            samp.surface = SurfaceId::ServiceBay;
                            span_prop = Some(prb);
                        }
                    }
                    let pen = samp.height - span_pt.y;
                    if pen > 0.0 && pen < 0.65 && chassis_up.dot(samp.normal) > 0.2 {
                        self.tracks[ti].grounded_spans += 1;
                        let v_pt = self.world_vel_at(span_pt);
                        let n_vel = v_pt.dot(samp.normal);
                        let span_n =
                            (18_000.0 * pen - 2_200.0 * n_vel).clamp(0.0, mass * GRAVITY * 1.5);
                        if span_n > 1.0 {
                            let t_fwd = (chassis_fwd - samp.normal * chassis_fwd.dot(samp.normal))
                                .normalize_or_zero();
                            let t_right = (chassis_right
                                - samp.normal * chassis_right.dot(samp.normal))
                            .normalize_or_zero();
                            let v_long = v_pt.dot(t_fwd);
                            let v_lat = v_pt.dot(t_right);
                            let mu =
                                (samp.surface.grip_mu() * 1.08 * tuning.grip_scale).min(1.65);
                            let max_g = mu * span_n;
                            let slip = self.tracks[ti].belt_speed_mps - v_long;
                            let mut f_long = (slip * span_n * 0.50).clamp(-max_g, max_g);
                            let mut f_lat = (-v_lat * span_n * 0.65).clamp(-max_g, max_g);
                            let mag = (f_long * f_long + f_lat * f_lat).sqrt();
                            if mag > max_g && mag > 1e-4 {
                                f_long *= max_g / mag;
                                f_lat *= max_g / mag;
                            }
                            track_net_long_force[ti] += f_long;
                            let f_span = samp.normal * span_n + t_fwd * f_long + t_right * f_lat;
                            total_force += f_span;
                            total_torque += (span_pt - self.pos).cross(f_span);
                            if let Some(prb) = span_prop {
                                prop_reaction_impulses.push((prb, -f_span * dt, span_pt));
                            }
                        }
                    }
                }
            }

            let m_eff = track_eff_mass[ti].max(20.0);
            let mut v_belt = self.tracks[ti].belt_speed_mps;
            v_belt += ((track_drive_force[ti] - track_net_long_force[ti]) / m_eff) * dt;

            let brake_lvl = if input.handbrake { 1.0 } else { service_brake };
            if brake_lvl > 0.01 {
                let dv = (brake_lvl * (5_600.0 / m_eff) * dt).min(v_belt.abs());
                v_belt -= v_belt.signum() * dv;
            } else if track_drive_force[ti].abs() < 1.0 && self.tracks[ti].grounded_spans == 0 {
                v_belt *= (1.0 - 2.0 * dt).max(0.0);
            }
            v_belt = v_belt.clamp(-20.0, 24.0);
            self.tracks[ti].belt_speed_mps = v_belt;
            self.tracks[ti].belt_offset_m += v_belt * dt;

            for &wid in &t.wheel_ids {
                if let Some((wi, wm)) = self
                    .blueprint
                    .wheels
                    .iter()
                    .enumerate()
                    .find(|(_, w)| w.id == wid)
                {
                    let r = wm.radius_m();
                    self.wheels[wi].rim_speed_mps = v_belt;
                    self.wheels[wi].spin_angle_rad += (v_belt / r) * dt;
                }
            }
        }

        // 6. Deformed Frame Node & Biostasis Cab Rollover Hull Bumpers (feeds crash impacts straight into beam stress!)
        let mut scraped_ground_this_tick = false;
        for (ni, nf) in self.flex.nodes.iter().enumerate() {
            if !nf.connected_to_cab {
                continue;
            }
            let lp = nf.rest_pos + nf.plastic_offset + nf.elastic_disp - Vec3::new(0.0, 0.07, 0.0);
            let wp = self.local_to_world(lp);
            let samp = terrain(wp.x, wp.z);
            let pen = samp.height - wp.y;
            if pen > 0.0 {
                let v_pt = self.world_vel_at(wp);
                let vn = v_pt.dot(samp.normal);
                let fn_mag = (48_000.0 * pen - 5_200.0 * vn).clamp(0.0, mass * GRAVITY * 6.0);
                if fn_mag > 0.0 {
                    if fn_mag > 180.0 {
                        scraped_ground_this_tick = true;
                    }
                    let v_tan = v_pt - samp.normal * vn;
                    let f_fric = -v_tan * (fn_mag * 0.55).min(3_500.0);
                    let f_hull = samp.normal * fn_mag + f_fric;
                    total_force += f_hull;
                    total_torque += (wp - self.pos).cross(f_hull);
                    let flex_cap = mass * GRAVITY * 1.35;
                    let fh_len = f_hull.length();
                    let f_hull_flex = if fh_len > flex_cap && fh_len > 1e-3 {
                        f_hull * (flex_cap / fh_len)
                    } else {
                        f_hull
                    };
                    node_ext_forces_local[ni] += self.world_to_local_vec(f_hull_flex);
                }
            }
        }

        let cab_c = self.blueprint.cab_center_local();
        let cab_half = MountKind::Cab.dimensions_m() * 0.5;
        for sx in [-1.0_f32, 1.0] {
            for sy in [-1.0_f32, 1.0] {
                for sz in [-1.0_f32, 1.0] {
                    let lp = cab_c + Vec3::new(cab_half.x * sx, cab_half.y * sy, cab_half.z * sz);
                    let wp = self.local_to_world(lp);
                    let samp = terrain(wp.x, wp.z);
                    let pen = samp.height - wp.y;
                    if pen > 0.0 {
                        let v_pt = self.world_vel_at(wp);
                        let vn = v_pt.dot(samp.normal);
                        let fn_mag =
                            (48_000.0 * pen - 5_200.0 * vn).clamp(0.0, mass * GRAVITY * 6.0);
                        if fn_mag > 0.0 {
                            if fn_mag > 180.0 {
                                scraped_ground_this_tick = true;
                            }
                            let v_tan = v_pt - samp.normal * vn;
                            let f_fric = -v_tan * (fn_mag * 0.55).min(3_500.0);
                            let f_hull = samp.normal * fn_mag + f_fric;
                            total_force += f_hull;
                            total_torque += (wp - self.pos).cross(f_hull);
                        }
                    }
                }
            }
        }
        if scraped_ground_this_tick {
            self.hull_scrape_ticks += 1;
        }

        // 6b. Phase 2 Salvage Extraction, Dual-Mode Winch Cable Tension, Deckhand Runner & Stealth Patrol Drones
        if use_world_props && self.workshop_breakable {
            let w_in = self.winch_input;
            self.winch_input.fire_edge = false;
            self.winch_input.release_edge = false;
            self.winch_input.deploy_crew_edge = false;
            let salv_forces = self.salvage.step(
                &self.blueprint,
                &self.flex,
                self.pos,
                self.rot,
                self.lin_vel,
                self.ang_vel,
                self.summary.sprung.center_of_mass,
                self.summary.gross_mass.max(mass),
                self.impact_g,
                power_eff,
                self.summary.floodlight_count,
                self.circuit.active,
                w_in,
                dt,
            );
            total_force += salv_forces.chassis_force_world;
            total_torque += salv_forces.chassis_torque_world;
            if salv_forces.rammer_impulse_world.length_sq() > 1.0 {
                total_force += salv_forces.rammer_impulse_world * (1.0 / dt);
            }
            if let Some((wn_idx, wf_local)) = salv_forces.winch_node_force {
                if wn_idx < node_ext_forces_local.len() {
                    node_ext_forces_local[wn_idx] += wf_local;
                }
            }
        }

        // 7. 6-DOF Rigid-Body Integration + Rapier3D Destructible Workshop / Prop Collision Coupling
        let lin_acc_free = total_force * (1.0 / mass);
        let mut v_pred = self.lin_vel + lin_acc_free * dt;

        let r_mat = Mat3::from_quat(self.rot);
        let i_world = r_mat
            .mul_mat(self.summary.sprung.inertia_com)
            .mul_mat(r_mat.transpose());
        let inv_i_world = i_world.inverse_or_diag();
        let gyro = self.ang_vel.cross(i_world.mul_vec(self.ang_vel));
        let ang_acc = inv_i_world.mul_vec(total_torque - gyro);
        let mut w_pred = (self.ang_vel + ang_acc * dt) * (1.0 - 0.35 * dt).max(0.0);

        let any_grounded = self.wheels.iter().any(|w| w.grounded);
        if any_grounded
            && drive_cmd.abs() < 0.01
            && v_pred.length() < 0.16
            && w_pred.length() < 0.16
        {
            let damp = (1.0 - 14.0 * dt).max(0.0);
            v_pred.x *= damp;
            v_pred.z *= damp;
            w_pred = w_pred * damp;
        }

        if use_world_props {
            for (prb, imp, pt) in prop_reaction_impulses {
                self.rapier.apply_wheel_impulse_to_prop(prb, imp, pt);
            }
            self.rapier
                .sync_vehicle_deformed_colliders(&self.blueprint, &self.summary, &self.flex);
            let outcome = self.rapier.step_and_couple_chassis(
                self.pos,
                self.rot,
                v_pred,
                w_pred,
                self.summary.gross_mass.max(mass),
                dt,
                self.workshop_breakable,
                self.flex.nodes.len(),
            );
            if outcome.had_contact {
                self.pos = outcome.pos;
                self.rot = outcome.rot;
                self.lin_vel = outcome.lin_vel;
                self.ang_vel = outcome.ang_vel;
                for (ni, fc) in outcome.node_crash_forces_local.into_iter().enumerate() {
                    if ni < node_ext_forces_local.len() {
                        node_ext_forces_local[ni] += fc;
                    }
                }
            } else {
                self.lin_vel = v_pred;
                self.ang_vel = w_pred;
                self.pos += self.lin_vel * dt;
                self.rot = self.rot.integrate_angular(self.ang_vel, dt);
            }
        } else {
            self.lin_vel = v_pred;
            self.ang_vel = w_pred;
            self.pos += self.lin_vel * dt;
            self.rot = self.rot.integrate_angular(self.ang_vel, dt);
        }

        let center_ground = terrain(self.pos.x, self.pos.z).height;
        if self.pos.y < center_ground + 0.18 {
            self.pos.y = center_ground + 0.18;
            if self.lin_vel.y < 0.0 {
                self.lin_vel.y = 0.0;
            }
        }

        // 8. Step Co-Rotational 3D Euler-Bernoulli / Axial Truss Frame Flex, Stress, Yield & Fracture!
        // Apparent gravity + D'Alembert inertial G-load (including sudden collision deceleration!)
        let realized_lin_acc = (self.lin_vel - pre_vel) * (1.0 / dt);
        let apparent_g_world = Vec3::new(0.0, -GRAVITY, 0.0) - realized_lin_acc;
        let apparent_g_local = self.world_to_local_vec(apparent_g_world);
        self.flex
            .step_elastic(&self.blueprint, &node_ext_forces_local, apparent_g_local, dt);

        let inst_g = ((self.lin_vel - pre_vel).length() / (dt * GRAVITY)).min(12.0);
        self.impact_g = (self.impact_g * (1.0 - 6.0 * dt).max(0.0)).max(inst_g);
        if use_world_props {
            let (roll_deg, _) = self.roll_pitch_deg();
            self.circuit.update(
                self.pos,
                self.lin_vel.length(),
                roll_deg,
                self.flex.max_stress_ratio,
                self.impact_g,
                self.hull_scrape_ticks,
                self.rapier.broken_chicane_cones,
                dt,
            );
        }
        self.tick += 1;
    }
}
