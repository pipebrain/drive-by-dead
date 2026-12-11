use crate::assembly::{analyze_blueprint, AssemblySummary};
use crate::blueprint::{Blueprint, MountKind};
use crate::math::{Mat3, Quat, Vec3};
use crate::terrain::{sample_proving_yard, SurfaceId, TerrainSample};
use serde::{Deserialize, Serialize};

pub const DEFAULT_DT: f32 = 1.0 / 120.0;
const GRAVITY: f32 = 9.81;

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct ControlInput {
    /// [0..1] Forward throttle
    pub throttle: f32,
    /// [0..1] Reverse / brake trigger
    pub brake: f32,
    /// [-1..1] Left (-1) to Right (+1) steering command
    pub steer: f32,
    /// Handbrake drift toggle
    pub handbrake: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WheelTelemetry {
    pub wheel_id: u32,
    pub hub_world: [f32; 3],
    pub compression_m: f32,
    pub steer_angle_rad: f32,
    pub spin_angle_rad: f32,
    pub rim_speed_mps: f32,
    pub normal_load_n: f32,
    pub grounded: bool,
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
    pub tick: u64,
}

pub struct SimWorld {
    pub blueprint: Blueprint,
    pub summary: AssemblySummary,
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub tick: u64,
    pub smoothed_steer: f32,
    pub impact_g: f32,
    pub active_surface: SurfaceId,
    pub wheels: Vec<WheelTelemetry>,
    pub tracks: Vec<TrackTelemetry>,
    quicksave_slot: Option<String>,
}

impl SimWorld {
    pub fn new(blueprint: Blueprint) -> Self {
        let summary = analyze_blueprint(&blueprint);
        let mut world = Self {
            blueprint,
            summary,
            pos: Vec3::ZERO,
            rot: Quat::IDENTITY,
            lin_vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
            tick: 0,
            smoothed_steer: 0.0,
            impact_g: 0.0,
            active_surface: SurfaceId::ServiceBay,
            wheels: Vec::new(),
            tracks: Vec::new(),
            quicksave_slot: None,
        };
        world.reset_on_pad(Vec3::new(0.0, 0.0, 0.0), 0.0);
        let _ = world.quicksave();
        world
    }

    pub fn rebuild_with_blueprint(&mut self, blueprint: Blueprint, keep_in_bay: bool) {
        self.summary = analyze_blueprint(&blueprint);
        self.blueprint = blueprint;
        let spawn = if keep_in_bay {
            Vec3::ZERO
        } else {
            Vec3::new(self.pos.x, 0.0, self.pos.z)
        };
        self.reset_on_pad(spawn, 0.0);
    }

    pub fn reset_on_pad(&mut self, xz_origin: Vec3, yaw_rad: f32) {
        let ground = sample_proving_yard(xz_origin.x, xz_origin.z).height;
        // Spawn settled just above static ride height so drop is clean and bounce-free
        let min_wheel_bottom = self
            .blueprint
            .wheels
            .iter()
            .filter_map(|w| {
                let np = self.blueprint.node_pos(w.node_id)?;
                Some(np.y - w.size.rest_travel_m() * 0.82 - w.size.radius_m())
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

        // Note: `self.pos` is the world position of the chassis Center of Mass!
        let rot = Quat::from_axis_angle(Vec3::UP, yaw_rad);
        let com_local = self.summary.sprung.center_of_mass;
        self.pos = Vec3::new(xz_origin.x, spawn_y, xz_origin.z) + rot.rotate_vec3(com_local);
        self.rot = rot;
        self.lin_vel = Vec3::ZERO;
        self.ang_vel = Vec3::ZERO;
        self.smoothed_steer = 0.0;
        self.impact_g = 0.0;

        self.wheels = self
            .blueprint
            .wheels
            .iter()
            .map(|w| {
                let np = self.blueprint.node_pos(w.node_id).unwrap_or(Vec3::ZERO);
                let hub_local = np - Vec3::new(0.0, w.size.rest_travel_m() * 0.75, 0.0);
                let hub_world = self.local_to_world(hub_local);
                WheelTelemetry {
                    wheel_id: w.id,
                    hub_world: hub_world.to_array(),
                    compression_m: w.size.rest_travel_m() * 0.25,
                    steer_angle_rad: 0.0,
                    spin_angle_rad: 0.0,
                    rim_speed_mps: 0.0,
                    normal_load_n: 0.0,
                    grounded: false,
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
    }

    #[inline]
    pub fn local_to_world(&self, local_pt: Vec3) -> Vec3 {
        let rel = local_pt - self.summary.sprung.center_of_mass;
        self.pos + self.rot.rotate_vec3(rel)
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

    // --- Atomic Portable Quicksave / Quickload (P06) ---

    pub fn export_quicksave_json(&self) -> Result<String, String> {
        let snap = Quicksave {
            save_version: 1,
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
            tick: self.tick,
        };
        serde_json::to_string_pretty(&snap).map_err(|e| e.to_string())
    }

    pub fn quicksave(&mut self) -> Result<String, String> {
        let json = self.export_quicksave_json()?;
        // Atomic validation before replacing stored slot
        let _verified: Quicksave = serde_json::from_str(&json).map_err(|e| e.to_string())?;
        self.quicksave_slot = Some(json.clone());
        Ok(json)
    }

    pub fn import_quicksave_json(&mut self, json: &str) -> Result<(), String> {
        let snap: Quicksave =
            serde_json::from_str(json).map_err(|e| format!("Invalid quicksave JSON: {e}"))?;
        if snap.save_version != 1 {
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
        Ok(())
    }

    pub fn quickload(&mut self) -> Result<(), String> {
        let Some(saved) = self.quicksave_slot.clone() else {
            return Err("No valid quicksave stored yet.".into());
        };
        self.import_quicksave_json(&saved)
    }

    // --- 120 Hz Arcade Vehicle Physics Step (Vehicle Fundamentals Pipeline) ---

    pub fn step(&mut self, input: ControlInput, dt: f32) {
        self.step_with_terrain(input, dt, &sample_proving_yard);
    }

    pub fn step_with_terrain<F>(&mut self, input: ControlInput, dt: f32, terrain: &F)
    where
        F: Fn(f32, f32) -> TerrainSample,
    {
        let dt = dt.clamp(1.0 / 480.0, 1.0 / 30.0);
        let mass = self.summary.sprung.total_mass.max(50.0);
        let pre_vel = self.lin_vel;

        let chassis_right = self.rot.rotate_vec3(Vec3::RIGHT);
        let chassis_up = self.rot.rotate_vec3(Vec3::UP);
        let chassis_fwd = self.rot.rotate_vec3(Vec3::FORWARD);

        // 1. Driver Intent & Arcade Steering / Counter-Steer Assist (Vehicle Fundamentals)
        let fwd_speed = self.lin_vel.dot(chassis_fwd);
        let lat_speed = self.lin_vel.dot(chassis_right);
        let planar_speed = (fwd_speed * fwd_speed + lat_speed * lat_speed).sqrt();

        // Speed-sensitive steering limit: 37 deg at low speed -> 18 deg at 24 m/s
        let speed_t = (planar_speed / 24.0).clamp(0.0, 1.0);
        let max_steer_rad = (37.0_f32.to_radians()) * (1.0 - 0.50 * speed_t);

        // Subtle arcade counter-steer assist when sliding forward > 4 m/s
        let slip_assist = if fwd_speed > 4.0 && !input.handbrake {
            let body_slip = lat_speed.atan2(fwd_speed).clamp(-0.55, 0.55);
            -body_slip * 0.28
        } else {
            0.0
        };

        let target_steer = (input.steer.clamp(-1.0, 1.0) + slip_assist).clamp(-1.0, 1.0);
        let steer_rate = 9.5;
        self.smoothed_steer += (target_steer - self.smoothed_steer) * (steer_rate * dt).min(1.0);

        // Signed command: W/RT drives forward (+1), S/LT brakes when moving forward or reverses when slow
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
        // Neutral longitudinal pivot Z among non-steered wheels (or CoM Z if all wheels steer)
        let mut unsteered_z_sum = 0.0_f32;
        let mut unsteered_cnt = 0usize;
        for w in &self.blueprint.wheels {
            let is_steered = !self.blueprint.is_wheel_in_track(w.id)
                && self.blueprint.steer_rods.iter().any(|s| s.wheel_id == w.id);
            if !is_steered {
                if let Some(np) = self.blueprint.node_pos(w.node_id) {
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

        // 3. Accumulate Forces & Torques about Chassis CoM
        let mut total_force = Vec3::new(0.0, -mass * GRAVITY, 0.0);
        // Quadratic air drag + slight arcade downforce at high speed
        total_force += -self.lin_vel * (0.42 * self.lin_vel.length() + 12.0);
        let mut total_torque = Vec3::ZERO;

        // Count active motors & chains for torque distribution
        let motor_torque_each = 3_900.0_f32;
        let has_steered_wheels = self.summary.steered_wheel_count > 0;
        let dual_tracks = self.blueprint.tracks.len() >= 2;

        // Reset per-tick track grounded counter & accumulators
        let mut track_net_long_force = vec![0.0_f32; self.tracks.len()];
        let mut track_drive_force = vec![0.0_f32; self.tracks.len()];
        let mut track_eff_mass = vec![35.0_f32; self.tracks.len()];
        for (ti, t) in self.blueprint.tracks.iter().enumerate() {
            self.tracks[ti].grounded_spans = 0;
            let mut m_eff = 24.0;
            let mut side_x = 0.0_f32;
            for &wid in &t.wheel_ids {
                if let Some(wm) = self.blueprint.wheels.iter().find(|w| w.id == wid) {
                    m_eff += 0.5 * wm.size.mass_kg();
                    if let Some(np) = self.blueprint.node_pos(wm.node_id) {
                        side_x += np.x;
                    }
                }
            }
            side_x /= t.wheel_ids.len().max(1) as f32;
            track_eff_mass[ti] = m_eff;

            // Sum motor chains connected to ANY wheel/sprocket inside this TrackLoop!
            let mut chains_on_track = 0usize;
            let mut rev_sign = 1.0_f32;
            for c in &self.blueprint.chains {
                if t.wheel_ids.contains(&c.wheel_id) {
                    chains_on_track += 1;
                    if c.reversed {
                        rev_sign = -1.0;
                    }
                }
            }
            if chains_on_track > 0 {
                // Arcade differential skid-steer on dual tracks!
                // Right turn (steer > 0) boosts left track (side_x < 0) and slows/reverses right track (side_x > 0).
                let side_sign = if side_x < -0.05 {
                    -1.0
                } else if side_x > 0.05 {
                    1.0
                } else {
                    0.0
                };
                let skid_cmd = if !has_steered_wheels && dual_tracks && self.smoothed_steer.abs() > 0.03 {
                    if drive_cmd.abs() < 0.08 {
                        // Zero-radius tank pivot in place!
                        -side_sign * self.smoothed_steer * 0.85
                    } else {
                        // Arc turn under power
                        drive_cmd * (1.0 - side_sign * self.smoothed_steer * 0.85).clamp(-0.4, 1.35)
                    }
                } else {
                    drive_cmd
                };

                let avg_r = t
                    .wheel_ids
                    .iter()
                    .filter_map(|wid| self.blueprint.wheels.iter().find(|w| w.id == *wid))
                    .map(|w| w.size.radius_m())
                    .sum::<f32>()
                    / (t.wheel_ids.len().max(1) as f32);
                // Top speed governor curve (~22 m/s arcade ceiling)
                let v_ratio = (self.tracks[ti].belt_speed_mps.abs() / 22.0).clamp(0.0, 1.15);
                let torque = (chains_on_track as f32)
                    * motor_torque_each
                    * (1.0 - 0.72 * v_ratio).max(0.08)
                    * skid_cmd
                    * rev_sign;
                track_drive_force[ti] = torque / avg_r.max(0.2);
            }
        }

        // 4. Evaluate every Wheel with a 3-Ray 2D Rolling-Plane Polygon Fan
        let mut grounded_wheel_hubs: Vec<(u32, Vec3, f32, Option<usize>)> =
            Vec::with_capacity(self.blueprint.wheels.len());

        for (wi, wm) in self.blueprint.wheels.iter().enumerate() {
            let Some(node_local) = self.blueprint.node_pos(wm.node_id) else {
                continue;
            };
            let track_idx = self
                .blueprint
                .tracks
                .iter()
                .position(|t| t.wheel_ids.contains(&wm.id));

            // Compute wheel steering angle (locked 0 inside a TrackLoop!)
            let steer_angle = if track_idx.is_none() {
                if let Some(rod) = self.blueprint.steer_rods.iter().find(|s| s.wheel_id == wm.id) {
                    let sign = if rod.inverted { -1.0 } else { 1.0 };
                    let dz = pivot_z - node_local.z; // >0 for front wheels (-Z), <0 for rear wheels (+Z)
                    if let Some(r_turn) = turn_radius {
                        let denom = r_turn - node_local.x;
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

            let q_steer = Quat::from_axis_angle(Vec3::UP, -steer_angle);
            let wheel_fwd = self.rot.rotate_vec3(q_steer.rotate_vec3(Vec3::FORWARD));
            let wheel_right = self.rot.rotate_vec3(q_steer.rotate_vec3(Vec3::RIGHT));

            let anchor_world = self.local_to_world(node_local);
            let rest_len = wm.size.rest_travel_m();
            let radius = wm.size.radius_m();

            // 3-ray 2D rolling-plane chord sweep (-24 deg, 0 deg, +24 deg on the 16-gon rim)
            const FAN_ANGLES: [f32; 3] = [-0.42, 0.0, 0.42];
            let mut best_comp = -1.0_f32;
            let mut best_sample = TerrainSample {
                height: 0.0,
                normal: Vec3::UP,
                surface: SurfaceId::ServiceBay,
            };
            let mut best_contact_pt = anchor_world - chassis_up * (rest_len + radius);

            for &ang in &FAN_ANGLES {
                // Rim offset from hub in wheel 2D plane: sin(ang)*wheel_fwd - cos(ang)*chassis_up
                let rim_offset = wheel_fwd * (radius * ang.sin()) - chassis_up * (radius * ang.cos());
                let query_pt = anchor_world - chassis_up * rest_len + rim_offset;
                let samp = terrain(query_pt.x, query_pt.z);
                // Project vertical ground delta onto suspension up axis
                let up_cos = chassis_up.y.max(0.25);
                let comp = (samp.height - query_pt.y) / up_cos;
                if comp > best_comp {
                    best_comp = comp;
                    best_sample = samp;
                    best_contact_pt = Vec3::new(query_pt.x, samp.height, query_pt.z);
                }
            }

            if best_comp > 0.0 && chassis_up.dot(best_sample.normal) > 0.15 {
                let clamped_comp = best_comp.clamp(0.0, rest_len * 1.15);
                let prev_comp = self.wheels[wi].compression_m;
                let comp_vel = ((clamped_comp - prev_comp) / dt).clamp(-6.0, 6.0);
                self.wheels[wi].compression_m = clamped_comp;
                self.wheels[wi].grounded = true;
                self.wheels[wi].surface = best_sample.surface;
                self.active_surface = best_sample.surface;

                // Progressive spring + bump stop when near bottom-out
                let bottom_ratio = (clamped_comp / rest_len).clamp(0.0, 1.25);
                let bump_stop = if bottom_ratio > 0.85 {
                    (bottom_ratio - 0.85) * wm.size.spring_k() * 3.0
                } else {
                    0.0
                };
                let normal_n =
                    (wm.size.spring_k() * clamped_comp + bump_stop + wm.size.damper_c() * comp_vel)
                        .clamp(0.0, mass * GRAVITY * 4.5);
                self.wheels[wi].normal_load_n = normal_n;

                let hub_world = anchor_world - chassis_up * (rest_len - clamped_comp);
                self.wheels[wi].hub_world = hub_world.to_array();
                grounded_wheel_hubs.push((wm.id, hub_world, radius, track_idx));

                // Suspension normal force pushed along terrain normal
                let f_susp = best_sample.normal * normal_n;

                // Contact patch velocity projected onto ground tangent plane
                let v_contact = self.world_vel_at(best_contact_pt);
                let t_fwd = (wheel_fwd - best_sample.normal * wheel_fwd.dot(best_sample.normal))
                    .normalize_or_zero();
                let t_right = (wheel_right
                    - best_sample.normal * wheel_right.dot(best_sample.normal))
                .normalize_or_zero();
                let v_long = v_contact.dot(t_fwd);
                let v_lat = v_contact.dot(t_right);

                // Determine wheel/belt rim speed & update independent wheels
                let rim_v = if let Some(ti) = track_idx {
                    self.tracks[ti].grounded_spans += 1;
                    self.tracks[ti].belt_speed_mps
                } else {
                    // Standalone wheel (`n = 1` degenerate case!)
                    let chains_here: Vec<_> = self
                        .blueprint
                        .chains
                        .iter()
                        .filter(|c| c.wheel_id == wm.id)
                        .collect();
                    let i_wheel = (0.5 * wm.size.mass_kg()).max(8.0); // I / r^2 effective linear rim mass
                    let mut wheel_v = self.wheels[wi].rim_speed_mps;

                    if !chains_here.is_empty() {
                        let rev = if chains_here.iter().any(|c| c.reversed) {
                            -1.0
                        } else {
                            1.0
                        };
                        // Arcade differential help for unsteered wheeled crawlers too
                        let skid_factor = if !has_steered_wheels && node_local.x.abs() > 0.1 {
                            1.0 - node_local.x.signum() * self.smoothed_steer * 0.55
                        } else {
                            1.0
                        };
                        let v_ratio = (wheel_v.abs() / 25.0).clamp(0.0, 1.15);
                        let drive_f = (chains_here.len() as f32)
                            * (motor_torque_each / radius)
                            * (1.0 - 0.68 * v_ratio).max(0.10)
                            * drive_cmd
                            * skid_factor
                            * rev;
                        wheel_v += (drive_f / i_wheel) * dt;
                    }
                    let hb = if input.handbrake && node_local.z > pivot_z - 0.1 {
                        1.0_f32
                    } else {
                        0.0
                    };
                    let brake_level = service_brake.max(hb);
                    if brake_level > 0.01 {
                        let brake_force_cap = 3_200.0_f32;
                        let dv = (brake_level * (brake_force_cap / i_wheel) * dt).min(wheel_v.abs());
                        wheel_v -= wheel_v.signum() * dv;
                    }
                    self.wheels[wi].rim_speed_mps = wheel_v;
                    wheel_v
                };

                // Low-speed regularized slip + 2D Friction Circle (Vehicle Fundamentals)
                let mu = best_sample.surface.grip_mu();
                let max_grip = mu * normal_n;

                let slip_v_long = rim_v - v_long;
                let long_stiff = normal_n * 0.55;
                let mut f_long = (slip_v_long * long_stiff).clamp(-max_grip * 1.15, max_grip * 1.15);

                // Rolling resistance
                let rr = best_sample.surface.rolling_resistance() * normal_n;
                if v_long.abs() > 0.08 {
                    f_long -= v_long.signum() * rr;
                }

                // Lateral cornering force (softened on handbrake rear slide for juicy arcade drifts!)
                let hb_lat_scale = if input.handbrake && node_local.z > pivot_z - 0.1 {
                    0.42
                } else if track_idx.is_some() {
                    // Tracks allow smoother lateral scrub when actively skid-steering
                    if !has_steered_wheels && self.smoothed_steer.abs() > 0.08 {
                        0.58
                    } else {
                        0.92
                    }
                } else {
                    1.0
                };
                let lat_stiff = normal_n * 0.85 * hb_lat_scale;
                let mut f_lat = (-v_lat * lat_stiff).clamp(-max_grip, max_grip);

                // Clamp inside 2D friction circle: sqrt(f_long^2 + f_lat^2) <= max_grip
                let mag = (f_long * f_long + f_lat * f_lat).sqrt();
                if mag > max_grip && mag > 1e-4 {
                    let s = max_grip / mag;
                    f_long *= s;
                    f_lat *= s;
                }

                // Feed longitudinal ground reaction back into wheel/belt velocity!
                if let Some(ti) = track_idx {
                    track_net_long_force[ti] += f_long;
                } else {
                    let i_wheel = (0.5 * wm.size.mass_kg()).max(8.0);
                    let hb = if input.handbrake && node_local.z > pivot_z - 0.1 {
                        1.0_f32
                    } else {
                        0.0
                    };
                    let brake_level = service_brake.max(hb);
                    self.wheels[wi].rim_speed_mps -= (f_long / i_wheel) * dt;
                    if brake_level > 0.01 {
                        let brake_force_cap = 3_200.0_f32;
                        let dv = (brake_level * (brake_force_cap / i_wheel) * dt)
                            .min(self.wheels[wi].rim_speed_mps.abs());
                        self.wheels[wi].rim_speed_mps -=
                            self.wheels[wi].rim_speed_mps.signum() * dv;
                    } else if drive_cmd.abs() < 0.03 {
                        self.wheels[wi].rim_speed_mps +=
                            (v_long - self.wheels[wi].rim_speed_mps) * (14.0 * dt).min(1.0);
                    }
                    self.wheels[wi].spin_angle_rad += (self.wheels[wi].rim_speed_mps / radius) * dt;
                }

                let f_contact = f_susp + t_fwd * f_long + t_right * f_lat;
                // Apply lateral/longitudinal force slightly toward CoM height (arcade anti-jacking stabilization,
                // while keeping real CoM lever arm so tall stilt rigs still genuinely lean & tip!)
                let raw_arm = best_contact_pt - self.pos;
                let force_pt = self.pos + Vec3::new(raw_arm.x, raw_arm.y * 0.78, raw_arm.z);
                total_force += f_contact;
                total_torque += (force_pt - self.pos).cross(f_contact);
            } else {
                // Airborne wheel extends smoothly to rest stop
                self.wheels[wi].compression_m *= (1.0 - 12.0 * dt).max(0.0);
                self.wheels[wi].normal_load_n = 0.0;
                self.wheels[wi].grounded = false;
                let hub_world = anchor_world - chassis_up * rest_len;
                self.wheels[wi].hub_world = hub_world.to_array();
                grounded_wheel_hubs.push((wm.id, hub_world, radius, track_idx));

                if track_idx.is_none() {
                    let chains_here = self
                        .blueprint
                        .chains
                        .iter()
                        .filter(|c| c.wheel_id == wm.id)
                        .count();
                    if chains_here > 0 && drive_cmd.abs() > 0.05 {
                        self.wheels[wi].rim_speed_mps =
                            (self.wheels[wi].rim_speed_mps + drive_cmd * 18.0 * dt).clamp(-22.0, 26.0);
                    } else {
                        self.wheels[wi].rim_speed_mps *= (1.0 - 1.5 * dt).max(0.0);
                    }
                    self.wheels[wi].spin_angle_rad += (self.wheels[wi].rim_speed_mps / radius) * dt;
                }
            }
        }

        // 5. Track Belt Span Bridge Contacts & Belt Momentum Integration (`n >= 2`)
        for (ti, t) in self.blueprint.tracks.iter().enumerate() {
            // Evaluate 2 bridge rays along the bottom tangent between each adjacent pair of wrapped rollers
            for pair in t.wheel_ids.windows(2) {
                let (id_a, id_b) = (pair[0], pair[1]);
                let Some(&(_, hub_a, r_a, _)) =
                    grounded_wheel_hubs.iter().find(|x| x.0 == id_a)
                else {
                    continue;
                };
                let Some(&(_, hub_b, r_b, _)) =
                    grounded_wheel_hubs.iter().find(|x| x.0 == id_b)
                else {
                    continue;
                };
                let bottom_a = hub_a - chassis_up * r_a;
                let bottom_b = hub_b - chassis_up * r_b;

                for &u in &[0.35_f32, 0.65_f32] {
                    let span_pt = bottom_a * (1.0 - u) + bottom_b * u;
                    let samp = terrain(span_pt.x, span_pt.z);
                    let pen = samp.height - span_pt.y;
                    if pen > 0.0 && pen < 0.65 && chassis_up.dot(samp.normal) > 0.2 {
                        self.tracks[ti].grounded_spans += 1;
                        let v_pt = self.world_vel_at(span_pt);
                        let n_vel = v_pt.dot(samp.normal);
                        // Belt-tension support force bridges ruts & curb steps!
                        let span_n = (18_000.0 * pen - 2_200.0 * n_vel).clamp(0.0, mass * GRAVITY * 1.5);
                        if span_n > 1.0 {
                            let t_fwd = (chassis_fwd
                                - samp.normal * chassis_fwd.dot(samp.normal))
                            .normalize_or_zero();
                            let t_right = (chassis_right
                                - samp.normal * chassis_right.dot(samp.normal))
                            .normalize_or_zero();
                            let v_long = v_pt.dot(t_fwd);
                            let v_lat = v_pt.dot(t_right);
                            let mu = (samp.surface.grip_mu() * 1.08).min(1.15);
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
                        }
                    }
                }
            }

            // Integrate unified scalar belt equation: m_eff * dv_belt/dt = F_drive - F_brake - sum(F_x)
            let m_eff = track_eff_mass[ti].max(20.0);
            let mut v_belt = self.tracks[ti].belt_speed_mps;
            v_belt += ((track_drive_force[ti] - track_net_long_force[ti]) / m_eff) * dt;

            let brake_lvl = if input.handbrake {
                1.0
            } else {
                service_brake
            };
            if brake_lvl > 0.01 {
                let dv = (brake_lvl * (5_600.0 / m_eff) * dt).min(v_belt.abs());
                v_belt -= v_belt.signum() * dv;
            } else if track_drive_force[ti].abs() < 1.0 && self.tracks[ti].grounded_spans == 0 {
                v_belt *= (1.0 - 2.0 * dt).max(0.0);
            }
            v_belt = v_belt.clamp(-20.0, 24.0);
            self.tracks[ti].belt_speed_mps = v_belt;
            self.tracks[ti].belt_offset_m += v_belt * dt;

            // Sync all wrapped wheels' visual spin angles to `v_belt / r_i`!
            for &wid in &t.wheel_ids {
                if let Some((wi, wm)) = self
                    .blueprint
                    .wheels
                    .iter()
                    .enumerate()
                    .find(|(_, w)| w.id == wid)
                {
                    let r = wm.size.radius_m();
                    self.wheels[wi].rim_speed_mps = v_belt;
                    self.wheels[wi].spin_angle_rad += (v_belt / r) * dt;
                }
            }
        }

        // 6. Chassis Frame & Biostasis Cab Rollover Hull Bumpers
        let mut hull_points_local: Vec<Vec3> = self
            .blueprint
            .nodes
            .iter()
            .map(|n| n.vec() - Vec3::new(0.0, 0.07, 0.0))
            .collect();
        // Add top & bottom corners of the movable Biostasis Cab so roof landings collide cleanly
        let cab_c = self.blueprint.cab_center_local();
        let cab_half = MountKind::Cab.dimensions_m() * 0.5;
        for sx in [-1.0_f32, 1.0] {
            for sy in [-1.0_f32, 1.0] {
                for sz in [-1.0_f32, 1.0] {
                    hull_points_local.push(
                        cab_c + Vec3::new(cab_half.x * sx, cab_half.y * sy, cab_half.z * sz),
                    );
                }
            }
        }

        for lp in hull_points_local {
            let wp = self.local_to_world(lp);
            let samp = terrain(wp.x, wp.z);
            let pen = samp.height - wp.y;
            if pen > 0.0 {
                let v_pt = self.world_vel_at(wp);
                let vn = v_pt.dot(samp.normal);
                let fn_mag = (48_000.0 * pen - 5_200.0 * vn).clamp(0.0, mass * GRAVITY * 6.0);
                if fn_mag > 0.0 {
                    let v_tan = v_pt - samp.normal * vn;
                    let f_fric = -v_tan * (fn_mag * 0.55).min(3_500.0);
                    let f_hull = samp.normal * fn_mag + f_fric;
                    total_force += f_hull;
                    total_torque += (wp - self.pos).cross(f_hull);
                }
            }
        }

        // 7. Semi-Implicit Euler 6-DOF Rigid-Body Integration
        let lin_acc = total_force * (1.0 / mass);
        self.lin_vel += lin_acc * dt;

        // World-space inertia tensor I_world = R * I_body * R^T
        let r_mat = Mat3::from_quat(self.rot);
        let i_world = r_mat
            .mul_mat(self.summary.sprung.inertia_com)
            .mul_mat(r_mat.transpose());
        let inv_i_world = i_world.inverse_or_diag();
        let gyro = self.ang_vel.cross(i_world.mul_vec(self.ang_vel));
        let ang_acc = inv_i_world.mul_vec(total_torque - gyro);
        self.ang_vel += ang_acc * dt;
        // Mild angular damping prevents unbounded high-frequency spin spikes (P04)
        self.ang_vel = self.ang_vel * (1.0 - 0.35 * dt).max(0.0);

        // Zero-jitter parked rest clamp when stationary with zero drive input (P04)
        let any_grounded = self.wheels.iter().any(|w| w.grounded);
        if any_grounded
            && drive_cmd.abs() < 0.01
            && self.lin_vel.length() < 0.16
            && self.ang_vel.length() < 0.16
        {
            let damp = (1.0 - 14.0 * dt).max(0.0);
            self.lin_vel.x *= damp;
            self.lin_vel.z *= damp;
            self.ang_vel = self.ang_vel * damp;
        }

        self.pos += self.lin_vel * dt;
        self.rot = self.rot.integrate_angular(self.ang_vel, dt);

        // Hard floor safety net against catastrophic numeric tunneling
        let center_ground = terrain(self.pos.x, self.pos.z).height;
        if self.pos.y < center_ground + 0.18 {
            self.pos.y = center_ground + 0.18;
            if self.lin_vel.y < 0.0 {
                self.lin_vel.y = 0.0;
            }
        }

        // Smooth G-shock envelope for the in-cab Biostasis Tank telemetry!
        let inst_g = ((self.lin_vel - pre_vel).length() / (dt * GRAVITY)).min(12.0);
        self.impact_g = (self.impact_g * (1.0 - 6.0 * dt).max(0.0)).max(inst_g);

        self.tick += 1;
    }
}
