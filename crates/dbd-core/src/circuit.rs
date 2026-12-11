use crate::blueprint::Blueprint;
use crate::math::Vec3;
use crate::sim::{ControlInput, SimWorld, DEFAULT_DT};
use crate::terrain::sample_proving_yard;
use serde::{Deserialize, Serialize};

pub const CIRCUIT_START_POS: Vec3 = Vec3::new(30.0, 0.0, 8.0);
pub const CIRCUIT_START_YAW: f32 = 0.0;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitGateVisual {
    pub station_num: u32,
    pub label: &'static str,
    pub center: [f32; 3],
    pub half_width: f32,
    pub yaw_rad: f32,
}

/// 3D Checkpoint Gantries rendered along the 276m 6-Station Proving Circuit.
pub fn circuit_gate_visuals() -> Vec<CircuitGateVisual> {
    let gate = |station_num: u32, label: &'static str, x: f32, z: f32, half_width: f32, yaw_rad: f32| {
        let y = sample_proving_yard(x, z).height;
        CircuitGateVisual {
            station_num,
            label,
            center: [x, y, z],
            half_width,
            yaw_rad,
        }
    };
    vec![
        gate(0, "START · PROVING CIRCUIT", 30.0, 3.0, 5.5, 0.0),
        gate(1, "S1 · TWIST MOGULS", 30.0, -22.0, 5.5, 0.0),
        gate(2, "S2 · SPLIT-MU HILL & LEDGE", 30.0, -56.0, 5.5, 0.0),
        gate(3, "S3 · JUMP & SMASH GATE", 30.0, -85.0, 5.5, 0.0),
        gate(4, "S4 · 180° CAROUSEL", -30.0, -86.0, 5.8, std::f32::consts::PI),
        gate(5, "S5 · MOOSE CHICANE", -30.0, -53.0, 5.5, std::f32::consts::PI),
        gate(6, "FINISH · BRAKE BOX", -30.0, -5.0, 5.5, std::f32::consts::PI),
    ]
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitProgress {
    pub active: bool,
    pub completed: bool,
    pub failed_reason: Option<String>,
    pub stations_cleared: usize,
    pub current_station_label: &'static str,
    pub station_splits_sec: [f32; 6],
    pub elapsed_sec: f32,
    pub peak_speed_kmh: f32,
    pub peak_stress_pct: f32,
    pub peak_roll_deg: f32,
    pub peak_impact_g: f32,
    pub belly_scrape_ticks: u32,
    pub chicane_cones_hit: usize,
}

impl Default for CircuitProgress {
    fn default() -> Self {
        Self {
            active: false,
            completed: false,
            failed_reason: None,
            stations_cleared: 0,
            current_station_label: "FREE ROAM",
            station_splits_sec: [0.0; 6],
            elapsed_sec: 0.0,
            peak_speed_kmh: 0.0,
            peak_stress_pct: 0.0,
            peak_roll_deg: 0.0,
            peak_impact_g: 0.0,
            belly_scrape_ticks: 0,
            chicane_cones_hit: 0,
        }
    }
}

impl CircuitProgress {
    pub fn start_fresh() -> Self {
        Self {
            active: true,
            current_station_label: "S1 · FRAME-TWIST MOGULS",
            ..Self::default()
        }
    }

    pub fn update(&mut self, pos: Vec3, speed_mps: f32, roll_deg: f32, stress_ratio: f32, impact_g: f32, scrape_ticks: u32, cones_hit: usize, dt: f32) {
        // Auto-activate if a free-roaming driver crosses the Start Gate at (30, _, 3) heading North!
        if !self.active && !self.completed && (pos.x - 30.0).abs() < 6.2 && (0.5..=5.0).contains(&pos.z) {
            *self = Self::start_fresh();
        }
        if !self.active || self.completed || self.failed_reason.is_some() {
            return;
        }

        self.elapsed_sec += dt;
        self.peak_speed_kmh = self.peak_speed_kmh.max(speed_mps * 3.6);
        self.peak_stress_pct = self.peak_stress_pct.max(stress_ratio * 100.0);
        self.peak_roll_deg = self.peak_roll_deg.max(roll_deg.abs());
        self.peak_impact_g = self.peak_impact_g.max(impact_g);
        self.belly_scrape_ticks = scrape_ticks;
        self.chicane_cones_hit = cones_hit;

        match self.stations_cleared {
            0 => {
                // Exit Station 1 Twist Moguls (East leg z <= -22)
                if (pos.x - 30.0).abs() < 8.5 && pos.z <= -22.0 {
                    self.station_splits_sec[0] = self.elapsed_sec;
                    self.stations_cleared = 1;
                    self.current_station_label = "S2 · SPLIT-MU HILL & LEDGE";
                }
            }
            1 => {
                // Exit Station 2 Split-Mu Hill + 0.27m Rock Step Ledge (East leg z <= -56)
                if (pos.x - 30.0).abs() < 8.5 && pos.z <= -56.0 {
                    self.station_splits_sec[1] = self.elapsed_sec;
                    self.stations_cleared = 2;
                    self.current_station_label = "S3 · TABLETOP JUMP & SMASH GATE";
                }
            }
            2 => {
                // Exit Station 3 Tabletop Jump & Frangible Smash Gate (East leg z <= -85)
                if (pos.x - 30.0).abs() < 9.0 && pos.z <= -85.0 {
                    self.station_splits_sec[2] = self.elapsed_sec;
                    self.stations_cleared = 3;
                    self.current_station_label = "S4 · 180° NORTH CAROUSEL";
                }
            }
            3 => {
                // Exit Station 4 180-deg Banked North Carousel onto West Return Leg (x ~ -30, z >= -86)
                if (pos.x - (-30.0)).abs() < 9.5 && pos.z >= -86.0 && pos.z <= -76.0 {
                    self.station_splits_sec[3] = self.elapsed_sec;
                    self.stations_cleared = 4;
                    self.current_station_label = "S5 · ISO MOOSE-TEST CHICANE";
                }
            }
            4 => {
                // Exit Station 5 ISO Moose-Test Chicane (West leg z >= -53)
                if (pos.x - (-30.0)).abs() < 9.0 && pos.z >= -53.0 {
                    self.station_splits_sec[4] = self.elapsed_sec;
                    self.stations_cleared = 5;
                    self.current_station_label = "S6 · 17° WALL & FINISH BRAKE BOX";
                }
            }
            5 => {
                // Station 6 Finish Brake Box: cross z >= -7.5 on West Leg and come to a controlled stop (<= 0.8 m/s)!
                if (pos.x - (-30.0)).abs() < 9.5 && pos.z >= -7.5 && speed_mps <= 0.85 {
                    self.station_splits_sec[5] = self.elapsed_sec;
                    self.stations_cleared = 6;
                    self.completed = true;
                    self.active = false;
                    self.current_station_label = "CIRCUIT COMPLETE!";
                }
            }
            _ => {}
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CircuitReport {
    pub slug: String,
    pub name: String,
    pub category: String,
    pub gross_mass_kg: f32,
    pub clearance_m: f32,
    pub completed: bool,
    pub stations_cleared: usize,
    pub total_time_sec: f32,
    pub station_splits_sec: [f32; 6],
    pub peak_speed_kmh: f32,
    pub peak_stress_pct: f32,
    pub peak_roll_deg: f32,
    pub peak_impact_g: f32,
    pub belly_scrape_ticks: u32,
    pub chicane_cones_hit: usize,
    pub broken_struts: usize,
    pub permanently_bent: bool,
    pub outcome_verdict: String,
}

struct Waypoint {
    x: f32,
    z: f32,
    target_speed_mps: f32,
    lookahead_m: f32,
}

fn circuit_waypoints() -> Vec<Waypoint> {
    let mut wps = vec![
        // Start & Station 1: Frame-Twist Moguls
        Waypoint { x: 30.0, z: 3.0, target_speed_mps: 9.5, lookahead_m: 6.5 },
        Waypoint { x: 30.0, z: -8.0, target_speed_mps: 9.5, lookahead_m: 6.5 },
        Waypoint { x: 30.0, z: -22.0, target_speed_mps: 10.0, lookahead_m: 6.5 },
        // Station 2: 13-deg Split-Mu Hill + 0.27m Rock Step Ledge (realistic trail-climb speed over rock ledge)
        Waypoint { x: 30.0, z: -34.0, target_speed_mps: 9.5, lookahead_m: 6.5 },
        Waypoint { x: 30.0, z: -44.0, target_speed_mps: 7.5, lookahead_m: 6.5 },
        Waypoint { x: 30.0, z: -56.0, target_speed_mps: 11.5, lookahead_m: 7.0 },
        // Station 3: Tabletop Jump & Frangible Smash Gate
        Waypoint { x: 30.0, z: -68.0, target_speed_mps: 12.2, lookahead_m: 7.5 },
        Waypoint { x: 30.0, z: -79.0, target_speed_mps: 10.8, lookahead_m: 7.0 },
        Waypoint { x: 30.0, z: -87.5, target_speed_mps: 9.2, lookahead_m: 7.0 },
    ];

    // Station 4: 180-deg North Banked Carousel (center (0, -88), radius 30m)
    for step in 1..=9 {
        let theta = (step as f32 / 10.0) * std::f32::consts::PI;
        let x = 30.0 * theta.cos();
        let z = -88.0 - 30.0 * theta.sin();
        wps.push(Waypoint {
            x,
            z,
            target_speed_mps: 9.8,
            lookahead_m: 7.2,
        });
    }

    // Station 5: ISO Moose-Test Double-Lane-Change Chicane (West Return Leg, driving +Z)
    wps.extend([
        Waypoint { x: -30.0, z: -84.5, target_speed_mps: 9.8, lookahead_m: 6.0 },
        Waypoint { x: -30.0, z: -79.5, target_speed_mps: 9.5, lookahead_m: 5.5 },
        Waypoint { x: -33.2, z: -71.5, target_speed_mps: 9.2, lookahead_m: 5.2 },
        Waypoint { x: -33.2, z: -65.5, target_speed_mps: 9.2, lookahead_m: 5.2 },
        Waypoint { x: -30.0, z: -58.0, target_speed_mps: 9.5, lookahead_m: 5.8 },
        Waypoint { x: -30.0, z: -52.5, target_speed_mps: 9.2, lookahead_m: 6.0 },
        // Station 6: 17-deg Camber Wall (controlled side-hill traverse)
        Waypoint { x: -30.6, z: -42.0, target_speed_mps: 8.6, lookahead_m: 5.8 },
        Waypoint { x: -30.6, z: -31.0, target_speed_mps: 8.6, lookahead_m: 5.8 },
        Waypoint { x: -30.2, z: -20.0, target_speed_mps: 8.2, lookahead_m: 6.0 },
        // Finish Emergency Brake Box
        Waypoint { x: -30.0, z: -8.0, target_speed_mps: 5.5, lookahead_m: 5.5 },
        Waypoint { x: -30.0, z: 2.0, target_speed_mps: 0.0, lookahead_m: 5.0 },
    ]);
    wps
}

/// Closed-loop Pure-Pursuit proving-ground driver using standard throttle/brake/steer pedal inputs.
pub fn compute_circuit_autopilot_input(world: &SimWorld) -> ControlInput {
    if world.circuit.completed || world.circuit.failed_reason.is_some() {
        return ControlInput {
            throttle: 0.0,
            brake: 1.0,
            steer: 0.0,
            handbrake: false,
        };
    }

    // Full emergency stop once inside the Finish Brake Box (z >= -6.0, inside the z >= -7.5 finish zone!)
    if world.circuit.stations_cleared >= 5 && world.pos.x < -18.0 && world.pos.z >= -6.0 {
        return ControlInput {
            throttle: 0.0,
            brake: 1.0,
            steer: 0.0,
            handbrake: false,
        };
    }

    let wps = circuit_waypoints();
    // Restrict search window by `stations_cleared` so outbound/inbound legs never cross-match
    let min_idx = match world.circuit.stations_cleared {
        0 => 0,
        1 => 2,
        2 => 5,
        3 => 8,
        4 => 17,
        _ => 23,
    };
    let max_idx = match world.circuit.stations_cleared {
        0 => 4,
        1 => 7,
        2 => 10,
        3 => 20,
        4 => 25,
        _ => wps.len() - 1,
    }
    .min(wps.len() - 1);

    let mut closest_i = min_idx;
    let mut best_d2 = f32::INFINITY;
    for (i, wp) in wps.iter().enumerate().take(max_idx + 1).skip(min_idx) {
        let dx = wp.x - world.pos.x;
        let dz = wp.z - world.pos.z;
        let d2 = dx * dx + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            closest_i = i;
        }
    }

    let lookahead = wps[closest_i].lookahead_m;
    let mut target_i = closest_i;
    let mut acc_dist = 0.0_f32;
    while target_i + 1 < wps.len() && acc_dist < lookahead {
        let a = &wps[target_i];
        let b = &wps[target_i + 1];
        acc_dist += ((b.x - a.x).powi(2) + (b.z - a.z).powi(2)).sqrt();
        target_i += 1;
    }

    let tgt = &wps[target_i];
    let target_world = Vec3::new(tgt.x, world.pos.y, tgt.z);
    let delta_local = world.world_to_local_vec(target_world - world.pos);
    // Vehicle forward is -Z, right is +X
    let heading_err = delta_local.x.atan2(-delta_local.z);
    let dual_tracked = world.blueprint.tracks.len() >= 2 && world.summary.steered_wheel_count == 0;
    let steer_gain = if dual_tracked { 1.55 } else { 2.05 };
    let steer = (heading_err * steer_gain).clamp(-1.0, 1.0);

    let fwd_v = world.forward_speed_mps();
    let (roll_deg, pitch_deg) = world.roll_pitch_deg();

    // Real proving-ground driver scales cornering & jump speed to the vehicle's stability & wheelbase
    // (heavy 6x6 / top-heavy stilt rigs brake earlier for corners than low-slung coupes or Baja buggies!)
    let stability_scale = (world.summary.static_tip_angle_deg / 36.0).clamp(0.62, 1.06);
    let corner_trim = if dual_tracked {
        0.90
    } else {
        (1.0 - 0.34 * steer.abs()) * stability_scale
    };
    let desired_v = if tgt.target_speed_mps > 0.1 {
        (tgt.target_speed_mps * corner_trim).max(5.5)
    } else {
        0.0
    };

    let (mut throttle, brake) = if desired_v <= 0.1 {
        (0.0, 1.0)
    } else if fwd_v < desired_v - 0.4 {
        (1.0, 0.0)
    } else if fwd_v > desired_v + 1.8 {
        (0.0, ((fwd_v - desired_v) * 0.32).clamp(0.1, 0.85))
    } else {
        (((desired_v - fwd_v + 0.8) * 0.65).clamp(0.15, 1.0), 0.0)
    };

    // Anti-wheelie (nose-up pitch < -12 deg!) & anti-rollover throttle feathering
    if pitch_deg < -12.0 {
        throttle *= ((24.0 + pitch_deg) / 12.0).clamp(0.0, 1.0);
    }
    if roll_deg.abs() > 24.0 {
        throttle *= ((38.0 - roll_deg.abs()) / 14.0).clamp(0.05, 1.0);
    }

    ControlInput {
        throttle,
        brake,
        steer,
        handbrake: false,
    }
}

/// Run a single vehicle blueprint headlessly through the standardized 276m 6-station obstacle stress-test circuit!
pub fn run_standardized_circuit_benchmark(
    slug: &str,
    category: &str,
    blueprint: Blueprint,
) -> CircuitReport {
    let mut world = SimWorld::new(blueprint);
    world.start_proving_circuit();
    // Settle suspension on the Start Pad for 0.3s before clock starts
    world.circuit.active = false;
    for _ in 0..36 {
        world.step(ControlInput::default(), DEFAULT_DT);
    }
    world.hull_scrape_ticks = 0;
    world.circuit = CircuitProgress::start_fresh();

    const MAX_TICKS: u32 = 4_800; // 40.0 seconds simulated budget
    let mut rolled_ticks = 0u32;
    let mut stalled_ticks = 0u32;

    for _ in 0..MAX_TICKS {
        let cmd = compute_circuit_autopilot_input(&world);
        world.step(cmd, DEFAULT_DT);

        if world.circuit.completed {
            break;
        }

        if world.is_rolled_over() {
            rolled_ticks += 1;
            if rolled_ticks > 72 {
                world.circuit.failed_reason = Some(format!(
                    "ROLLED OVER AT {}",
                    world.circuit.current_station_label
                ));
                world.circuit.active = false;
                break;
            }
        } else {
            rolled_ticks = 0;
        }

        if cmd.throttle > 0.7 && world.lin_vel.length() < 0.22 {
            stalled_ticks += 1;
            if stalled_ticks > 180 {
                let reason = if world.flex.broken_count > 0 && world.wheels.iter().filter(|w| !w.detached).count() < 2 {
                    format!("CHASSIS SNAPPED AT {}", world.circuit.current_station_label)
                } else {
                    format!("STALLED / HIGH-CENTERED AT {}", world.circuit.current_station_label)
                };
                world.circuit.failed_reason = Some(reason);
                world.circuit.active = false;
                break;
            }
        } else {
            stalled_ticks = 0;
        }

        // Detect unsteered vehicles running completely off the proving arena rim
        if world.pos.x.abs() > 51.0 || world.pos.z < -118.0 || world.pos.z > 20.0 {
            world.circuit.failed_reason = Some(format!(
                "RAN OFF COURSE AT {}",
                world.circuit.current_station_label
            ));
            world.circuit.active = false;
            break;
        }
    }

    if !world.circuit.completed && world.circuit.failed_reason.is_none() {
        world.circuit.failed_reason = Some(format!(
            "TIMED OUT AT {} ({}/6)",
            world.circuit.current_station_label, world.circuit.stations_cleared
        ));
        world.circuit.active = false;
    }

    let c = &world.circuit;
    let verdict = if let Some(ref fail) = c.failed_reason {
        fail.clone()
    } else if world.flex.broken_count > 0 {
        format!(
            "FINISHED DAMAGED ({:.1}s · {} broken weld)",
            c.elapsed_sec, world.flex.broken_count
        )
    } else if world.flex.permanently_bent {
        format!("FINISHED BENT ({:.1}s · plastic yield)", c.elapsed_sec)
    } else if c.belly_scrape_ticks > 8 || c.chicane_cones_hit > 0 {
        format!(
            "PASSED ({:.1}s · {} scrapes, {} cones)",
            c.elapsed_sec, c.belly_scrape_ticks, c.chicane_cones_hit
        )
    } else {
        format!("CLEAN PASS ({:.1}s · 6/6 stations)", c.elapsed_sec)
    };

    CircuitReport {
        slug: slug.into(),
        name: world.blueprint.name.clone(),
        category: category.into(),
        gross_mass_kg: world.summary.gross_mass,
        clearance_m: world.summary.clearance_m,
        completed: c.completed,
        stations_cleared: c.stations_cleared,
        total_time_sec: c.elapsed_sec,
        station_splits_sec: c.station_splits_sec,
        peak_speed_kmh: c.peak_speed_kmh,
        peak_stress_pct: c.peak_stress_pct,
        peak_roll_deg: c.peak_roll_deg,
        peak_impact_g: c.peak_impact_g,
        belly_scrape_ticks: c.belly_scrape_ticks,
        chicane_cones_hit: c.chicane_cones_hit,
        broken_struts: world.flex.broken_count,
        permanently_bent: world.flex.permanently_bent,
        outcome_verdict: verdict,
    }
}

/// Benchmark the entire 5-vehicle Real-World Reference Fleet (+ optionally all 6 Contraptions).
pub fn benchmark_fleet(include_contraptions: bool) -> Vec<CircuitReport> {
    Blueprint::all_presets()
        .into_iter()
        .filter(|(_, cat, _)| include_contraptions || *cat == "real_world")
        .map(|(slug, cat, bp)| run_standardized_circuit_benchmark(slug, cat, bp))
        .collect()
}
