use crate::blueprint::{Blueprint, MountKind};
use crate::frame_flex::structural_rigidity_score;
use crate::math::{Mat3, Quat, Vec3};
use serde::{Deserialize, Serialize};

pub const TUBE_WIDTH_M: f32 = 0.10;
pub const TUBE_LINEAR_DENSITY_KG_PER_M: f32 = 28.0;
pub const SPACEFRAME_LINEAR_DENSITY_KG_PER_M: f32 = 9.5;

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct CuboidPart {
    pub mass: f32,
    pub center: Vec3,
    pub dims: Vec3,
    pub rotation: Quat,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MassProperties {
    pub total_mass: f32,
    pub center_of_mass: Vec3,
    pub inertia_com: Mat3,
}

/// Exact compound rigid-body mass, CoM, and 3x3 inertia tensor using cuboid + parallel-axis theorem (P01).
pub fn assemble_cuboids(parts: &[CuboidPart]) -> MassProperties {
    let mut total_mass = 0.0_f32;
    let mut weighted_pos = Vec3::ZERO;
    for p in parts {
        if p.mass > 0.0 {
            total_mass += p.mass;
            weighted_pos += p.center * p.mass;
        }
    }
    if total_mass <= 1e-6 {
        return MassProperties {
            total_mass: 1.0,
            center_of_mass: Vec3::ZERO,
            inertia_com: Mat3::from_diag(1.0, 1.0, 1.0),
        };
    }
    let com = weighted_pos * (1.0 / total_mass);

    let mut inertia = Mat3::ZERO;
    for p in parts {
        if p.mass <= 0.0 {
            continue;
        }
        let (dx, dy, dz) = (p.dims.x, p.dims.y, p.dims.z);
        let k = p.mass / 12.0;
        let i_local = Mat3::from_diag(
            k * (dy * dy + dz * dz),
            k * (dx * dx + dz * dz),
            k * (dx * dx + dy * dy),
        );
        let rot = Mat3::from_quat(p.rotation);
        let i_rot = rot.mul_mat(i_local).mul_mat(rot.transpose());

        let r = p.center - com;
        let r2 = r.dot(r);
        let shift = Mat3 {
            m: [
                [
                    p.mass * (r2 - r.x * r.x),
                    -p.mass * r.x * r.y,
                    -p.mass * r.x * r.z,
                ],
                [
                    -p.mass * r.y * r.x,
                    p.mass * (r2 - r.y * r.y),
                    -p.mass * r.y * r.z,
                ],
                [
                    -p.mass * r.z * r.x,
                    -p.mass * r.z * r.y,
                    p.mass * (r2 - r.z * r.z),
                ],
            ],
        };
        inertia = inertia.add(i_rot).add(shift);
    }

    MassProperties {
        total_mass,
        center_of_mass: com,
        inertia_com: inertia,
    }
}

/// Armored Core / Pokemon 6-Axis Compromise Radar ("how screwed are you?" at a glance).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CompromiseRadar {
    pub punch: f32,
    pub climb: f32,
    pub nimble: f32,
    pub planted: f32,
    pub clearance: f32,
    pub heft: f32,
    pub structural_rigidity: f32,
    pub verdict: String,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblySummary {
    pub sprung: MassProperties,
    pub unsprung_mass: f32,
    pub gross_mass: f32,
    pub com_height_above_ground: f32,
    pub track_width_m: f32,
    pub wheelbase_m: f32,
    pub static_front_load_pct: f32,
    pub static_rear_load_pct: f32,
    pub static_tip_angle_deg: f32,
    pub clearance_m: f32,
    pub motor_count: usize,
    pub driven_wheel_count: usize,
    pub steered_wheel_count: usize,
    pub generated_kw: f32,
    pub used_kw: f32,
    pub power_efficiency: f32,
    pub visibility_pct: f32,
    pub floodlight_count: usize,
    pub winch_count: usize,
    pub deckhand_count: usize,
    pub radar: CompromiseRadar,
}

pub fn analyze_blueprint(bp: &Blueprint) -> AssemblySummary {
    let mut cuboids = Vec::new();

    let tube_density = if bp.grid_spec.is_some() {
        SPACEFRAME_LINEAR_DENSITY_KG_PER_M
    } else {
        TUBE_LINEAR_DENSITY_KG_PER_M
    };
    for s in &bp.struts {
        if let (Some(pa), Some(pb)) = (bp.node_pos(s.a), bp.node_pos(s.b)) {
            let delta = pb - pa;
            let len = delta.length();
            if len > 1e-3 {
                let mass = len * tube_density;
                let center = (pa + pb) * 0.5;
                let rot = Quat::from_rotation_arc(Vec3::new(0.0, 0.0, 1.0), delta * (1.0 / len));
                cuboids.push(CuboidPart {
                    mass,
                    center,
                    dims: Vec3::new(TUBE_WIDTH_M, TUBE_WIDTH_M, len),
                    rotation: rot,
                });
            }
        }
    }

    if cuboids.is_empty() {
        for n in &bp.nodes {
            cuboids.push(CuboidPart {
                mass: 15.0,
                center: n.vec(),
                dims: Vec3::new(0.2, 0.2, 0.2),
                rotation: Quat::IDENTITY,
            });
        }
    }

    let mut motor_count = 0usize;
    let mut total_power_units = 0.0_f32;
    let mut generated_kw = 0.0_f32;
    let mut used_kw = 0.0_f32;
    let mut armor_mass_kg = 0.0_f32;
    let mut radar_cam_count = 0usize;
    let mut floodlight_count = 0usize;
    let mut winch_count = 0usize;
    let mut deckhand_count = 0usize;

    for m in &bp.mounts {
        if let Some(np) = bp.node_pos(m.node_id) {
            if m.kind == MountKind::Motor {
                motor_count += 1;
                total_power_units += m.effective_power_scale();
                generated_kw += m.generated_kw();
            } else if m.kind == MountKind::Armor {
                armor_mass_kg += m.effective_mass_kg();
            } else if m.kind == MountKind::RadarCam {
                radar_cam_count += 1;
            } else if m.kind == MountKind::Floodlight {
                floodlight_count += 1;
            } else if m.kind == MountKind::Winch {
                winch_count += 1;
            } else if m.kind == MountKind::DeckhandBerth {
                deckhand_count += 1;
            }
            used_kw += m.kind.power_draw_kw();
            cuboids.push(CuboidPart {
                mass: m.effective_mass_kg(),
                center: np + m.effective_offset(),
                dims: m.effective_dims_m(),
                rotation: Quat::IDENTITY,
            });
        }
    }

    let power_efficiency = if motor_count == 0 {
        0.0
    } else if used_kw <= generated_kw + 0.01 {
        1.0
    } else {
        // Alternator overload browns out systems & saps tractive torque unless you grow the engine!
        (generated_kw / used_kw.max(1.0)).clamp(0.48, 1.0)
    };

    // Cockpit Sightline Visibility: Bare skeleton = 100%, heavy armor plating shutters sightlines down to 42%,
    // while mounting Radar/Thermal Camera pods restores situational visibility (at the cost of kW draw!).
    let armor_occlusion = (armor_mass_kg / 480.0).clamp(0.0, 0.58) * 100.0;
    let cam_restore = (radar_cam_count as f32) * 32.0 * power_efficiency.max(0.5);
    let visibility_pct = (100.0 - armor_occlusion + cam_restore).clamp(35.0, 100.0);

    let sprung = assemble_cuboids(&cuboids);

    let mut unsprung_mass = 0.0_f32;
    let mut min_x = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut min_z = f32::INFINITY;
    let mut max_z = f32::NEG_INFINITY;
    let mut avg_axle_ground_offset = 0.0_f32;
    let mut wheel_count = 0usize;
    let mut avg_radius = 0.0_f32;

    for w in &bp.wheels {
        if let Some(np) = bp.node_pos(w.node_id) {
            unsprung_mass += w.mass_kg();
            let hub_x = np.x + w.lateral_offset_m();
            let half_w = 0.5 * w.width_m();
            min_x = min_x.min(hub_x - half_w);
            max_x = max_x.max(hub_x + half_w);
            min_z = min_z.min(np.z);
            max_z = max_z.max(np.z);

            let est_corner_n = ((sprung.total_mass * 9.81) / (bp.wheels.len().max(1) as f32)).max(0.0);
            let k_s = w.spring_k() * bp.tuning.spring_scale.max(0.35);
            let squat = (est_corner_n / k_s).clamp(0.0, w.rest_travel_m() * 0.75);
            let ground_y_local = np.y - (w.rest_travel_m() - squat) - w.radius_m();
            avg_axle_ground_offset += ground_y_local;
            avg_radius += w.radius_m();
            wheel_count += 1;
        }
    }
    for t in &bp.tracks {
        unsprung_mass += 28.0 * (t.wheel_ids.len() as f32);
    }

    let gross_mass = sprung.total_mass + unsprung_mass;
    let ground_y_local = if wheel_count > 0 {
        avg_axle_ground_offset / (wheel_count as f32)
    } else {
        0.0
    };
    let avg_radius = if wheel_count > 0 {
        avg_radius / (wheel_count as f32)
    } else {
        0.35
    };

    let track_width_m = if max_x > min_x { max_x - min_x } else { 0.0 };
    let wheelbase_m = if max_z > min_z { max_z - min_z } else { 0.0 };
    let com_height_above_ground = (sprung.center_of_mass.y - ground_y_local).max(0.20);

    let (front_pct, rear_pct) = if wheelbase_m > 0.15 {
        let rear_frac = ((sprung.center_of_mass.z - min_z) / wheelbase_m).clamp(0.0, 1.0);
        ((1.0 - rear_frac) * 100.0, rear_frac * 100.0)
    } else {
        (50.0, 50.0)
    };

    let static_tip_angle_deg = if wheel_count >= 2 && track_width_m > 0.1 {
        ((0.5 * track_width_m).atan2(com_height_above_ground)).to_degrees()
    } else {
        0.0
    };

    let wheel_nodes: Vec<u32> = bp.wheels.iter().map(|w| w.node_id).collect();
    let min_body_node_y = bp
        .nodes
        .iter()
        .filter(|n| !wheel_nodes.contains(&n.id))
        .map(|n| n.pos[1] - 0.06)
        .fold(f32::INFINITY, f32::min);
    let min_mount_bottom_y = bp
        .mounts
        .iter()
        .filter_map(|m| {
            let np = bp.node_pos(m.node_id)?;
            Some(np.y + m.effective_offset().y - 0.5 * m.effective_dims_m().y)
        })
        .fold(f32::INFINITY, f32::min);
    let lowest_belly = min_body_node_y.min(min_mount_bottom_y);
    let clearance_m = if lowest_belly.is_finite() {
        (lowest_belly - ground_y_local).max(0.0)
    } else {
        0.35
    };

    let directly_driven: Vec<u32> = bp.chains.iter().map(|c| c.wheel_id).collect();
    let mut driven_wheel_count = 0usize;
    for w in &bp.wheels {
        let in_driven_track = bp.tracks.iter().any(|t| {
            t.wheel_ids.contains(&w.id) && t.wheel_ids.iter().any(|id| directly_driven.contains(id))
        });
        if directly_driven.contains(&w.id) || in_driven_track {
            driven_wheel_count += 1;
        }
    }

    let steered_wheel_count = bp
        .steer_rods
        .iter()
        .filter(|s| !bp.is_wheel_in_track(s.wheel_id) && bp.wheels.iter().any(|w| w.id == s.wheel_id))
        .count();

    let radar = compute_compromise_radar(
        bp,
        gross_mass,
        &sprung,
        track_width_m,
        wheelbase_m,
        front_pct,
        rear_pct,
        static_tip_angle_deg,
        clearance_m,
        avg_radius,
        motor_count,
        total_power_units,
        power_efficiency,
        used_kw,
        generated_kw,
        visibility_pct,
        driven_wheel_count,
        steered_wheel_count,
    );

    AssemblySummary {
        sprung,
        unsprung_mass,
        gross_mass,
        com_height_above_ground,
        track_width_m,
        wheelbase_m,
        static_front_load_pct: front_pct,
        static_rear_load_pct: rear_pct,
        static_tip_angle_deg,
        clearance_m,
        motor_count,
        driven_wheel_count,
        steered_wheel_count,
        generated_kw,
        used_kw,
        power_efficiency,
        visibility_pct,
        floodlight_count,
        winch_count,
        deckhand_count,
        radar,
    }
}

#[allow(clippy::too_many_arguments)]
fn compute_compromise_radar(
    bp: &Blueprint,
    gross_mass: f32,
    sprung: &MassProperties,
    track_width_m: f32,
    wheelbase_m: f32,
    front_pct: f32,
    rear_pct: f32,
    tip_deg: f32,
    clearance_m: f32,
    avg_radius: f32,
    motor_count: usize,
    total_power_units: f32,
    power_efficiency: f32,
    used_kw: f32,
    generated_kw: f32,
    visibility_pct: f32,
    driven_wheels: usize,
    steered_wheels: usize,
) -> CompromiseRadar {
    use crate::blueprint::{SuspensionKind, TireKind};
    let total_wheels = bp.wheels.len();
    let track_loops = bp.tracks.len();
    let (rigidity, unbraced_heavy_leaves) = structural_rigidity_score(bp);

    // Driven-axle weight distribution factor (FWD vs RWD vs AWD reflects real weight over driven tires!)
    let mut front_driven = 0usize;
    let mut rear_driven = 0usize;
    let mid_z = if !bp.wheels.is_empty() {
        let min_wz = bp
            .wheels
            .iter()
            .filter_map(|w| bp.node_pos(w.node_id).map(|p| p.z))
            .fold(f32::INFINITY, f32::min);
        let max_wz = bp
            .wheels
            .iter()
            .filter_map(|w| bp.node_pos(w.node_id).map(|p| p.z))
            .fold(f32::NEG_INFINITY, f32::max);
        0.5 * (min_wz + max_wz)
    } else {
        0.0
    };
    for w in &bp.wheels {
        let is_driven = bp.chains.iter().any(|c| c.wheel_id == w.id)
            || bp.tracks.iter().any(|t| t.wheel_ids.contains(&w.id));
        if is_driven {
            if let Some(np) = bp.node_pos(w.node_id) {
                if np.z <= mid_z {
                    front_driven += 1;
                } else {
                    rear_driven += 1;
                }
            }
        }
    }
    let driven_load_frac = match (front_driven > 0, rear_driven > 0) {
        (true, true) => 1.0,
        (true, false) => (front_pct / 100.0).clamp(0.22, 0.90),
        (false, true) => (rear_pct / 100.0).clamp(0.22, 0.90),
        (false, false) => 0.0,
    };

    // Aggregate suspension & tire archetype trade-off modifiers across wheels
    let mut susp_punch = 0.0_f32;
    let mut susp_climb = 0.0_f32;
    let mut susp_nimble = 0.0_f32;
    let mut susp_planted = 0.0_f32;
    let mut susp_clear = 0.0_f32;
    let mut susp_heft = 0.0_f32;
    let mut tire_punch = 0.0_f32;
    let mut tire_climb = 0.0_f32;
    let mut tire_nimble = 0.0_f32;
    let mut tire_heft = 0.0_f32;
    if total_wheels > 0 {
        let inv_w = 1.0 / (total_wheels as f32);
        for w in &bp.wheels {
            match w.suspension {
                SuspensionKind::Coilover => {
                    susp_nimble += 0.05 * inv_w;
                    susp_planted += 0.02 * inv_w;
                }
                SuspensionKind::TrailingArm => {
                    susp_punch += 0.04 * inv_w;
                    susp_climb += 0.06 * inv_w;
                    susp_clear += 0.04 * inv_w;
                    susp_nimble -= 0.04 * inv_w;
                }
                SuspensionKind::LiveAxle => {
                    susp_planted += 0.06 * inv_w;
                    susp_climb += 0.05 * inv_w;
                    susp_heft += 0.04 * inv_w;
                    susp_nimble -= 0.07 * inv_w;
                }
            }
            match w.tire {
                TireKind::Pneumatic => {
                    tire_climb += 0.04 * inv_w;
                    tire_punch += 0.03 * inv_w;
                }
                TireKind::Solid => {
                    tire_nimble += 0.05 * inv_w;
                    tire_heft += 0.04 * inv_w;
                    tire_climb -= 0.07 * inv_w;
                    tire_punch -= 0.03 * inv_w;
                }
            }
        }
    }

    let drive_hookup = if total_wheels > 0 && driven_wheels > 0 {
        ((0.40 + 0.35 * (driven_wheels as f32 / total_wheels as f32) + 0.28 * driven_load_frac))
            .clamp(0.0, 1.05)
    } else {
        0.0
    };
    let ptw = (total_power_units * 580.0 * power_efficiency) / gross_mass.max(250.0);
    let punch = (ptw * drive_hookup + susp_punch + tire_punch).clamp(0.04, 1.0);

    let diff_climb_bonus = match bp.tuning.diff {
        crate::blueprint::DiffKind::Open => -0.06,
        crate::blueprint::DiffKind::LimitedSlip => 0.04,
        crate::blueprint::DiffKind::Locked => 0.13,
    };
    let track_bonus = (track_loops as f32 * 0.24).min(0.48);
    let climb = if driven_wheels == 0 || total_wheels == 0 {
        0.06
    } else {
        ((avg_radius / 0.72) * 0.44
            + (driven_wheels as f32 / total_wheels.max(1) as f32) * 0.24
            + driven_load_frac * 0.10
            + diff_climb_bonus
            + susp_climb
            + tire_climb
            + track_bonus)
            .clamp(0.08, 1.0)
    };

    let diff_turn_factor = match bp.tuning.diff {
        crate::blueprint::DiffKind::Open => 1.04,
        crate::blueprint::DiffKind::LimitedSlip => 1.0,
        crate::blueprint::DiffKind::Locked => 0.88, // Locked spool scrubs tighter turns on dry tarmac!
    };
    let i_yy = sprung.inertia_com.m[1][1].max(150.0);
    let inertia_factor = (750.0 / i_yy).clamp(0.18, 1.05);
    let steer_authority = if steered_wheels > 0 {
        0.85 * diff_turn_factor
    } else if track_loops >= 2 && driven_wheels >= 4 {
        let ratio = (track_width_m / wheelbase_m.max(0.8)).clamp(0.35, 1.2);
        0.58 * ratio
    } else {
        0.10
    };
    let nimble = (steer_authority * inertia_factor + susp_nimble + tire_nimble).clamp(0.06, 1.0);
    let planted = (tip_deg / 52.0 + susp_planted).clamp(0.05, 1.0);
    let clearance = (clearance_m / 1.55 + susp_clear).clamp(0.08, 1.0);
    // Heft blends gross momentum with structural truss rigidity!
    let mass_norm = ((gross_mass - 350.0) / 1200.0).clamp(0.12, 1.0);
    let heft = (0.65 * mass_norm + 0.35 * rigidity + susp_heft + tire_heft).clamp(0.10, 1.0);

    let mut warnings = Vec::new();
    if motor_count > 0 && used_kw > generated_kw + 0.1 {
        warnings.push(format!(
            "Alternator overloaded ({used_kw:.0} / {generated_kw:.0} kW) — scale Engine larger or lights/punch brown out!"
        ));
    }
    if visibility_pct < 68.0 {
        warnings.push(format!(
            "Armor shutters Cab view to {visibility_pct:.0}% — bolt on a Radar/Camera pod (+kW) to see!"
        ));
    }
    if unbraced_heavy_leaves > 0 {
        warnings.push(
            "Unbraced cantilever beam holding heavy mass — add a triangle brace or it will sag & snap!".into(),
        );
    }
    if total_wheels < 3 {
        warnings.push("Under 3 wheels — this bicycle/unicycle will flop over at idle!".into());
    }
    if motor_count == 0 {
        warnings.push("No Motor mounted — pure gravity soapbox.".into());
    } else if driven_wheels == 0 {
        warnings.push("No Drive Chain wired from Motor to any wheel!".into());
    }
    if steered_wheels == 0 && track_loops < 2 {
        warnings.push("No Steer Rods (and not dual-tracked) — straight-line missile only!".into());
    }
    if tip_deg > 0.0 && tip_deg < 26.0 {
        warnings.push(format!(
            "Tip angle is only {:.0}° — look at a turn wrong and you're upside-down!",
            tip_deg
        ));
    }
    if sprung.center_of_mass.x.abs() > 0.28 {
        warnings.push(format!(
            "Lopsided CoM ({:+.2}m X) — lists sideways like a crab!",
            sprung.center_of_mass.x
        ));
    }
    if clearance_m < 0.35 && total_wheels >= 3 {
        warnings.push("Low belly — watch out for high-centering on ramp crests.".into());
    }

    let verdict = if total_wheels == 0 {
        "BRICK ON THE BAY FLOOR — add some wheels!".into()
    } else if motor_count == 0 || driven_wheels == 0 {
        "DEAD DRIVETRAIN — wire a Chain from Motor to Wheels!".into()
    } else if unbraced_heavy_leaves > 0 {
        "UNBRACED DIVING-BOARD NOODLE — sags & glows red; pull a triangle brace!".into()
    } else if tip_deg < 24.0 {
        format!(
            "SKYSCRAPER DEATH-TRAP — huge clearance, tips at {:.0}°!",
            tip_deg
        )
    } else if steered_wheels == 0 && track_loops >= 2 {
        "SKID-STEER BULLDOZER — eats curbs & climbs walls, scrubs speed in turns.".into()
    } else if steered_wheels == 0 {
        "UNSTEERED DRAG RAIL — fast in a straight line, zero steering!".into()
    } else if sprung.center_of_mass.x.abs() > 0.28 {
        "LOPSIDED SIDECAR FREAK — pulls hard to the heavy side!".into()
    } else if clearance_m < 0.38 && planted > 0.72 {
        "BELLY-SCRAPER KART — glued to corners, bangs its belly on curbs.".into()
    } else if heft > 0.70 && track_loops >= 2 {
        "HEAVY HALF-TRACK HAULER — planted tank rear, wide turn circle.".into()
    } else {
        "TRIANGULATED SCRAP BUGGY — snappy all-rounder, ready to send.".into()
    };

    CompromiseRadar {
        punch,
        climb,
        nimble,
        planted,
        clearance,
        heft,
        structural_rigidity: rigidity,
        verdict,
        warnings,
    }
}
