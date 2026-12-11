use crate::blueprint::{Blueprint, MountKind};
use crate::math::{Mat3, Quat, Vec3};
use serde::{Deserialize, Serialize};

pub const TUBE_WIDTH_M: f32 = 0.10;
pub const TUBE_LINEAR_DENSITY_KG_PER_M: f32 = 28.0;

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
    /// [0..1] Power-to-weight & driven wheel delivery
    pub punch: f32,
    /// [0..1] Tire size, driven contacts, and track gap-bridging footprint
    pub climb: f32,
    /// [0..1] Turn tightness / steering authority vs wheelbase & yaw inertia
    pub nimble: f32,
    /// [0..1] Anti-rollover lateral & fore-aft tipping resistance
    pub planted: f32,
    /// [0..1] Ground clearance & breakover height (directly trades off with `planted`!)
    pub clearance: f32,
    /// [0..1] Mass momentum & smash heft (directly trades off with `punch` & `nimble`!)
    pub heft: f32,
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
    pub radar: CompromiseRadar,
}

pub fn analyze_blueprint(bp: &Blueprint) -> AssemblySummary {
    let mut cuboids = Vec::new();

    // 1. Frame struts (steel hollow tubes modeled as oriented cuboids)
    for s in &bp.struts {
        if let (Some(pa), Some(pb)) = (bp.node_pos(s.a), bp.node_pos(s.b)) {
            let delta = pb - pa;
            let len = delta.length();
            if len > 1e-3 {
                let mass = len * TUBE_LINEAR_DENSITY_KG_PER_M;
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

    // Fallback minimal node mass if a blueprint has bare nodes with zero struts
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

    // 2. Rigidly mounted organs (Biostasis Cab, Motors, 200kg Scrap Weights)
    let mut motor_count = 0usize;
    for m in &bp.mounts {
        if let Some(np) = bp.node_pos(m.node_id) {
            if m.kind == MountKind::Motor {
                motor_count += 1;
            }
            cuboids.push(CuboidPart {
                mass: m.kind.mass_kg(),
                center: np + m.kind.local_offset(),
                dims: m.kind.dimensions_m(),
                rotation: Quat::IDENTITY,
            });
        }
    }

    let sprung = assemble_cuboids(&cuboids);

    // 3. Unsprung wheels & contact footprint envelope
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
            unsprung_mass += w.size.mass_kg();
            let half_w = 0.5 * w.size.width_m();
            min_x = min_x.min(np.x - half_w);
            max_x = max_x.max(np.x + half_w);
            min_z = min_z.min(np.z);
            max_z = max_z.max(np.z);

            // Estimated settled spring compression under average corner load
            let est_corner_n = ((sprung.total_mass * 9.81) / (bp.wheels.len().max(1) as f32)).max(0.0);
            let squat = (est_corner_n / w.size.spring_k()).clamp(0.0, w.size.rest_travel_m() * 0.75);
            // Ground y in chassis local space when wheel touches level ground:
            let ground_y_local = np.y - (w.size.rest_travel_m() - squat) - w.size.radius_m();
            avg_axle_ground_offset += ground_y_local;
            avg_radius += w.size.radius_m();
            wheel_count += 1;
        }
    }
    // Include track belt mass in unsprung summary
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

    // Static front/rear load distribution along wheelbase (-Z is front, +Z is rear)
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

    // Under-body breakover clearance: measure lowest non-wheel-hub structural node & mounted organ bottom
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
            Some(np.y + m.kind.local_offset().y - 0.5 * m.kind.dimensions_m().y)
        })
        .fold(f32::INFINITY, f32::min);
    let lowest_belly = min_body_node_y.min(min_mount_bottom_y);
    let clearance_m = if lowest_belly.is_finite() {
        (lowest_belly - ground_y_local).max(0.0)
    } else {
        0.35
    };

    // Count driven wheels (including wheels coupled via a shared TrackLoop!)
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
        static_tip_angle_deg,
        clearance_m,
        avg_radius,
        motor_count,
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
    tip_deg: f32,
    clearance_m: f32,
    avg_radius: f32,
    motor_count: usize,
    driven_wheels: usize,
    steered_wheels: usize,
) -> CompromiseRadar {
    let total_wheels = bp.wheels.len();
    let track_loops = bp.tracks.len();

    // 1. PUNCH: motor torque vs gross mass, gated by driven contact hookup
    let drive_hookup = if total_wheels > 0 && driven_wheels > 0 {
        (0.45 + 0.55 * (driven_wheels as f32 / total_wheels as f32)).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let ptw = (motor_count as f32 * 580.0) / gross_mass.max(250.0);
    let punch = (ptw * drive_hookup).clamp(0.04, 1.0);

    // 2. CLIMB: tire radius + driven wheel share + shared track gap-bridging bonus
    let track_bonus = (track_loops as f32 * 0.24).min(0.48);
    let climb = if driven_wheels == 0 || total_wheels == 0 {
        0.06
    } else {
        ((avg_radius / 0.72) * 0.52
            + (driven_wheels as f32 / total_wheels.max(1) as f32) * 0.28
            + track_bonus)
            .clamp(0.08, 1.0)
    };

    // 3. NIMBLE: steered axle leverage or short-track tank pivot vs yaw inertia I_yy & long track scrub
    let i_yy = sprung.inertia_com.m[1][1].max(150.0);
    let inertia_factor = (750.0 / i_yy).clamp(0.18, 1.05);
    let steer_authority = if steered_wheels > 0 {
        0.85
    } else if track_loops >= 2 && driven_wheels >= 4 {
        // Skid-steer tank: short wide tracks pivot snappy, super-long narrow tracks scrub
        let ratio = (track_width_m / wheelbase_m.max(0.8)).clamp(0.35, 1.2);
        0.58 * ratio
    } else {
        0.10
    };
    let nimble = (steer_authority * inertia_factor).clamp(0.06, 1.0);

    // 4. PLANTED (Anti-Flip): tip angle normalized against 52 deg
    let planted = (tip_deg / 52.0).clamp(0.05, 1.0);

    // 5. CLEARANCE (Anti-Belly): underbelly clearance normalized against 1.65 m
    let clearance = (clearance_m / 1.55).clamp(0.08, 1.0);

    // 6. HEFT (Smash/Mass): gross mass normalized against 1550 kg
    let heft = ((gross_mass - 350.0) / 1200.0).clamp(0.12, 1.0);

    // Build blunt, funny "how screwed are you?" warnings & headline verdict
    let mut warnings = Vec::new();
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
    } else if heft > 0.72 && track_loops >= 2 {
        "HEAVY HALF-TRACK HAULER — planted tank rear, wide turn circle.".into()
    } else {
        "BALANCED SCRAP BUGGY — snappy all-rounder, ready to send.".into()
    };

    CompromiseRadar {
        punch,
        climb,
        nimble,
        planted,
        clearance,
        heft,
        verdict,
        warnings,
    }
}
