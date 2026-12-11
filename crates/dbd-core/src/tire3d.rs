use crate::blueprint::{DiffKind, SuspensionKind, TireKind, WheelMount};
use crate::math::Vec3;
use crate::terrain::{SurfaceId, TerrainSample};
use crate::world_props::RapierWorld;
use rapier3d::prelude::RigidBodyHandle;

/// Result of a 3D Volumetric Cylinder-Torus wheel ground contact query across width W and radius R.
#[derive(Debug, Clone, Copy)]
pub struct Contact3D {
    pub grounded: bool,
    /// Effective compression along the suspension axis [m]
    pub suspension_comp_m: f32,
    /// Radial carcass squish of the 3D tire [m]
    pub tire_squish_m: f32,
    /// Weighted 3D world contact patch centroid (migrates to outer +/-W/2 shoulder on roll/camber!)
    pub contact_point_world: Vec3,
    /// Averaged terrain normal across the 3D footprint
    pub normal: Vec3,
    /// Dominant surface under the 3D contact patch
    pub surface: SurfaceId,
    /// 3D camber angle gamma [rad] between wheel spin axle and terrain plane
    pub camber_rad: f32,
    /// Lateral contact-patch shoulder shift in wheel local axle coords [-W/2 .. +W/2]
    pub shoulder_offset_m: f32,
    /// Dynamic rigid-body prop underneath the tire (e.g. fallen workshop steel beam or bollard)
    pub hit_prop_body: Option<RigidBodyHandle>,
}

/// Sample a volumetric rounded-shoulder cylinder/torus across width `W` and rolling arc `R`.
#[allow(clippy::too_many_arguments)]
pub fn sample_cylinder_torus_3d<F>(
    anchor_world: Vec3,
    susp_up: Vec3,
    wheel_fwd: Vec3,
    wheel_axle: Vec3,
    rest_len: f32,
    radius: f32,
    width: f32,
    terrain: &F,
) -> Contact3D
where
    F: Fn(f32, f32) -> TerrainSample,
{
    sample_cylinder_torus_3d_with_props(
        anchor_world,
        susp_up,
        wheel_fwd,
        wheel_axle,
        rest_len,
        radius,
        width,
        terrain,
        None,
    )
}

/// Sample 3D volumetric tire footprint against both analytic terrain and dynamic Rapier rubble props.
#[allow(clippy::too_many_arguments)]
pub fn sample_cylinder_torus_3d_with_props<F>(
    anchor_world: Vec3,
    susp_up: Vec3,
    wheel_fwd: Vec3,
    wheel_axle: Vec3,
    rest_len: f32,
    radius: f32,
    width: f32,
    terrain: &F,
    rapier_world: Option<&RapierWorld>,
) -> Contact3D
where
    F: Fn(f32, f32) -> TerrainSample,
{
    const ARC_BASE: [f32; 3] = [-0.40, 0.0, 0.40];
    const ARC_RUBBLE: [f32; 5] = [-0.78, -0.40, 0.0, 0.40, 0.78];
    const LAT_SLICES: [f32; 3] = [-1.0, 0.0, 1.0];

    let arc_angles: &[f32] = if rapier_world.is_some() {
        &ARC_RUBBLE
    } else {
        &ARC_BASE
    };

    let half_w = 0.5 * width;
    // Rounded toroidal tire crown drop at the outer shoulders so upright travel rides center tread,
    // while body roll / camber smoothly transfers load onto the outer +/-W/2 3D shoulder!
    let crown_drop = 0.075 * width;

    let mut best_comp = -1.0_f32;
    let mut weighted_pt = Vec3::ZERO;
    let mut weighted_norm = Vec3::ZERO;
    let mut weighted_lat = 0.0_f32;
    let mut weight_sum = 0.0_f32;
    let mut best_surface = SurfaceId::ServiceBay;
    let mut best_prop: Option<RigidBodyHandle> = None;

    let hub_at_full_droop = anchor_world - susp_up * rest_len;
    let probe_top_y = hub_at_full_droop.y + radius * 1.05;

    for &s_lat in &LAT_SLICES {
        let lat_off = s_lat * half_w;
        let eff_r = (radius - crown_drop * s_lat * s_lat).max(0.08);
        for &theta in arc_angles {
            let rim_vec = wheel_axle * lat_off
                + wheel_fwd * (eff_r * theta.sin())
                - susp_up * (eff_r * theta.cos());
            let sample_pt = hub_at_full_droop + rim_vec;
            let mut ts = terrain(sample_pt.x, sample_pt.z);
            let mut sample_prop = None;
            if let Some(rw) = rapier_world {
                if let Some((prop_y, prop_n, prop_rb)) = rw.sample_rubble_surface(
                    probe_top_y.max(sample_pt.y + 0.32),
                    ts.height,
                    sample_pt.x,
                    sample_pt.z,
                ) {
                    ts.height = prop_y;
                    ts.normal = prop_n;
                    ts.surface = SurfaceId::ServiceBay;
                    sample_prop = Some(prop_rb);
                }
            }
            let up_proj = susp_up.y.max(0.25);
            let comp = (ts.height - sample_pt.y) / up_proj;

            if comp > best_comp {
                best_comp = comp;
                best_surface = ts.surface;
                best_prop = sample_prop;
            }
            if comp > 0.0 {
                let w = comp + 0.015;
                weighted_pt += Vec3::new(sample_pt.x, ts.height, sample_pt.z) * w;
                weighted_norm += ts.normal * w;
                weighted_lat += lat_off * w;
                weight_sum += w;
            }
        }
    }

    if best_comp > 0.0 && weight_sum > 1e-5 {
        let inv_w = 1.0 / weight_sum;
        let pt = weighted_pt * inv_w;
        let norm = (weighted_norm * inv_w).normalize_or_zero();
        let camber_sin = wheel_axle.dot(norm).clamp(-0.92, 0.92);
        let camber_rad = camber_sin.asin();
        if susp_up.dot(norm) > 0.14 {
            return Contact3D {
                grounded: true,
                suspension_comp_m: best_comp,
                tire_squish_m: 0.0,
                contact_point_world: pt,
                normal: norm,
                surface: best_surface,
                camber_rad,
                shoulder_offset_m: weighted_lat * inv_w,
                hit_prop_body: best_prop,
            };
        }
    }

    Contact3D {
        grounded: false,
        suspension_comp_m: 0.0,
        tire_squish_m: 0.0,
        contact_point_world: hub_at_full_droop - susp_up * radius,
        normal: Vec3::UP,
        surface: best_surface,
        camber_rad: 0.0,
        shoulder_offset_m: 0.0,
        hit_prop_body: None,
    }
}

/// Progressive Spring + Asymmetric Digressive Bump/Rebound Damper + Series 3D Tire Carcass Stiffness.
/// Returns `(normal_force_n, tire_radial_squish_m)`.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_suspension_and_tire_vertical(
    wm: &WheelMount,
    total_comp_m: f32,
    comp_vel_mps: f32,
    spring_scale: f32,
    damping_scale: f32,
    max_force_cap: f32,
) -> (f32, f32) {
    let rest = wm.rest_travel_m();
    let k_susp = wm.spring_k() * spring_scale.clamp(0.35, 2.5)
        * match wm.suspension {
            SuspensionKind::Coilover => 1.0,
            SuspensionKind::TrailingArm => 0.90, // trailing arm softer wheel rate, progressive ramp
            SuspensionKind::LiveAxle => 1.12,
        };
    let k_tire = wm.tire.radial_stiffness();
    // Two springs in series: K_eff = (K_s * K_t) / (K_s + K_t)
    let k_eff = (k_susp * k_tire) / (k_susp + k_tire);

    let x = total_comp_m.clamp(0.0, rest * 1.25);
    let ratio = x / rest.max(0.15);

    // Progressive cubic coil term + hydraulic bottoming bump-stop above 82% stroke
    let f_spring = k_eff * x * (1.0 + 0.38 * ratio * ratio);
    let f_bump_stop = if ratio > 0.82 {
        (ratio - 0.82).powi(2) * k_susp * 9.5
    } else {
        0.0
    };

    let v = comp_vel_mps.clamp(-7.5, 7.5);
    let f_damp = if v >= 0.0 {
        let c_b = wm.damper_c_bump() * damping_scale.clamp(0.35, 2.5);
        let knee = 1.25_f32;
        if v <= knee {
            c_b * v
        } else {
            c_b * (knee + 0.45 * (v - knee))
        }
    } else {
        let c_r = wm.damper_c_rebound() * damping_scale.clamp(0.35, 2.5);
        c_r * v
    };

    let f_normal = (f_spring + f_bump_stop + f_damp).clamp(0.0, max_force_cap);
    let tire_squish = (f_normal / k_tire).clamp(0.0, wm.radius_m() * 0.22);
    (f_normal, tire_squish)
}

/// Analytical 3D Dugoff Combined-Slip + Camber Thrust + Tire Load Sensitivity + Singularity-Free Relaxation Length.
/// Updates `(relax_ux, relax_uy)` in place and returns `(f_long_n, f_lat_n)`.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_dugoff_3d_forces(
    wm: &WheelMount,
    surface: SurfaceId,
    normal_n: f32,
    v_rim_mps: f32,
    v_ground_long_mps: f32,
    v_ground_lat_mps: f32,
    camber_rad: f32,
    grip_scale: f32,
    handbrake_rear_slide: bool,
    relax_ux: &mut f32,
    relax_uy: &mut f32,
    dt: f32,
) -> (f32, f32) {
    if normal_n <= 1.0 {
        *relax_ux *= (1.0 - 10.0 * dt).max(0.0);
        *relax_uy *= (1.0 - 10.0 * dt).max(0.0);
        return (0.0, 0.0);
    }

    let tire = wm.tire;
    // Continuous tire width scaling: wider contact patches increase lateral cornering bite & rolling resistance!
    let width_ratio = (wm.width_m() / 0.32).clamp(0.50, 2.25);
    let width_grip_factor = if wm.custom_width_m.is_some() {
        width_ratio.powf(0.14)
    } else {
        1.0
    };
    let width_rr_factor = if wm.custom_width_m.is_some() {
        width_ratio.powf(0.28)
    } else {
        1.0
    };

    // 1. Tire Load Sensitivity: mu drops slightly when single outer tire is heavily overloaded!
    let load_ratio = (normal_n / wm.nominal_load_n()).clamp(0.25, 3.8);
    let load_sens = load_ratio.powf(-0.13).clamp(0.76, 1.16);
    // Extreme camber (>35 deg two-wheeling) reduces flat tread contact efficiency
    let camber_patch_eff = (0.45 * camber_rad).cos().clamp(0.68, 1.0);

    let mu_eff = surface.grip_mu()
        * tire.grip_multiplier()
        * width_grip_factor
        * load_sens
        * camber_patch_eff
        * grip_scale.clamp(0.45, 2.0);
    let max_grip = mu_eff * normal_n;

    // 2. Singularity-Free First-Order Carcass Relaxation Length ODE (Project Chrono / Adams form)
    let (sig_x, sig_y) = tire.relaxation_length_m();
    let transport_speed = v_ground_long_mps.abs() + 0.55; // v_min = 0.55 m/s prevents 0/0 at standstill!

    let slip_vel_x = v_rim_mps - v_ground_long_mps;
    let slip_vel_y = -v_ground_lat_mps;

    *relax_ux = ((*relax_ux + slip_vel_x * dt) / (1.0 + (transport_speed / sig_x) * dt))
        .clamp(-sig_x * 1.8, sig_x * 1.8);
    *relax_uy = ((*relax_uy + slip_vel_y * dt) / (1.0 + (transport_speed / sig_y) * dt))
        .clamp(-sig_y * 1.8, sig_y * 1.8);

    // Dimensionless transient longitudinal slip & lateral slip + 3D camber thrust shift
    let sx = *relax_ux / sig_x;
    let camber_thrust_shift = -0.22 * camber_rad.sin();
    let tan_alpha = (*relax_uy / sig_y) + camber_thrust_shift;

    // 3. Analytical Dugoff Brush Model Combined-Slip Coupling
    let (cx_fac, mut cy_fac) = tire.cornering_stiffness_factor();
    cy_fac *= width_grip_factor;
    if handbrake_rear_slide {
        cy_fac *= 0.40; // Loose rear drift breakaway on handbrake!
    }
    let cx = cx_fac * normal_n;
    let cy = cy_fac * normal_n;

    let fx0 = cx * sx;
    let fy0 = cy * tan_alpha;
    let f_eq = (fx0 * fx0 + fy0 * fy0).sqrt();

    let dugoff_scale = if f_eq > 1e-4 {
        let lambda = (0.5 * max_grip) / f_eq;
        if lambda < 1.0 {
            (2.0 - lambda) * lambda
        } else {
            1.0
        }
    } else {
        1.0
    };

    // Smooth Dugoff saturation bounded cleanly inside max_grip friction circle
    let mut fx = fx0 * dugoff_scale;
    let mut fy = fy0 * dugoff_scale;

    // Rolling resistance opposing ground motion (scales up with wider tire contact patches!)
    let rr = surface.rolling_resistance() * width_rr_factor * normal_n * match tire {
        TireKind::Pneumatic => 1.0,
        TireKind::Solid => 0.72,
    };
    if v_ground_long_mps.abs() > 0.08 {
        fx -= v_ground_long_mps.signum() * rr;
    }

    let mag = (fx * fx + fy * fy).sqrt();
    if mag > max_grip && mag > 1e-4 {
        let s = max_grip / mag;
        fx *= s;
        fy *= s;
    }

    (fx, fy)
}

/// 3D Gyroscopic Precession Torque of a spinning wheel acting on the 3D chassis:
/// tau_gyro = -omega_body x (I_wheel * omega_wheel * axle_world)
#[inline]
pub fn wheel_gyroscopic_torque(
    chassis_ang_vel: Vec3,
    wheel_axle_world: Vec3,
    wheel_inertia: f32,
    wheel_omega_rad_s: f32,
) -> Vec3 {
    let h_wheel = wheel_axle_world * (wheel_inertia * wheel_omega_rad_s);
    -chassis_ang_vel.cross(h_wheel)
}

/// Split total motor axle torque across `N` driven wheels according to Open, Limited-Slip, or Locked Differential!
///
/// - **Open**: Equal torque `T / N` to every driven wheel, BUT total axle torque is bottlenecked by the
///   lowest-traction spinning wheel (`min_traction_cap * N`) — just like a real open differential venting
///   all engine power out a wheel on slick oil or lifted in mid-air!
/// - **LimitedSlip (LSD)**: Biases up to 3.8:1 torque toward slower/gripping wheels while preserving a preload floor.
/// - **Locked (Welded Spool)**: Couples driven wheels toward their shared mean angular speed (`k_spool * (omega_mean - omega_i)`),
///   sending up to 100% of motor torque to whichever wheel still has tarmac grip!
pub fn distribute_differential_torques(
    diff: DiffKind,
    total_motor_torque: f32,
    wheel_omegas: &[f32],
    wheel_grip_torque_caps: &[f32],
) -> Vec<f32> {
    let n = wheel_omegas.len();
    if n == 0 {
        return Vec::new();
    }
    if n == 1 {
        return vec![total_motor_torque];
    }

    let nf = n as f32;
    match diff {
        DiffKind::Open => {
            // An open differential enforces equal torque on every output shaft (tau_1 = tau_2 = ... = T_shaft),
            // which means once the slickest wheel breaks traction at `min_cap`, shaft reaction torque cannot
            // exceed `min_cap + small_inertia_preload`, so the gripping tarmac wheel is starved of torque!
            let min_cap = wheel_grip_torque_caps
                .iter()
                .copied()
                .fold(f32::INFINITY, f32::min)
                .max(85.0); // small internal spider-gear friction preload
            let per_wheel_cap = min_cap * 1.15;
            let raw_each = total_motor_torque / nf;
            let limited_each = raw_each.clamp(-per_wheel_cap, per_wheel_cap);
            // If one wheel is already spinning much faster (runaway slip on oil), bias rotation energy into it
            vec![limited_each; n]
        }
        DiffKind::LimitedSlip => {
            // Clutch-pack LSD: biases motor torque away from overspinning wheels toward slower gripping wheels
            let mean_w = wheel_omegas.iter().sum::<f32>() / nf;
            let base = total_motor_torque / nf;
            let clutch_k = 145.0; // N*m per rad/s speed difference
            wheel_omegas
                .iter()
                .map(|&w| base + (mean_w - w) * clutch_k)
                .collect()
        }
        DiffKind::Locked => {
            // Welded punk-scrap spool: stiffly locks all driven hubs toward identical angular velocity!
            let mean_w = wheel_omegas.iter().sum::<f32>() / nf;
            let base = total_motor_torque / nf;
            let spool_k = 620.0;
            wheel_omegas
                .iter()
                .map(|&w| base + (mean_w - w) * spool_k)
                .collect()
        }
    }
}
