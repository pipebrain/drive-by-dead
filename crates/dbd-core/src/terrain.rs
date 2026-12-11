use crate::math::Vec3;
use serde::{Deserialize, Serialize};

pub const ARENA_X_MIN: f32 = -56.0;
pub const ARENA_X_MAX: f32 = 56.0;
pub const ARENA_Z_MIN: f32 = -120.0;
pub const ARENA_Z_MAX: f32 = 24.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SurfaceId {
    ServiceBay,
    DryTarmac,
    OilSlick,
    TiltBank,
    CurbSteps,
    JumpRamp,
    DirtApron,
}

impl SurfaceId {
    pub fn grip_mu(self) -> f32 {
        match self {
            SurfaceId::ServiceBay => 0.98,
            SurfaceId::DryTarmac => 0.96,
            SurfaceId::TiltBank => 1.08, // high-grip grated steel tilt wall so P02 tips before sliding
            SurfaceId::CurbSteps => 0.92,
            SurfaceId::JumpRamp => 0.95,
            SurfaceId::DirtApron => 0.76,
            SurfaceId::OilSlick => 0.22, // low-grip cyan oil/ice skidpad for P03 braking & split-mu tests
        }
    }

    pub fn rolling_resistance(self) -> f32 {
        match self {
            SurfaceId::OilSlick => 0.008,
            SurfaceId::DirtApron => 0.025,
            _ => 0.014,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            SurfaceId::ServiceBay => "SERVICE BAY",
            SurfaceId::DryTarmac => "DRY TARMAC",
            SurfaceId::OilSlick => "SLICK ICE / OIL",
            SurfaceId::TiltBank => "22° CAMBER WALL",
            SurfaceId::CurbSteps => "TWIST MOGULS / LEDGE",
            SurfaceId::JumpRamp => "JUMP TABLETOP",
            SurfaceId::DirtApron => "SCRAP YARD DIRT",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct TerrainSample {
    pub height: f32,
    pub normal: Vec3,
    pub surface: SurfaceId,
}

/// Analytic proving yard + 276m 6-Station Standardized Obstacle Stress-Test Circuit
/// so Rapier3D heightfield collision & WebGL2 procedural mesh match 1:1.
pub fn sample_proving_yard(x: f32, z: f32) -> TerrainSample {
    let h = raw_height(x, z);
    let eps = 0.06;
    let hx = raw_height(x + eps, z) - raw_height(x - eps, z);
    let hz = raw_height(x, z + eps) - raw_height(x, z - eps);
    let normal = Vec3::new(-hx / (2.0 * eps), 1.0, -hz / (2.0 * eps)).normalize_or_zero();
    let surface = classify_surface(x, z);
    TerrainSample {
        height: h,
        normal: if normal.y > 0.1 { normal } else { Vec3::UP },
        surface,
    }
}

pub fn sample_flat_lane(surface: SurfaceId) -> impl Fn(f32, f32) -> TerrainSample {
    move |_x, _z| TerrainSample {
        height: 0.0,
        normal: Vec3::UP,
        surface,
    }
}

fn classify_surface(x: f32, z: f32) -> SurfaceId {
    // 0. Central 4-Post Service Bay
    if x.abs() <= 6.0 && (-6.0..=6.0).contains(&z) {
        return SurfaceId::ServiceBay;
    }

    // --- OUTER 6-STATION PROVING-GROUND OBSTACLE CIRCUIT LOOP ---
    // East Outbound Straight (x in [23, 37], z in [-88, 12], driving -Z):
    if (23.0..=37.0).contains(&x) && (-88.0..=12.0).contains(&z) {
        // Station 1: Alternating Diagonal Frame-Twist Moguls (z in [-22, -2])
        if (-22.0..=-2.0).contains(&z) {
            return SurfaceId::CurbSteps;
        }
        // Station 2: 13-deg Split-Mu Gradeability Hill + 0.27m Rock Step Ledge (z in [-56, -25])
        if (-41.5..=-25.0).contains(&z) {
            // Left wheels on Dry Asphalt (mu=0.96), Right wheels on Wet Ice/Oil Tile (mu=0.22)!
            return if x <= 30.0 {
                SurfaceId::DryTarmac
            } else {
                SurfaceId::OilSlick
            };
        }
        if (-46.5..=-41.5).contains(&z) {
            return SurfaceId::CurbSteps;
        }
        // Station 3: High-Speed Tabletop Jump (z in [-80, -59])
        if (-80.0..=-59.0).contains(&z) {
            return SurfaceId::JumpRamp;
        }
        return SurfaceId::DryTarmac;
    }

    // Station 4: North Banked 180-deg Proving Carousel (center (0, -88), radius 23..37, z <= -88)
    if z < -88.0 {
        let dz = z - (-88.0);
        let r = (x * x + dz * dz).sqrt();
        if (23.0..=37.0).contains(&r) {
            return SurfaceId::DryTarmac;
        }
    }

    // West Return Straight (x in [-37, -23], z in [-88, 12], driving +Z):
    if (-37.0..=-23.0).contains(&x) && (-88.0..=12.0).contains(&z) {
        // Station 5: ISO Moose-Test Double-Lane-Change Chicane (z in [-84, -50]) -> DryTarmac
        // Station 6a: 22-deg Transverse Side-Slope Camber Wall (z in [-48, -18])
        if (-48.0..=-18.0).contains(&z) {
            return SurfaceId::TiltBank;
        }
        // Station 6b: Wet Skidpad -> Tarmac Finish Brake Box (z in [-15, -6] wet transition, [-6, 12] tarmac)
        if (-15.0..=-7.0).contains(&z) {
            return SurfaceId::OilSlick;
        }
        return SurfaceId::DryTarmac;
    }

    // --- INNER FREE-ROAM COMPARISON LANES & CENTER TABLETOP ---
    if x.abs() <= 6.5 && (-66.0..=-46.0).contains(&z) {
        return SurfaceId::JumpRamp;
    }
    if (-18.0..=-0.5).contains(&x) && (-76.0..=-6.0).contains(&z) {
        return SurfaceId::DryTarmac;
    }
    if (0.5..=18.0).contains(&x) && (-76.0..=-6.0).contains(&z) {
        return SurfaceId::OilSlick;
    }
    SurfaceId::DirtApron
}

fn raw_height(x: f32, z: f32) -> f32 {
    let mut h = 0.0_f32;

    // --- OUTER 6-STATION PROVING CIRCUIT OBSTACLES ---

    // Station 1 (East Leg, x in [23, 37], z in [-22, -2]):
    // Alternating Diagonal Frame-Twist Moguls (left & right mounds 180 deg out of phase!)
    if (23.0..=37.0).contains(&x) && (-22.5..=-1.5).contains(&z) {
        let z_env = smooth_window(z, -22.5, -20.5, -3.5, -1.5);
        let left_lobe = smooth_window(x, 24.0, 25.8, 29.0, 30.3);
        let right_lobe = smooth_window(x, 29.7, 31.0, 34.2, 36.0);
        let k = std::f32::consts::PI / 3.8; // 3.8m mogul period
        let s_left = (k * (z + 2.0)).sin();
        let s_right = (k * (z + 2.0) + std::f32::consts::FRAC_PI_2).sin();
        let mogul = 0.23 * (left_lobe * s_left * s_left + right_lobe * s_right * s_right);
        h = h.max(mogul * z_env);
    }

    // Station 2 (East Leg, x in [22.5, 37.5], z in [-57, -25]):
    // 13-deg Split-Mu Gradeability Hill (rises 3.2m over 15m) + 0.27m Crest Breakover Step Ledge!
    if (22.5..=37.5).contains(&x) && (-57.0..=-25.0).contains(&z) {
        let x_fade = smooth_window(x, 22.5, 24.2, 35.8, 37.5);
        let hill = if z > -40.0 {
            let t = ((-25.0 - z) / 15.0).clamp(0.0, 1.0);
            3.20 * t * t * (3.0 - 2.0 * t)
        } else if z >= -47.0 {
            3.20
        } else {
            let t = ((z - (-57.0)) / 10.0).clamp(0.0, 1.0);
            3.20 * t * t * (3.0 - 2.0 * t)
        };
        // Crisp 0.27m rock/curb breakover step across the crest plateau (z in [-45.6, -42.4]):
        // Low-clearance street cars (~0.20m) scrape their belly; high-clearance 4x4s step cleanly over!
        let step_ledge = if (-46.0..=-42.0).contains(&z) {
            0.27 * smooth_window(z, -46.0, -45.45, -42.55, -42.0)
        } else {
            0.0
        };
        h = h.max((hill + step_ledge) * x_fade);
    }

    // Station 3 (East Leg, x in [23.2, 36.8], z in [-80.5, -58.5]):
    // High-Speed Proving Tabletop Jump (8.0m smooth takeoff -> 6.0m level deck > all wheelbases -> 8.0m landing slope)
    if (23.2..=36.8).contains(&x) && (-80.5..=-58.5).contains(&z) {
        let x_fade = smooth_window(x, 23.2, 24.6, 35.4, 36.8);
        let jump = if z > -66.5 {
            let t = ((-58.5 - z) / 8.0).clamp(0.0, 1.0);
            1.12 * t * t * (3.0 - 2.0 * t)
        } else if z >= -72.5 {
            1.12
        } else {
            let t = ((z - (-80.5)) / 8.0).clamp(0.0, 1.0);
            1.12 * t * t * (3.0 - 2.0 * t)
        };
        h = h.max(jump * x_fade);
    }

    // Station 4 (North 180-deg Banked Carousel, center (0, -88), r in [22.5, 38.0], z <= -86.0):
    if z <= -86.0 {
        let z_blend = smoothstep(-86.0, -90.0, z);
        let dz = z - (-88.0);
        let r = (x * x + dz * dz).sqrt();
        if (23.0..=39.0).contains(&r) {
            let r_outer = smooth_window(r, 23.0, 36.8, 38.2, 39.5);
            let bank_t = ((r - 24.0) / 13.0).clamp(0.0, 1.0);
            let bank_h = 1.75 * bank_t * bank_t;
            h = h.max(bank_h * z_blend * r_outer);
        }
    }

    // Station 6a (West Return Leg, x in [-42.0, -23.0], z in [-49.0, -17.0]):
    // 17-deg Transverse Cross-Slope Camber Wall (rises smoothly toward x = -36 with a rounded outer safety shoulder, no cliff!)
    if (-43.0..=-23.0).contains(&x) && (-49.0..=-17.0).contains(&z) {
        let z_fade = smooth_window(z, -49.0, -43.0, -23.0, -17.0);
        let x_outer_fade = 1.0 - smoothstep(-37.0, -42.5, x);
        let bank_t = ((-23.0 - x) / 14.0).clamp(0.0, 1.0);
        // tan(17 deg) ~= 0.306 -> stresses dynamic roll & 3D tire shoulder camber without cliff-dropping wide trucks
        let bank_h = (bank_t * 14.0 * 0.306).min(3.4);
        h = h.max(bank_h * z_fade * x_outer_fade);
    }

    // --- INNER FREE-ROAM CENTER TABLETOP JUMP (|x| <= 6.8, -66 <= z <= -46) ---
    if x.abs() <= 6.8 && (-66.0..=-46.0).contains(&z) {
        let x_fade = smooth_window(x, -6.8, -5.8, 5.8, 6.8);
        let ramp = if z > -53.0 {
            let t = ((-46.0 - z) / 7.0).clamp(0.0, 1.0);
            1.65 * t * t * (3.0 - 2.0 * t)
        } else if z >= -58.0 {
            1.65
        } else {
            let t = ((z - (-66.0)) / 8.0).clamp(0.0, 1.0);
            1.65 * t * t * (3.0 - 2.0 * t)
        };
        h = h.max(ramp * x_fade);
    }

    // Perimeter arena bowl berm outside [-50..50] x [-114..18]
    let over_x = (x.abs() - 50.0).max(0.0);
    let over_z = ((z + 48.0).abs() - 66.0).max(0.0);
    let rim = (over_x * over_x + over_z * over_z).sqrt();
    if rim > 0.0 {
        h += (rim * 0.42).min(6.5);
    }

    h
}

#[inline]
fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[inline]
fn smooth_window(x: f32, a0: f32, a1: f32, b0: f32, b1: f32) -> f32 {
    smoothstep(a0, a1, x) * (1.0 - smoothstep(b0, b1, x))
}
