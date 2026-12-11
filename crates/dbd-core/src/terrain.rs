use crate::math::Vec3;
use serde::{Deserialize, Serialize};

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
            SurfaceId::OilSlick => 0.23, // low-grip cyan oil/ice skidpad for P03 braking & drift tests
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
            SurfaceId::OilSlick => "SLICK OIL PAD",
            SurfaceId::TiltBank => "26° TILT WALL",
            SurfaceId::CurbSteps => "CURB WASHBOARD",
            SurfaceId::JumpRamp => "JUMP RAMP",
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

/// Analytic arcade proving yard so collision & WebGL2 procedural mesh match 1:1.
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
    if x.abs() <= 6.0 && (-6.0..=6.0).contains(&z) {
        return SurfaceId::ServiceBay;
    }
    // Left transverse 26-degree tilt bank: x in [-34, -20], z in [-52, -10]
    if (-34.0..=-20.0).contains(&x) && (-52.0..=-10.0).contains(&z) {
        return SurfaceId::TiltBank;
    }
    // Right curb washboard & gap logs: x in [20, 34], z in [-44, -10]
    if (20.0..=34.0).contains(&x) && (-44.0..=-10.0).contains(&z) {
        return SurfaceId::CurbSteps;
    }
    // Center tabletop jump ramp: x in [-6.5, 6.5], z in [-66, -46]
    if x.abs() <= 6.5 && (-66.0..=-46.0).contains(&z) {
        return SurfaceId::JumpRamp;
    }
    // Parallel P03 comparison lanes ahead of the bay:
    // Left lane: Dry Tarmac (x in [-18, -1]), Right lane: Cyan Oil/Ice Skidpad (x in [1, 18])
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

    // 1. Transverse side-slope bank on the left (-34 <= x <= -20, -52 <= z <= -10)
    // Smooth entry/exit along z, up to 26 deg transverse slope rising toward x = -34
    if (-35.0..=-20.0).contains(&x) && (-54.0..=-8.0).contains(&z) {
        let z_fade = smooth_window(z, -54.0, -47.0, -15.0, -8.0);
        let bank_t = ((-20.0 - x) / 14.0).clamp(0.0, 1.0);
        // tan(26 deg) ~= 0.4877 -> max height ~6.8 m at outer wall, capped smoothly at 3.8 m deck
        let bank_h = (bank_t * 14.0 * 0.487).min(3.8);
        h = h.max(bank_h * z_fade);
    }

    // 2. Curb washboard & track-bridge step course on the right (20 <= x <= 34, -44 <= z <= -10)
    if (20.0..=34.0).contains(&x) && (-44.0..=-10.0).contains(&z) {
        let x_fade = smooth_window(x, 20.0, 21.2, 32.8, 34.0);
        // Repeating crisp low-poly step blocks every 2.8m (0.20m to 0.30m tall)
        let local_z = -10.0 - z;
        let idx = (local_z / 2.8).floor() as i32;
        let frac = (local_z % 2.8) / 2.8;
        if (0.18..=0.58).contains(&frac) {
            let step_h = if idx % 2 == 0 { 0.18 } else { 0.28 };
            // Slight bevel over 8cm so polygonal edges remain deterministic
            let plateau = smooth_window(frac, 0.18, 0.22, 0.54, 0.58);
            h = h.max(step_h * plateau * x_fade);
        }
    }

    // 3. Center arcade tabletop jump ramp (|x| <= 6.5, -66 <= z <= -46)
    if x.abs() <= 6.8 && (-66.0..=-46.0).contains(&z) {
        let x_fade = smooth_window(x, -6.8, -5.8, 5.8, 6.8);
        let ramp = if z > -53.0 {
            // Take-off ramp: 7m run rising smoothly to 1.65m
            let t = ((-46.0 - z) / 7.0).clamp(0.0, 1.0);
            1.65 * t * t * (3.0 - 2.0 * t)
        } else if z >= -58.0 {
            // 5m tabletop deck
            1.65
        } else {
            // 8m landing down-slope
            let t = ((z - (-66.0)) / 8.0).clamp(0.0, 1.0);
            1.65 * t * t * (3.0 - 2.0 * t)
        };
        h = h.max(ramp * x_fade);
    }

    // 4. Perimeter arena bowl berm so wild rigs bank back in instead of falling off the world
    let over_x = (x.abs() - 46.0).max(0.0);
    let over_z = ((z + 30.0).abs() - 56.0).max(0.0);
    let rim = (over_x * over_x + over_z * over_z).sqrt();
    if rim > 0.0 {
        h += (rim * 0.38).min(6.0);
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
