use crate::math::Vec3;
use serde::{Deserialize, Serialize};

pub const LATTICE_STEP: f32 = 0.25;
pub const SCHEMA_VERSION: u32 = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MountKind {
    Cab,
    Motor,
    Weight,
    Armor,
    Floodlight,
    RadarCam,
    Winch,
    DeckhandBerth,
}

impl MountKind {
    pub fn mass_kg(self) -> f32 {
        match self {
            MountKind::Cab => 420.0,
            MountKind::Motor => 160.0,
            MountKind::Weight => 200.0,
            MountKind::Armor => 45.0,
            MountKind::Floodlight => 12.0,
            MountKind::RadarCam => 18.0,
            MountKind::Winch => 36.0,
            MountKind::DeckhandBerth => 72.0,
        }
    }

    /// Electrical power draw [kW] from the engine alternator budget (0 for passive mass/armor).
    pub fn power_draw_kw(self) -> f32 {
        match self {
            MountKind::Cab => 6.0, // Biostasis pod life-support & dash CRT baseline draw
            MountKind::Floodlight => 4.5,
            MountKind::RadarCam => 8.0,
            MountKind::Winch => 3.0,
            MountKind::DeckhandBerth => 1.5, // Heated jump-seat suit comms tether
            _ => 0.0,
        }
    }

    /// Full XYZ cuboid dimensions in metres.
    pub fn dimensions_m(self) -> Vec3 {
        match self {
            MountKind::Cab => Vec3::new(1.25, 1.15, 1.35),
            MountKind::Motor => Vec3::new(0.65, 0.55, 0.75),
            MountKind::Weight => Vec3::new(0.60, 0.40, 0.60),
            MountKind::Armor => Vec3::new(0.50, 0.50, 0.08),
            MountKind::Floodlight => Vec3::new(0.26, 0.22, 0.22),
            MountKind::RadarCam => Vec3::new(0.32, 0.36, 0.32),
            MountKind::Winch => Vec3::new(0.46, 0.26, 0.30),
            MountKind::DeckhandBerth => Vec3::new(0.42, 0.54, 0.44),
        }
    }

    /// Vertical center offset above the attached frame node so parts sit ON the frame cleanly.
    pub fn local_offset(self) -> Vec3 {
        match self {
            MountKind::Cab => Vec3::new(0.0, 0.52, 0.0),
            MountKind::Motor => Vec3::new(0.0, 0.24, 0.0),
            MountKind::Weight => Vec3::new(0.0, 0.20, 0.0),
            MountKind::Armor => Vec3::ZERO,
            MountKind::Floodlight => Vec3::new(0.0, 0.14, 0.0),
            MountKind::RadarCam => Vec3::new(0.0, 0.22, 0.0),
            MountKind::Winch => Vec3::new(0.0, 0.08, 0.0),
            MountKind::DeckhandBerth => Vec3::new(0.0, 0.26, 0.0),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WheelSize {
    Small,
    Standard,
    Monster,
}

impl WheelSize {
    pub fn radius_m(self) -> f32 {
        match self {
            WheelSize::Small => 0.28,
            WheelSize::Standard => 0.42,
            WheelSize::Monster => 0.70,
        }
    }

    pub fn width_m(self) -> f32 {
        match self {
            WheelSize::Small => 0.22,
            WheelSize::Standard => 0.32,
            WheelSize::Monster => 0.54,
        }
    }

    pub fn mass_kg(self) -> f32 {
        match self {
            WheelSize::Small => 18.0,
            WheelSize::Standard => 30.0,
            WheelSize::Monster => 62.0,
        }
    }

    pub fn rotational_inertia(self) -> f32 {
        // Thick-walled tire+rim cylinder approximation: I = 0.62 * m * r^2
        let r = self.radius_m();
        0.62 * self.mass_kg() * r * r
    }

    pub fn rest_travel_m(self) -> f32 {
        match self {
            WheelSize::Small => 0.34,
            WheelSize::Standard => 0.46,
            WheelSize::Monster => 0.62,
        }
    }

    pub fn spring_k(self) -> f32 {
        match self {
            WheelSize::Small => 26_000.0,
            WheelSize::Standard => 32_000.0,
            WheelSize::Monster => 40_000.0,
        }
    }

    pub fn damper_c_bump(self) -> f32 {
        match self {
            WheelSize::Small => 2_100.0,
            WheelSize::Standard => 2_600.0,
            WheelSize::Monster => 3_400.0,
        }
    }

    pub fn damper_c_rebound(self) -> f32 {
        // Real off-road shock ratio: ~2.3x rebound vs compression prevents pogo bounce!
        self.damper_c_bump() * 2.3
    }

    pub fn nominal_load_n(self) -> f32 {
        match self {
            WheelSize::Small => 2_200.0,
            WheelSize::Standard => 3_200.0,
            WheelSize::Monster => 4_800.0,
        }
    }

    pub fn polygon_sides(self) -> usize {
        16
    }

    pub fn cycle_next(self) -> Self {
        match self {
            WheelSize::Small => WheelSize::Standard,
            WheelSize::Standard => WheelSize::Monster,
            WheelSize::Monster => WheelSize::Small,
        }
    }
}

/// 3D Tire Carcass Model (Pneumatic air-spring radial compliance vs. high-stiffness Solid Rubber/Rim).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum TireKind {
    #[default]
    Pneumatic,
    Solid,
}

impl TireKind {
    /// Unsprung radial carcass stiffness K_t [N/m] in series with suspension spring K_s.
    pub fn radial_stiffness(self) -> f32 {
        match self {
            TireKind::Pneumatic => 135_000.0,
            TireKind::Solid => 460_000.0,
        }
    }

    pub fn grip_multiplier(self) -> f32 {
        match self {
            TireKind::Pneumatic => 1.04,
            TireKind::Solid => 0.89,
        }
    }

    /// Dugoff longitudinal & lateral bristle stiffness scaling relative to normal load.
    pub fn cornering_stiffness_factor(self) -> (f32, f32) {
        match self {
            // (Cx / Fz, Cy / Fz): pneumatic builds slip progressively; solid snaps sharper
            TireKind::Pneumatic => (11.5, 9.8),
            TireKind::Solid => (16.5, 13.5),
        }
    }

    pub fn relaxation_length_m(self) -> (f32, f32) {
        match self {
            TireKind::Pneumatic => (0.22, 0.28),
            TireKind::Solid => (0.09, 0.12),
        }
    }

    /// How strongly high-frequency curb impacts transmit shock into the steel frame beams!
    pub fn shock_transmission(self) -> f32 {
        match self {
            TireKind::Pneumatic => 0.55,
            TireKind::Solid => 1.35,
        }
    }

    pub fn cycle_next(self) -> Self {
        match self {
            TireKind::Pneumatic => TireKind::Solid,
            TireKind::Solid => TireKind::Pneumatic,
        }
    }
}

/// 3D Suspension Linkage Kinematics & Cross-Wheel Coupling.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SuspensionKind {
    /// Independent progressive coilover + digressive bump/rebound shock
    #[default]
    Coilover,
    /// Pivoting trailing swing-arm: anti-squat on throttle, dynamic camber on travel, softer bump eating
    TrailingArm,
    /// Solid Live Axle + Anti-Roll Bar coupling left & right paired wheels
    LiveAxle,
}

impl SuspensionKind {
    pub fn cycle_next(self) -> Self {
        match self {
            SuspensionKind::Coilover => SuspensionKind::TrailingArm,
            SuspensionKind::TrailingArm => SuspensionKind::LiveAxle,
            SuspensionKind::LiveAxle => SuspensionKind::Coilover,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            SuspensionKind::Coilover => "COILOVER",
            SuspensionKind::TrailingArm => "TRAILING ARM",
            SuspensionKind::LiveAxle => "LIVE AXLE + ARB",
        }
    }
}

/// Drivetrain Differential behavior across driven wheels on an axle / motor chain group.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum DiffKind {
    /// Equal torque split -> vents power out a spinning wheel on slick oil/airborne wheel!
    Open,
    /// Arcade-friendly clutch-pack LSD (biases up to 3.5:1 torque to the gripping wheel)
    #[default]
    LimitedSlip,
    /// Welded punk-scrap spool -> locks left/right wheel speeds together (claws out of ice, understeers on tarmac)
    Locked,
}

/// Real-math -> Arcade-fun live tuning knobs persisted with the blueprint!
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PhysicsTuning {
    pub diff: DiffKind,
    /// Multiplier on suspension spring stiffness [0.4 .. 2.2]
    pub spring_scale: f32,
    /// Multiplier on damper forces [0.4 .. 2.2]
    pub damping_scale: f32,
    /// Arcade multiplier on Dugoff tire peak friction [0.5 .. 1.8]
    pub grip_scale: f32,
    /// Enable 3D co-rotational Euler-Bernoulli / axial truss frame flex & stress
    pub frame_flex: bool,
    /// Enable permanent plastic frame bending & weld snapping past ultimate stress
    pub allow_fracture: bool,
    /// Multiplier on steel tube yield/break strength [0.35 = fragile scrap .. 3.0 = tank steel]
    pub weld_toughness: f32,
}

impl Default for PhysicsTuning {
    fn default() -> Self {
        Self {
            diff: DiffKind::LimitedSlip,
            spring_scale: 1.0,
            damping_scale: 1.0,
            grip_scale: 1.08,
            frame_flex: true,
            allow_fracture: true,
            weld_toughness: 1.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CockpitModule {
    Workbench,
    RadarHex,
    BiostasisPod,
    PanicBox,
    Empty,
}

impl CockpitModule {
    pub fn label(self) -> &'static str {
        match self {
            CockpitModule::Workbench => "1:10 HOLO-BENCH",
            CockpitModule::RadarHex => "COMPROMISE HEX CRT",
            CockpitModule::BiostasisPod => "BIOSTASIS TANK",
            CockpitModule::PanicBox => "BAY / QUICKLOAD BOX",
            CockpitModule::Empty => "EMPTY RAIL MOUNT",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CockpitLayout {
    pub slots: [CockpitModule; 5],
}

impl Default for CockpitLayout {
    fn default() -> Self {
        Self {
            slots: [
                CockpitModule::BiostasisPod,
                CockpitModule::RadarHex,
                CockpitModule::Workbench,
                CockpitModule::PanicBox,
                CockpitModule::Empty,
            ],
        }
    }
}

impl CockpitLayout {
    pub const SLOT_NAMES: [&'static str; 5] = [
        "LEFT BULKHEAD",
        "LEFT DASH",
        "CENTER CONSOLE",
        "RIGHT DASH",
        "OVERHEAD RAIL",
    ];

    pub fn swap_slots(&mut self, a: usize, b: usize) {
        if a < 5 && b < 5 {
            self.slots.swap(a, b);
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrameNode {
    pub id: u32,
    pub pos: [f32; 3],
}

impl FrameNode {
    pub fn vec(&self) -> Vec3 {
        Vec3::from_array(self.pos)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FrameStrut {
    pub id: u32,
    pub a: u32,
    pub b: u32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartMount {
    pub id: u32,
    pub node_id: u32,
    pub kind: MountKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dims_override: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_override_kg: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offset_override: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub power_scale: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub alternator_kw: Option<f32>,
}

impl PartMount {
    pub fn simple(id: u32, node_id: u32, kind: MountKind) -> Self {
        Self {
            id,
            node_id,
            kind,
            dims_override: None,
            mass_override_kg: None,
            offset_override: None,
            power_scale: None,
            alternator_kw: None,
        }
    }

    pub fn effective_mass_kg(&self) -> f32 {
        self.mass_override_kg.unwrap_or_else(|| self.kind.mass_kg())
    }

    pub fn effective_dims_m(&self) -> Vec3 {
        self.dims_override
            .map(Vec3::from_array)
            .unwrap_or_else(|| self.kind.dimensions_m())
    }

    pub fn effective_offset(&self) -> Vec3 {
        self.offset_override
            .map(Vec3::from_array)
            .unwrap_or_else(|| self.kind.local_offset())
    }

    pub fn effective_power_scale(&self) -> f32 {
        self.power_scale.unwrap_or(1.0)
    }

    pub fn generated_kw(&self) -> f32 {
        if self.kind == MountKind::Motor {
            self.alternator_kw.unwrap_or(28.0)
        } else {
            0.0
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WheelMount {
    pub id: u32,
    pub node_id: u32,
    pub size: WheelSize,
    #[serde(default)]
    pub tire: TireKind,
    #[serde(default)]
    pub suspension: SuspensionKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub custom_radius_m: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub custom_width_m: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hub_lateral_offset_m: Option<f32>,
}

impl WheelMount {
    pub fn preset(
        id: u32,
        node_id: u32,
        size: WheelSize,
        tire: TireKind,
        suspension: SuspensionKind,
    ) -> Self {
        Self {
            id,
            node_id,
            size,
            tire,
            suspension,
            custom_radius_m: None,
            custom_width_m: None,
            hub_lateral_offset_m: None,
        }
    }

    pub fn lateral_offset_m(&self) -> f32 {
        self.hub_lateral_offset_m.unwrap_or(0.0)
    }

    pub fn radius_m(&self) -> f32 {
        self.custom_radius_m
            .unwrap_or_else(|| self.size.radius_m())
            .clamp(0.20, 0.90)
    }

    pub fn width_m(&self) -> f32 {
        self.custom_width_m
            .unwrap_or_else(|| self.size.width_m())
            .clamp(0.14, 0.72)
    }

    pub fn mass_kg(&self) -> f32 {
        if self.custom_radius_m.is_none() && self.custom_width_m.is_none() {
            return self.size.mass_kg();
        }
        let r = self.radius_m();
        let w = self.width_m();
        let ref_vol = 0.42 * 0.42 * 0.32;
        (30.0 * ((r * r * w) / ref_vol).powf(0.82)).clamp(12.0, 95.0)
    }

    pub fn rotational_inertia(&self) -> f32 {
        let r = self.radius_m();
        0.62 * self.mass_kg() * r * r
    }

    pub fn rest_travel_m(&self) -> f32 {
        if self.custom_radius_m.is_none() {
            return self.size.rest_travel_m();
        }
        // Scale raycast suspension stroke smoothly with continuous wheel radius!
        (0.14 + 0.72 * self.radius_m()).clamp(0.26, 0.78)
    }

    pub fn spring_k(&self) -> f32 {
        if self.custom_radius_m.is_none() && self.custom_width_m.is_none() {
            return self.size.spring_k();
        }
        let t = ((self.radius_m() - 0.28) / (0.70 - 0.28)).clamp(0.0, 1.3);
        26_000.0 + 14_000.0 * t
    }

    pub fn damper_c_bump(&self) -> f32 {
        if self.custom_radius_m.is_none() && self.custom_width_m.is_none() {
            return self.size.damper_c_bump();
        }
        let t = ((self.radius_m() - 0.28) / (0.70 - 0.28)).clamp(0.0, 1.3);
        2_100.0 + 1_300.0 * t
    }

    pub fn damper_c_rebound(&self) -> f32 {
        self.damper_c_bump() * 2.3
    }

    pub fn nominal_load_n(&self) -> f32 {
        if self.custom_radius_m.is_none() && self.custom_width_m.is_none() {
            return self.size.nominal_load_n();
        }
        let area_ratio = (self.radius_m() * self.width_m()) / (0.42 * 0.32);
        (3_200.0 * area_ratio.powf(0.75)).clamp(1_800.0, 6_800.0)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DriveChain {
    pub motor_id: u32,
    pub wheel_id: u32,
    pub reversed: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SteerRod {
    pub wheel_id: u32,
    pub inverted: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrackLoop {
    pub id: u32,
    pub wheel_ids: Vec<u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Blueprint {
    pub schema_version: u32,
    pub name: String,
    pub symmetry_x: bool,
    pub nodes: Vec<FrameNode>,
    pub struts: Vec<FrameStrut>,
    pub mounts: Vec<PartMount>,
    pub wheels: Vec<WheelMount>,
    pub chains: Vec<DriveChain>,
    pub steer_rods: Vec<SteerRod>,
    pub tracks: Vec<TrackLoop>,
    #[serde(default)]
    pub cockpit: CockpitLayout,
    #[serde(default)]
    pub tuning: PhysicsTuning,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grid_spec: Option<crate::grid_compiler::GridBlueprint>,
}

impl Blueprint {
    pub fn next_id(&self) -> u32 {
        let max_n = self.nodes.iter().map(|n| n.id).max().unwrap_or(0);
        let max_s = self.struts.iter().map(|s| s.id).max().unwrap_or(0);
        let max_m = self.mounts.iter().map(|m| m.id).max().unwrap_or(0);
        let max_w = self.wheels.iter().map(|w| w.id).max().unwrap_or(0);
        let max_t = self.tracks.iter().map(|t| t.id).max().unwrap_or(0);
        max_n.max(max_s).max(max_m).max(max_w).max(max_t) + 1
    }

    pub fn node_pos(&self, id: u32) -> Option<Vec3> {
        self.nodes.iter().find(|n| n.id == id).map(FrameNode::vec)
    }

    pub fn cab_mount(&self) -> Option<&PartMount> {
        self.mounts.iter().find(|m| m.kind == MountKind::Cab)
    }

    pub fn cab_eye_local(&self) -> Vec3 {
        if let Some(cab) = self.cab_mount() {
            if let Some(np) = self.node_pos(cab.node_id) {
                return np + cab.effective_offset() + Vec3::new(0.0, 0.24, -0.10);
            }
        }
        Vec3::new(0.0, 1.35, -0.10)
    }

    pub fn cab_center_local(&self) -> Vec3 {
        if let Some(cab) = self.cab_mount() {
            if let Some(np) = self.node_pos(cab.node_id) {
                return np + cab.effective_offset();
            }
        }
        Vec3::new(0.0, 1.10, 0.0)
    }

    pub fn is_wheel_in_track(&self, wheel_id: u32) -> bool {
        self.tracks.iter().any(|t| t.wheel_ids.contains(&wheel_id))
    }

    pub fn find_mirror_node(&self, node_id: u32) -> Option<u32> {
        let p = self.node_pos(node_id)?;
        if p.x.abs() < 0.12 {
            return None;
        }
        let target = Vec3::new(-p.x, p.y, p.z);
        self.nodes
            .iter()
            .find(|n| n.id != node_id && (n.vec() - target).length() < 0.08)
            .map(|n| n.id)
    }

    pub fn find_node_near(&self, pos: Vec3, tol: f32) -> Option<u32> {
        self.nodes
            .iter()
            .find(|n| (n.vec() - pos).length() <= tol)
            .map(|n| n.id)
    }

    pub fn validate_for_drive(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        let cab_count = self.mounts.iter().filter(|m| m.kind == MountKind::Cab).count();
        if cab_count == 0 {
            errs.push("Missing Biostasis Cab — drop your cockpit onto a frame node.".into());
        } else if cab_count > 1 {
            errs.push("Only one Biostasis Cab is supported per chassis.".into());
        }
        if self.nodes.is_empty() {
            errs.push("Frame has no nodes.".into());
        }
        for n in &self.nodes {
            if !n.vec().is_finite() {
                errs.push(format!("Node {} has non-finite coordinates.", n.id));
            }
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }

    pub fn move_node(&mut self, node_id: u32, new_pos: Vec3) {
        let snapped = Vec3::new(
            new_pos.x.clamp(-3.5, 3.5),
            new_pos.y.clamp(0.25, 3.5),
            new_pos.z.clamp(-4.5, 4.5),
        )
        .snap_lattice(LATTICE_STEP);

        let mirror_id = if self.symmetry_x {
            self.find_mirror_node(node_id)
        } else {
            None
        };

        if let Some(n) = self.nodes.iter_mut().find(|n| n.id == node_id) {
            n.pos = snapped.to_array();
        }
        if let Some(mid) = mirror_id {
            let mirrored = Vec3::new(-snapped.x, snapped.y, snapped.z);
            if (mirrored - snapped).length() > 0.12 {
                if let Some(mn) = self.nodes.iter_mut().find(|n| n.id == mid) {
                    mn.pos = mirrored.to_array();
                }
            }
        }
    }

    pub fn extrude_strut(&mut self, from_node: u32, target_pos: Vec3) -> u32 {
        let snapped = Vec3::new(
            target_pos.x.clamp(-3.5, 3.5),
            target_pos.y.clamp(0.25, 3.5),
            target_pos.z.clamp(-4.5, 4.5),
        )
        .snap_lattice(LATTICE_STEP);

        let mirror_from = if self.symmetry_x {
            self.find_mirror_node(from_node).or(Some(from_node))
        } else {
            None
        };

        let to_id = if let Some(existing) = self.find_node_near(snapped, 0.08) {
            existing
        } else {
            let id = self.next_id();
            self.nodes.push(FrameNode {
                id,
                pos: snapped.to_array(),
            });
            id
        };
        self.add_strut_unique(from_node, to_id);

        if self.symmetry_x && snapped.x.abs() >= 0.12 {
            let m_pos = Vec3::new(-snapped.x, snapped.y, snapped.z);
            let m_to = if let Some(existing) = self.find_node_near(m_pos, 0.08) {
                existing
            } else {
                let id = self.next_id();
                self.nodes.push(FrameNode {
                    id,
                    pos: m_pos.to_array(),
                });
                id
            };
            if let Some(mf) = mirror_from {
                self.add_strut_unique(mf, m_to);
            }
        }
        to_id
    }

    pub fn add_strut_unique(&mut self, a: u32, b: u32) {
        if a == b {
            return;
        }
        let exists = self
            .struts
            .iter()
            .any(|s| (s.a == a && s.b == b) || (s.a == b && s.b == a));
        if !exists {
            let id = self.next_id();
            self.struts.push(FrameStrut { id, a, b });
        }
    }

    pub fn place_mount(&mut self, node_id: u32, kind: MountKind) {
        if self.node_pos(node_id).is_none() {
            return;
        }
        if kind == MountKind::Cab {
            self.mounts
                .retain(|m| m.node_id != node_id || m.kind == MountKind::Cab);
            if let Some(cab) = self.mounts.iter_mut().find(|m| m.kind == MountKind::Cab) {
                cab.node_id = node_id;
            } else {
                let id = self.next_id();
                self.mounts.push(PartMount::simple(id, node_id, kind));
            }
            return;
        }

        let targets = self.symmetric_node_pair(node_id);
        let already_same = self
            .mounts
            .iter()
            .any(|m| m.node_id == node_id && m.kind == kind);

        for tid in targets {
            let removed_ids: Vec<u32> = self
                .mounts
                .iter()
                .filter(|m| m.node_id == tid && m.kind != MountKind::Cab)
                .map(|m| m.id)
                .collect();
            self.mounts
                .retain(|m| !(m.node_id == tid && m.kind != MountKind::Cab));
            for rid in removed_ids {
                self.chains.retain(|c| c.motor_id != rid);
            }
            if !already_same
                && !self
                    .mounts
                    .iter()
                    .any(|m| m.node_id == tid && m.kind == MountKind::Cab)
            {
                let id = self.next_id();
                self.mounts.push(PartMount::simple(id, tid, kind));
            }
        }
    }

    pub fn place_or_cycle_wheel(&mut self, node_id: u32, preferred_size: Option<WheelSize>) {
        if self.node_pos(node_id).is_none() {
            return;
        }
        let targets = self.symmetric_node_pair(node_id);
        if let Some(existing) = self.wheels.iter().find(|w| w.node_id == node_id).cloned() {
            let next_size = preferred_size.unwrap_or_else(|| existing.size.cycle_next());
            if preferred_size == Some(existing.size) {
                for tid in targets {
                    self.remove_wheel_at_node(tid);
                }
            } else {
                for tid in targets {
                    if let Some(w) = self.wheels.iter_mut().find(|w| w.node_id == tid) {
                        w.size = next_size;
                    }
                }
            }
        } else {
            let size = preferred_size.unwrap_or(WheelSize::Standard);
            for tid in targets {
                let id = self.next_id();
                self.wheels.push(WheelMount {
                    id,
                    node_id: tid,
                    size,
                    tire: TireKind::Pneumatic,
                    suspension: SuspensionKind::Coilover,
                    custom_radius_m: None,
                    custom_width_m: None,
                    hub_lateral_offset_m: None,
                });
            }
        }
    }

    pub fn cycle_wheel_suspension(&mut self, wheel_id: u32) {
        let Some(cur) = self.wheels.iter().find(|w| w.id == wheel_id).map(|w| w.suspension) else {
            return;
        };
        let next = cur.cycle_next();
        for wid in self.symmetric_wheel_pair(wheel_id) {
            if let Some(w) = self.wheels.iter_mut().find(|w| w.id == wid) {
                w.suspension = next;
            }
        }
    }

    pub fn cycle_wheel_tire(&mut self, wheel_id: u32) {
        let Some(cur) = self.wheels.iter().find(|w| w.id == wheel_id).map(|w| w.tire) else {
            return;
        };
        let next = cur.cycle_next();
        for wid in self.symmetric_wheel_pair(wheel_id) {
            if let Some(w) = self.wheels.iter_mut().find(|w| w.id == wid) {
                w.tire = next;
            }
        }
    }

    fn remove_wheel_at_node(&mut self, node_id: u32) {
        let wids: Vec<u32> = self
            .wheels
            .iter()
            .filter(|w| w.node_id == node_id)
            .map(|w| w.id)
            .collect();
        self.wheels.retain(|w| w.node_id != node_id);
        for wid in wids {
            self.chains.retain(|c| c.wheel_id != wid);
            self.steer_rods.retain(|s| s.wheel_id != wid);
            for t in &mut self.tracks {
                t.wheel_ids.retain(|&x| x != wid);
            }
            self.tracks.retain(|t| t.wheel_ids.len() >= 2);
        }
    }

    pub fn toggle_drive_chain(&mut self, motor_id: u32, wheel_id: u32) {
        if !self
            .mounts
            .iter()
            .any(|m| m.id == motor_id && m.kind == MountKind::Motor)
            || !self.wheels.iter().any(|w| w.id == wheel_id)
        {
            return;
        }
        let wheel_pairs = self.symmetric_wheel_pair(wheel_id);
        let exists = self
            .chains
            .iter()
            .any(|c| c.motor_id == motor_id && c.wheel_id == wheel_id);
        for wid in wheel_pairs {
            let target_motor = self.matching_motor_for_wheel(motor_id, wid);
            if exists {
                self.chains
                    .retain(|c| !(c.motor_id == target_motor && c.wheel_id == wid));
            } else if !self
                .chains
                .iter()
                .any(|c| c.motor_id == target_motor && c.wheel_id == wid)
            {
                self.chains.push(DriveChain {
                    motor_id: target_motor,
                    wheel_id: wid,
                    reversed: false,
                });
            }
        }
    }

    fn matching_motor_for_wheel(&self, motor_id: u32, wheel_id: u32) -> u32 {
        if !self.symmetry_x {
            return motor_id;
        }
        let Some(motor) = self.mounts.iter().find(|m| m.id == motor_id) else {
            return motor_id;
        };
        let Some(m_pos) = self.node_pos(motor.node_id) else {
            return motor_id;
        };
        let Some(wheel) = self.wheels.iter().find(|w| w.id == wheel_id) else {
            return motor_id;
        };
        let Some(w_pos) = self.node_pos(wheel.node_id) else {
            return motor_id;
        };
        if m_pos.x.abs() > 0.12 && m_pos.x.signum() != w_pos.x.signum() {
            if let Some(mirror_node) = self.find_mirror_node(motor.node_id) {
                if let Some(mm) = self
                    .mounts
                    .iter()
                    .find(|m| m.node_id == mirror_node && m.kind == MountKind::Motor)
                {
                    return mm.id;
                }
            }
        }
        motor_id
    }

    pub fn toggle_steer_rod(&mut self, wheel_id: u32) {
        if self.is_wheel_in_track(wheel_id) {
            return;
        }
        let pairs = self.symmetric_wheel_pair(wheel_id);
        let current = self.steer_rods.iter().find(|s| s.wheel_id == wheel_id).cloned();
        for wid in pairs {
            self.steer_rods.retain(|s| s.wheel_id != wid);
            match current {
                None => self.steer_rods.push(SteerRod {
                    wheel_id: wid,
                    inverted: false,
                }),
                Some(ref s) if !s.inverted => self.steer_rods.push(SteerRod {
                    wheel_id: wid,
                    inverted: true,
                }),
                Some(_) => {}
            }
        }
    }

    pub fn toggle_track_belt(&mut self, wheel_a: u32, wheel_b: u32) {
        if wheel_a == wheel_b {
            return;
        }
        let (Some(wa), Some(wb)) = (
            self.wheels.iter().find(|w| w.id == wheel_a).cloned(),
            self.wheels.iter().find(|w| w.id == wheel_b).cloned(),
        ) else {
            return;
        };
        let (Some(pa), Some(pb)) = (self.node_pos(wa.node_id), self.node_pos(wb.node_id)) else {
            return;
        };
        if (pa.x - pb.x).abs() > 0.65 {
            return;
        }

        if let Some(existing_idx) = self
            .tracks
            .iter()
            .position(|t| t.wheel_ids.contains(&wheel_a) && t.wheel_ids.contains(&wheel_b))
        {
            self.tracks.remove(existing_idx);
            if self.symmetry_x {
                if let (Some(ma), Some(mb)) =
                    (self.mirror_wheel(wheel_a), self.mirror_wheel(wheel_b))
                {
                    self.tracks
                        .retain(|t| !(t.wheel_ids.contains(&ma) && t.wheel_ids.contains(&mb)));
                }
            }
            return;
        }

        self.wrap_side_track(pa.x, pa.z.min(pb.z) - 0.05, pa.z.max(pb.z) + 0.05);
        if self.symmetry_x && pa.x.abs() > 0.12 {
            self.wrap_side_track(-pa.x, pa.z.min(pb.z) - 0.05, pa.z.max(pb.z) + 0.05);
        }
    }

    fn wrap_side_track(&mut self, target_x: f32, z_min: f32, z_max: f32) {
        let mut side_wheels: Vec<(u32, f32)> = self
            .wheels
            .iter()
            .filter_map(|w| {
                let p = self.node_pos(w.node_id)?;
                if (p.x - target_x).abs() <= 0.55 && p.z >= z_min && p.z <= z_max {
                    Some((w.id, p.z))
                } else {
                    None
                }
            })
            .collect();
        if side_wheels.len() < 2 {
            return;
        }
        side_wheels.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));
        let ids: Vec<u32> = side_wheels.into_iter().map(|(id, _)| id).collect();

        self.tracks
            .retain(|t| !t.wheel_ids.iter().any(|wid| ids.contains(wid)));
        self.steer_rods.retain(|s| !ids.contains(&s.wheel_id));

        let id = self.next_id();
        self.tracks.push(TrackLoop { id, wheel_ids: ids });
    }

    pub fn delete_node_or_attachments(&mut self, node_id: u32) {
        if self
            .mounts
            .iter()
            .any(|m| m.node_id == node_id && m.kind == MountKind::Cab)
        {
            return;
        }
        let targets = self.symmetric_node_pair(node_id);
        for tid in targets {
            if self
                .mounts
                .iter()
                .any(|m| m.node_id == tid && m.kind == MountKind::Cab)
            {
                continue;
            }
            let had_wheel = self.wheels.iter().any(|w| w.node_id == tid);
            let had_mount = self.mounts.iter().any(|m| m.node_id == tid);
            if had_wheel || had_mount {
                self.remove_wheel_at_node(tid);
                let m_ids: Vec<u32> = self
                    .mounts
                    .iter()
                    .filter(|m| m.node_id == tid)
                    .map(|m| m.id)
                    .collect();
                self.mounts.retain(|m| m.node_id != tid);
                for mid in m_ids {
                    self.chains.retain(|c| c.motor_id != mid);
                }
            } else if self.nodes.len() > 2 {
                self.nodes.retain(|n| n.id != tid);
                self.struts.retain(|s| s.a != tid && s.b != tid);
            }
        }
    }

    fn symmetric_node_pair(&self, node_id: u32) -> Vec<u32> {
        let mut out = vec![node_id];
        if self.symmetry_x {
            if let Some(mid) = self.find_mirror_node(node_id) {
                if mid != node_id {
                    out.push(mid);
                }
            }
        }
        out
    }

    pub fn mirror_wheel(&self, wheel_id: u32) -> Option<u32> {
        let w = self.wheels.iter().find(|w| w.id == wheel_id)?;
        let np = self.node_pos(w.node_id)?;
        let hub = Vec3::new(np.x + w.lateral_offset_m(), np.y, np.z);
        if hub.x.abs() < 0.12 {
            return None;
        }
        let target = Vec3::new(-hub.x, hub.y, hub.z);
        self.wheels
            .iter()
            .find(|ow| {
                if ow.id == wheel_id {
                    return false;
                }
                if let Some(onp) = self.node_pos(ow.node_id) {
                    let ohub = Vec3::new(onp.x + ow.lateral_offset_m(), onp.y, onp.z);
                    (ohub - target).length() < 0.14
                } else {
                    false
                }
            })
            .map(|ow| ow.id)
    }

    fn symmetric_wheel_pair(&self, wheel_id: u32) -> Vec<u32> {
        let mut out = vec![wheel_id];
        if self.symmetry_x {
            if let Some(mw) = self.mirror_wheel(wheel_id) {
                if mw != wheel_id {
                    out.push(mw);
                }
            }
        }
        out
    }

    // --- Presets showcasing Triangulated Spaceframes, Live Axles, Trailing Arms, Tracks & Unbraced Cantilever Noodles ---

    pub fn preset_yard_skate() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Yard Skate".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 0.75, 0.25] },
                FrameNode { id: 2, pos: [0.0, 0.75, -1.00] },
                FrameNode { id: 3, pos: [0.0, 0.75, 1.50] },
                FrameNode { id: 4, pos: [-0.75, 0.75, -1.25] },
                FrameNode { id: 5, pos: [0.75, 0.75, -1.25] },
                FrameNode { id: 6, pos: [-0.75, 0.75, 1.50] },
                FrameNode { id: 7, pos: [0.75, 0.75, 1.50] },
                FrameNode { id: 8, pos: [0.0, 1.25, 0.25] }, // Roll-hoop crown for truss triangulation!
            ],
            struts: vec![
                FrameStrut { id: 10, a: 2, b: 1 },
                FrameStrut { id: 11, a: 1, b: 3 },
                FrameStrut { id: 12, a: 2, b: 4 },
                FrameStrut { id: 13, a: 2, b: 5 },
                FrameStrut { id: 14, a: 3, b: 6 },
                FrameStrut { id: 15, a: 3, b: 7 },
                FrameStrut { id: 16, a: 4, b: 6 },
                FrameStrut { id: 17, a: 5, b: 7 },
                // Triangulated spine kingpost truss + front/rear shock-tower ties so jumps don't snap outriggers!
                FrameStrut { id: 18, a: 1, b: 8 },
                FrameStrut { id: 19, a: 2, b: 8 },
                FrameStrut { id: 20, a: 3, b: 8 },
                FrameStrut { id: 40, a: 4, b: 5 },
                FrameStrut { id: 41, a: 6, b: 7 },
                FrameStrut { id: 42, a: 4, b: 8 },
                FrameStrut { id: 43, a: 5, b: 8 },
                FrameStrut { id: 44, a: 6, b: 8 },
                FrameStrut { id: 45, a: 7, b: 8 },
            ],
            mounts: vec![
                PartMount::simple(21, 1, MountKind::Cab),
                PartMount::simple(22, 2, MountKind::Motor),
            ],
            wheels: vec![
                WheelMount::preset(30, 4, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(31, 5, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(32, 6, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::TrailingArm),
                WheelMount::preset(33, 7, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::TrailingArm),
            ],
            chains: vec![
                DriveChain { motor_id: 22, wheel_id: 32, reversed: false },
                DriveChain { motor_id: 22, wheel_id: 33, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 30, inverted: false },
                SteerRod { wheel_id: 31, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning::default(),
            grid_spec: None,
        }
    }

    pub fn preset_stilt_tower() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Stilt-Walker Tower".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 2.50, -0.25] },
                FrameNode { id: 2, pos: [0.0, 1.50, 0.0] },
                FrameNode { id: 3, pos: [0.0, 2.75, 0.75] },
                FrameNode { id: 4, pos: [-0.50, 0.75, -1.00] },
                FrameNode { id: 5, pos: [0.50, 0.75, -1.00] },
                FrameNode { id: 6, pos: [-0.50, 0.75, 1.00] },
                FrameNode { id: 7, pos: [0.50, 0.75, 1.00] },
            ],
            struts: vec![
                FrameStrut { id: 10, a: 1, b: 2 },
                FrameStrut { id: 11, a: 1, b: 3 },
                FrameStrut { id: 12, a: 2, b: 3 },
                FrameStrut { id: 13, a: 2, b: 4 },
                FrameStrut { id: 14, a: 2, b: 5 },
                FrameStrut { id: 15, a: 2, b: 6 },
                FrameStrut { id: 16, a: 2, b: 7 },
                FrameStrut { id: 17, a: 4, b: 6 },
                FrameStrut { id: 18, a: 5, b: 7 },
                FrameStrut { id: 19, a: 4, b: 5 },
                FrameStrut { id: 20, a: 6, b: 7 },
                FrameStrut { id: 21, a: 1, b: 4 },
                FrameStrut { id: 22, a: 1, b: 5 },
            ],
            mounts: vec![
                PartMount::simple(20, 1, MountKind::Cab),
                PartMount::simple(21, 2, MountKind::Motor),
                PartMount::simple(22, 3, MountKind::Weight),
            ],
            wheels: vec![
                WheelMount::preset(30, 4, WheelSize::Small, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(31, 5, WheelSize::Small, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(32, 6, WheelSize::Small, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(33, 7, WheelSize::Small, TireKind::Solid, SuspensionKind::Coilover),
            ],
            chains: vec![
                DriveChain { motor_id: 21, wheel_id: 30, reversed: false },
                DriveChain { motor_id: 21, wheel_id: 31, reversed: false },
                DriveChain { motor_id: 21, wheel_id: 32, reversed: false },
                DriveChain { motor_id: 21, wheel_id: 33, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 30, inverted: false },
                SteerRod { wheel_id: 31, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning::default(),
            grid_spec: None,
        }
    }

    pub fn preset_half_track() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Half-Track Hauler".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 1.00, -0.25] },
                FrameNode { id: 2, pos: [0.0, 0.75, -1.50] },
                FrameNode { id: 3, pos: [0.0, 1.00, 1.50] },
                FrameNode { id: 4, pos: [-1.00, 0.75, -1.75] },
                FrameNode { id: 5, pos: [1.00, 0.75, -1.75] },
                FrameNode { id: 6, pos: [-1.00, 0.75, 0.50] },
                FrameNode { id: 7, pos: [1.00, 0.75, 0.50] },
                FrameNode { id: 8, pos: [-1.00, 0.75, 2.00] },
                FrameNode { id: 9, pos: [1.00, 0.75, 2.00] },
                FrameNode { id: 100, pos: [0.0, 1.50, 0.50] }, // Headache-rack kingpost so half-track bed has 3D truss depth!
            ],
            struts: vec![
                FrameStrut { id: 10, a: 2, b: 1 },
                FrameStrut { id: 11, a: 1, b: 3 },
                FrameStrut { id: 12, a: 2, b: 4 },
                FrameStrut { id: 13, a: 2, b: 5 },
                FrameStrut { id: 14, a: 1, b: 6 },
                FrameStrut { id: 15, a: 1, b: 7 },
                FrameStrut { id: 16, a: 3, b: 8 },
                FrameStrut { id: 17, a: 3, b: 9 },
                FrameStrut { id: 18, a: 6, b: 8 },
                FrameStrut { id: 19, a: 7, b: 9 },
                FrameStrut { id: 20, a: 4, b: 5 }, // Solid front axle cross-member
                FrameStrut { id: 50, a: 6, b: 7 },
                FrameStrut { id: 51, a: 8, b: 9 },
                FrameStrut { id: 52, a: 1, b: 100 },
                FrameStrut { id: 53, a: 2, b: 100 },
                FrameStrut { id: 54, a: 3, b: 100 },
                FrameStrut { id: 55, a: 4, b: 100 },
                FrameStrut { id: 56, a: 5, b: 100 },
                FrameStrut { id: 57, a: 8, b: 100 },
                FrameStrut { id: 58, a: 9, b: 100 },
            ],
            mounts: vec![
                PartMount::simple(21, 1, MountKind::Cab),
                PartMount::simple(22, 2, MountKind::Motor),
                PartMount::simple(23, 3, MountKind::Weight),
            ],
            wheels: vec![
                WheelMount::preset(30, 4, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(31, 5, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(32, 6, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(33, 7, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(34, 8, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(35, 9, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
            ],
            chains: vec![
                DriveChain { motor_id: 22, wheel_id: 34, reversed: false },
                DriveChain { motor_id: 22, wheel_id: 35, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 30, inverted: false },
                SteerRod { wheel_id: 31, inverted: false },
            ],
            tracks: vec![
                TrackLoop { id: 40, wheel_ids: vec![32, 34] },
                TrackLoop { id: 41, wheel_ids: vec![33, 35] },
            ],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning {
                diff: DiffKind::Locked,
                ..PhysicsTuning::default()
            },
            grid_spec: None,
        }
    }

    pub fn preset_doom_dozer() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Doom Dozer Tank".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 0.75, -0.50] },
                FrameNode { id: 2, pos: [-0.50, 1.00, 1.00] },
                FrameNode { id: 3, pos: [0.50, 1.00, 1.00] },
                FrameNode { id: 4, pos: [-1.25, 0.75, -1.50] },
                FrameNode { id: 5, pos: [1.25, 0.75, -1.50] },
                FrameNode { id: 6, pos: [-1.25, 0.75, 0.0] },
                FrameNode { id: 7, pos: [1.25, 0.75, 0.0] },
                FrameNode { id: 8, pos: [-1.25, 1.00, 1.50] },
                FrameNode { id: 9, pos: [1.25, 1.00, 1.50] },
            ],
            struts: vec![
                FrameStrut { id: 10, a: 1, b: 2 },
                FrameStrut { id: 11, a: 1, b: 3 },
                FrameStrut { id: 12, a: 2, b: 3 },
                FrameStrut { id: 13, a: 1, b: 4 },
                FrameStrut { id: 14, a: 1, b: 5 },
                FrameStrut { id: 15, a: 4, b: 6 },
                FrameStrut { id: 16, a: 5, b: 7 },
                FrameStrut { id: 17, a: 6, b: 8 },
                FrameStrut { id: 18, a: 7, b: 9 },
                FrameStrut { id: 19, a: 2, b: 8 },
                FrameStrut { id: 20, a: 3, b: 9 },
                FrameStrut { id: 21, a: 4, b: 5 },
            ],
            mounts: vec![
                PartMount::simple(22, 1, MountKind::Cab),
                PartMount::simple(23, 2, MountKind::Motor),
                PartMount::simple(24, 3, MountKind::Motor),
            ],
            wheels: vec![
                WheelMount::preset(30, 4, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(31, 5, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(32, 6, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(33, 7, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(34, 8, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
                WheelMount::preset(35, 9, WheelSize::Standard, TireKind::Solid, SuspensionKind::Coilover),
            ],
            chains: vec![
                DriveChain { motor_id: 23, wheel_id: 34, reversed: false },
                DriveChain { motor_id: 24, wheel_id: 35, reversed: false },
            ],
            steer_rods: vec![],
            tracks: vec![
                TrackLoop { id: 40, wheel_ids: vec![30, 32, 34] },
                TrackLoop { id: 41, wheel_ids: vec![31, 33, 35] },
            ],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning {
                diff: DiffKind::Locked,
                ..PhysicsTuning::default()
            },
            grid_spec: None,
        }
    }

    pub fn preset_sidecar_weirdo() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Sidecar Dragster".into(),
            symmetry_x: false,
            nodes: vec![
                FrameNode { id: 1, pos: [-1.25, 0.75, 0.25] },   // Left-slung Sidecar Biostasis Cab!
                FrameNode { id: 2, pos: [0.25, 0.75, -0.25] },   // Offset main dragster motor spine
                FrameNode { id: 3, pos: [0.75, 0.75, 0.50] },    // Right-side counterweight rail
                FrameNode { id: 4, pos: [0.25, 0.50, -2.00] },   // Front dragster nose fork
                FrameNode { id: 5, pos: [-0.75, 1.00, 1.75] },   // Left rear Monster slick perch
                FrameNode { id: 6, pos: [1.25, 1.00, 1.75] },    // Right rear Monster slick perch
                FrameNode { id: 7, pos: [-1.50, 0.50, -0.50] },  // Outboard sidecar outrigger wheel!
            ],
            struts: vec![
                FrameStrut { id: 10, a: 1, b: 2 },
                FrameStrut { id: 11, a: 2, b: 3 },
                FrameStrut { id: 12, a: 1, b: 3 },
                FrameStrut { id: 13, a: 2, b: 4 },
                FrameStrut { id: 14, a: 1, b: 4 },
                FrameStrut { id: 15, a: 1, b: 7 },
                FrameStrut { id: 16, a: 4, b: 7 },
                FrameStrut { id: 17, a: 2, b: 7 },
                FrameStrut { id: 18, a: 1, b: 5 },
                FrameStrut { id: 19, a: 2, b: 5 },
                FrameStrut { id: 20, a: 3, b: 6 },
                FrameStrut { id: 21, a: 2, b: 6 },
                FrameStrut { id: 22, a: 5, b: 6 },
                FrameStrut { id: 23, a: 7, b: 5 },
            ],
            mounts: vec![
                PartMount::simple(24, 1, MountKind::Cab),
                PartMount::simple(25, 2, MountKind::Motor),
                PartMount::simple(26, 7, MountKind::Weight),
            ],
            wheels: vec![
                WheelMount::preset(30, 4, WheelSize::Small, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(31, 5, WheelSize::Monster, TireKind::Pneumatic, SuspensionKind::TrailingArm),
                WheelMount::preset(32, 6, WheelSize::Monster, TireKind::Pneumatic, SuspensionKind::TrailingArm),
                WheelMount::preset(33, 7, WheelSize::Small, TireKind::Pneumatic, SuspensionKind::Coilover),
            ],
            chains: vec![
                DriveChain { motor_id: 25, wheel_id: 31, reversed: false },
                DriveChain { motor_id: 25, wheel_id: 32, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 30, inverted: false },
                SteerRod { wheel_id: 33, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning::default(),
            grid_spec: None,
        }
    }

    /// 6. NEW! "Cantilever Noodle" — unbraced 3.25m single-beam diving board holding 200kg slab at the tip!
    /// Visibly sags, glows red-hot at the root weld, permanently bends on curbs, and snaps unless triangulated!
    pub fn preset_cantilever_noodle() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Cantilever Noodle".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 1.00, 0.0] },     // Central Cab node
                FrameNode { id: 2, pos: [0.0, 1.00, 1.75] },    // Rear Motor node
                FrameNode { id: 3, pos: [0.0, 1.25, -1.25] },   // Unbraced mid-cantilever boom!
                FrameNode { id: 4, pos: [0.0, 1.25, -2.75] },   // Unbraced far nose diving-board tip with 200kg slab!
                FrameNode { id: 5, pos: [-0.75, 0.75, -0.75] }, // FL wheel (ahead of CoM so all 4 tires plant!)
                FrameNode { id: 6, pos: [0.75, 0.75, -0.75] },  // FR wheel
                FrameNode { id: 7, pos: [-0.75, 0.75, 1.75] },  // RL wheel
                FrameNode { id: 8, pos: [0.75, 0.75, 1.75] },   // RR wheel
                FrameNode { id: 9, pos: [0.0, 2.00, 0.0] },     // Top kingpost mast (pull a diagonal tube to node 4!)
            ],
            struts: vec![
                FrameStrut { id: 10, a: 1, b: 2 },
                // Single unbraced horizontal noodle sticking 3.25m out the front!
                FrameStrut { id: 11, a: 1, b: 3 },
                FrameStrut { id: 12, a: 3, b: 4 },
                FrameStrut { id: 13, a: 1, b: 5 },
                FrameStrut { id: 14, a: 1, b: 6 },
                FrameStrut { id: 15, a: 2, b: 7 },
                FrameStrut { id: 16, a: 2, b: 8 },
                FrameStrut { id: 17, a: 5, b: 7 },
                FrameStrut { id: 18, a: 6, b: 8 },
                FrameStrut { id: 19, a: 1, b: 9 },
                // Triangulate rear buggy cage to kingpost so ONLY the 3.25m front noodle is unbraced!
                FrameStrut { id: 40, a: 9, b: 2 },
                FrameStrut { id: 41, a: 9, b: 5 },
                FrameStrut { id: 42, a: 9, b: 6 },
                FrameStrut { id: 43, a: 9, b: 7 },
                FrameStrut { id: 44, a: 9, b: 8 },
            ],
            mounts: vec![
                PartMount::simple(20, 1, MountKind::Cab),
                PartMount::simple(21, 2, MountKind::Motor),
                PartMount::simple(22, 4, MountKind::Weight),
            ],
            wheels: vec![
                WheelMount::preset(30, 5, WheelSize::Standard, TireKind::Solid, SuspensionKind::LiveAxle),
                WheelMount::preset(31, 6, WheelSize::Standard, TireKind::Solid, SuspensionKind::LiveAxle),
                WheelMount::preset(32, 7, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::TrailingArm),
                WheelMount::preset(33, 8, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::TrailingArm),
            ],
            chains: vec![
                DriveChain { motor_id: 21, wheel_id: 32, reversed: false },
                DriveChain { motor_id: 21, wheel_id: 33, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 30, inverted: false },
                SteerRod { wheel_id: 31, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning::default(),
            grid_spec: None,
        }
    }

    // --- Real-World Reference Vehicle Approximations (Standardized Proving-Ground Fleet) ---

    /// R1. "Compact FWD Hatch" — Civic / Golf GTI approximation:
    /// Short 2.50m wheelbase, nose-heavy transverse front engine, Front-Wheel Drive (FWD) + Open Diff,
    /// MacPherson front Coilovers / rear Trailing Arms, low ~0.21m street ground clearance.
    pub fn preset_compact_hatch() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Compact FWD Hatch".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 0.50, 0.0] },      // Low unibody cabin floor
                FrameNode { id: 2, pos: [0.0, 0.50, -1.00] },    // Transverse front engine cradle
                FrameNode { id: 3, pos: [0.0, 0.50, 1.25] },     // Rear hatch floor pan
                FrameNode { id: 4, pos: [-0.75, 0.75, -1.25] },  // FL MacPherson strut tower
                FrameNode { id: 5, pos: [0.75, 0.75, -1.25] },   // FR MacPherson strut tower
                FrameNode { id: 6, pos: [-0.75, 0.75, 1.25] },   // RL trailing-arm tower
                FrameNode { id: 7, pos: [0.75, 0.75, 1.25] },    // RR trailing-arm tower
                FrameNode { id: 8, pos: [0.0, 1.25, 0.25] },     // Unibody roof greenhouse crown
            ],
            struts: vec![
                FrameStrut { id: 10, a: 2, b: 1 },
                FrameStrut { id: 11, a: 1, b: 3 },
                FrameStrut { id: 12, a: 2, b: 4 },
                FrameStrut { id: 13, a: 2, b: 5 },
                FrameStrut { id: 14, a: 4, b: 5 },
                FrameStrut { id: 15, a: 3, b: 6 },
                FrameStrut { id: 16, a: 3, b: 7 },
                FrameStrut { id: 17, a: 6, b: 7 },
                FrameStrut { id: 18, a: 4, b: 6 },
                FrameStrut { id: 19, a: 5, b: 7 },
                FrameStrut { id: 20, a: 1, b: 4 },
                FrameStrut { id: 21, a: 1, b: 5 },
                FrameStrut { id: 22, a: 1, b: 8 },
                FrameStrut { id: 23, a: 2, b: 8 },
                FrameStrut { id: 24, a: 3, b: 8 },
                FrameStrut { id: 25, a: 6, b: 8 },
                FrameStrut { id: 26, a: 7, b: 8 },
            ],
            mounts: vec![
                PartMount::simple(30, 1, MountKind::Cab),
                PartMount::simple(31, 2, MountKind::Motor),
            ],
            wheels: vec![
                WheelMount::preset(40, 4, WheelSize::Small, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(41, 5, WheelSize::Small, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(42, 6, WheelSize::Small, TireKind::Pneumatic, SuspensionKind::TrailingArm),
                WheelMount::preset(43, 7, WheelSize::Small, TireKind::Pneumatic, SuspensionKind::TrailingArm),
            ],
            chains: vec![
                // True FWD: Front wheels both steer AND pull!
                DriveChain { motor_id: 31, wheel_id: 40, reversed: false },
                DriveChain { motor_id: 31, wheel_id: 41, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 40, inverted: false },
                SteerRod { wheel_id: 41, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning {
                diff: DiffKind::Open,
                spring_scale: 1.05,
                damping_scale: 1.05,
                grip_scale: 1.08,
                ..PhysicsTuning::default()
            },
            grid_spec: None,
        }
    }

    /// R2. "RWD Muscle Coupe" — Mustang GT / 240SX approximation:
    /// 2.75m wheelbase, twin front V-motors under a long hood, Rear-Wheel Drive (RWD) + Clutch LSD,
    /// front Coilovers + solid Live-Axle rear with Anti-Roll Bar, firm sport suspension.
    pub fn preset_muscle_coupe() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "RWD Muscle Coupe".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 0.50, 0.25] },     // Set-back coupe cabin floor
                FrameNode { id: 2, pos: [-0.25, 0.50, -0.75] },  // Left front V-motor bank
                FrameNode { id: 3, pos: [0.25, 0.50, -0.75] },   // Right front V-motor bank
                FrameNode { id: 4, pos: [0.0, 0.50, 1.25] },     // Rear diff & trunk subframe
                FrameNode { id: 5, pos: [-0.75, 0.75, -1.50] },  // FL sport strut tower
                FrameNode { id: 6, pos: [0.75, 0.75, -1.50] },   // FR sport strut tower
                FrameNode { id: 7, pos: [-0.75, 1.00, 1.25] },   // RL live-axle spring perch (big rear slicks!)
                FrameNode { id: 8, pos: [0.75, 1.00, 1.25] },    // RR live-axle spring perch
                FrameNode { id: 9, pos: [0.0, 1.25, 0.25] },     // Fastback roof hoop
            ],
            struts: vec![
                FrameStrut { id: 10, a: 2, b: 3 },
                FrameStrut { id: 11, a: 2, b: 1 },
                FrameStrut { id: 12, a: 3, b: 1 },
                FrameStrut { id: 13, a: 1, b: 4 },
                FrameStrut { id: 14, a: 2, b: 5 },
                FrameStrut { id: 15, a: 3, b: 6 },
                FrameStrut { id: 16, a: 5, b: 6 },
                FrameStrut { id: 17, a: 4, b: 7 },
                FrameStrut { id: 18, a: 4, b: 8 },
                FrameStrut { id: 19, a: 7, b: 8 },
                FrameStrut { id: 20, a: 5, b: 7 },
                FrameStrut { id: 21, a: 6, b: 8 },
                FrameStrut { id: 22, a: 1, b: 9 },
                FrameStrut { id: 23, a: 2, b: 9 },
                FrameStrut { id: 24, a: 3, b: 9 },
                FrameStrut { id: 25, a: 7, b: 9 },
                FrameStrut { id: 26, a: 8, b: 9 },
                // Monte Carlo front shock-tower export braces & trunk gusset!
                FrameStrut { id: 27, a: 5, b: 9 },
                FrameStrut { id: 28, a: 6, b: 9 },
                FrameStrut { id: 29, a: 1, b: 5 },
                FrameStrut { id: 48, a: 1, b: 6 },
                FrameStrut { id: 49, a: 4, b: 9 },
            ],
            mounts: vec![
                PartMount::simple(30, 1, MountKind::Cab),
                PartMount::simple(31, 2, MountKind::Motor),
                PartMount::simple(32, 3, MountKind::Motor),
            ],
            wheels: vec![
                WheelMount::preset(40, 5, WheelSize::Small, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(41, 6, WheelSize::Small, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(42, 7, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(43, 8, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
            ],
            chains: vec![
                DriveChain { motor_id: 31, wheel_id: 42, reversed: false },
                DriveChain { motor_id: 32, wheel_id: 43, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 40, inverted: false },
                SteerRod { wheel_id: 41, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning {
                diff: DiffKind::LimitedSlip,
                spring_scale: 1.25,
                damping_scale: 1.20,
                grip_scale: 1.06,
                ..PhysicsTuning::default()
            },
            grid_spec: None,
        }
    }

    /// R3. "4x4 Off-Road Pickup" — Toyota Hilux / Ford Bronco approximation:
    /// 3.00m wheelbase, wide 2.00m hub track, body-on-frame ladder truss + transfer-case belly skid,
    /// solid Live Axles front & rear, Locked 4WD drivetrain, 200 kg bed cargo load, high ~0.45m clearance.
    pub fn preset_pickup_4x4() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "4x4 Off-Road Pickup".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 0.75, -0.25] },    // High cab frame mount
                FrameNode { id: 2, pos: [0.0, 0.75, -1.25] },    // Front longitudinal motor mount
                FrameNode { id: 3, pos: [0.0, 0.75, 1.25] },     // Pickup bed payload floor
                FrameNode { id: 4, pos: [-1.00, 0.75, -1.50] },  // FL solid-axle hanger
                FrameNode { id: 5, pos: [1.00, 0.75, -1.50] },   // FR solid-axle hanger
                FrameNode { id: 6, pos: [-1.00, 0.75, 1.50] },   // RL solid-axle hanger
                FrameNode { id: 7, pos: [1.00, 0.75, 1.50] },    // RR solid-axle hanger
                FrameNode { id: 8, pos: [0.0, 1.50, 0.25] },     // Pickup bed rollbar / headache rack
                FrameNode { id: 9, pos: [0.0, 0.50, 0.0] },      // Transfer-case belly skid truss
            ],
            struts: vec![
                FrameStrut { id: 10, a: 2, b: 1 },
                FrameStrut { id: 11, a: 1, b: 3 },
                FrameStrut { id: 12, a: 2, b: 4 },
                FrameStrut { id: 13, a: 2, b: 5 },
                FrameStrut { id: 14, a: 4, b: 5 },
                FrameStrut { id: 15, a: 3, b: 6 },
                FrameStrut { id: 16, a: 3, b: 7 },
                FrameStrut { id: 17, a: 6, b: 7 },
                FrameStrut { id: 18, a: 4, b: 6 },
                FrameStrut { id: 19, a: 5, b: 7 },
                FrameStrut { id: 20, a: 1, b: 8 },
                FrameStrut { id: 21, a: 2, b: 8 },
                FrameStrut { id: 22, a: 3, b: 8 },
                FrameStrut { id: 23, a: 6, b: 8 },
                FrameStrut { id: 24, a: 7, b: 8 },
                FrameStrut { id: 60, a: 4, b: 8 },
                FrameStrut { id: 61, a: 5, b: 8 },
                FrameStrut { id: 25, a: 9, b: 1 },
                FrameStrut { id: 26, a: 9, b: 2 },
                FrameStrut { id: 27, a: 9, b: 3 },
                FrameStrut { id: 28, a: 9, b: 4 },
                FrameStrut { id: 29, a: 9, b: 5 },
            ],
            mounts: vec![
                PartMount::simple(30, 1, MountKind::Cab),
                PartMount::simple(31, 2, MountKind::Motor),
                PartMount::simple(32, 3, MountKind::Weight),
            ],
            wheels: vec![
                WheelMount::preset(40, 4, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(41, 5, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(42, 6, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(43, 7, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
            ],
            chains: vec![
                DriveChain { motor_id: 31, wheel_id: 40, reversed: false },
                DriveChain { motor_id: 31, wheel_id: 41, reversed: false },
                DriveChain { motor_id: 31, wheel_id: 42, reversed: false },
                DriveChain { motor_id: 31, wheel_id: 43, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 40, inverted: false },
                SteerRod { wheel_id: 41, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning {
                diff: DiffKind::Locked,
                spring_scale: 1.05,
                damping_scale: 1.10,
                grip_scale: 1.10,
                ..PhysicsTuning::default()
            },
            grid_spec: None,
        }
    }

    /// R4. "Baja Trophy Buggy" — Score Baja 1000 Desert Prerunner approximation:
    /// Full 3D chromoly spaceframe roll-cage, ultra-wide 2.50m stance on 3D Monster balloon tires,
    /// plush long-travel Coilovers + rear Trailing Arms, mid-rear twin motors + LSD.
    pub fn preset_baja_buggy() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Baja Trophy Buggy".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 0.75, -0.25] },    // Center cockpit cradle
                FrameNode { id: 2, pos: [-0.50, 0.75, 1.00] },   // Mid-rear motor L
                FrameNode { id: 3, pos: [0.50, 0.75, 1.00] },    // Mid-rear motor R
                FrameNode { id: 4, pos: [-1.25, 1.00, -1.50] },  // FL long-travel A-arm tower
                FrameNode { id: 5, pos: [1.25, 1.00, -1.50] },   // FR long-travel A-arm tower
                FrameNode { id: 6, pos: [-1.25, 1.00, 1.50] },   // RL desert trailing-arm mount
                FrameNode { id: 7, pos: [1.25, 1.00, 1.50] },    // RR desert trailing-arm mount
                FrameNode { id: 8, pos: [0.0, 1.75, 0.0] },      // Desert roll-cage apex
            ],
            struts: vec![
                FrameStrut { id: 10, a: 1, b: 2 },
                FrameStrut { id: 11, a: 1, b: 3 },
                FrameStrut { id: 12, a: 2, b: 3 },
                FrameStrut { id: 13, a: 1, b: 4 },
                FrameStrut { id: 14, a: 1, b: 5 },
                FrameStrut { id: 15, a: 4, b: 5 },
                FrameStrut { id: 16, a: 2, b: 6 },
                FrameStrut { id: 17, a: 3, b: 7 },
                FrameStrut { id: 18, a: 6, b: 7 },
                FrameStrut { id: 19, a: 4, b: 6 },
                FrameStrut { id: 20, a: 5, b: 7 },
                FrameStrut { id: 21, a: 1, b: 8 },
                FrameStrut { id: 22, a: 4, b: 8 },
                FrameStrut { id: 23, a: 5, b: 8 },
                FrameStrut { id: 24, a: 6, b: 8 },
                FrameStrut { id: 25, a: 7, b: 8 },
                FrameStrut { id: 26, a: 2, b: 8 },
                FrameStrut { id: 27, a: 3, b: 8 },
            ],
            mounts: vec![
                PartMount::simple(30, 1, MountKind::Cab),
                PartMount::simple(31, 2, MountKind::Motor),
                PartMount::simple(32, 3, MountKind::Motor),
            ],
            wheels: vec![
                WheelMount::preset(40, 4, WheelSize::Monster, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(41, 5, WheelSize::Monster, TireKind::Pneumatic, SuspensionKind::Coilover),
                WheelMount::preset(42, 6, WheelSize::Monster, TireKind::Pneumatic, SuspensionKind::TrailingArm),
                WheelMount::preset(43, 7, WheelSize::Monster, TireKind::Pneumatic, SuspensionKind::TrailingArm),
            ],
            chains: vec![
                DriveChain { motor_id: 31, wheel_id: 42, reversed: false },
                DriveChain { motor_id: 32, wheel_id: 43, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 40, inverted: false },
                SteerRod { wheel_id: 41, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning {
                diff: DiffKind::LimitedSlip,
                spring_scale: 0.82,
                damping_scale: 1.18,
                grip_scale: 1.12,
                ..PhysicsTuning::default()
            },
            grid_spec: None,
        }
    }

    /// R5. "6x6 Cargo Hauler" — Unimog 6x6 / M35 2.5-Ton Cargo Truck approximation:
    /// 3-axle 3.75m wheelbase, forward Cab-Over-Engine layout, twin motors driving all 6 locked portal
    /// wheels, 400 kg rear flatbed payload (2x 200 kg slabs), heavy-duty springs & triangulated spine.
    pub fn preset_cargo_6x6() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "6x6 Cargo Hauler".into(),
            symmetry_x: true,
            nodes: vec![
                FrameNode { id: 1, pos: [0.0, 1.00, -1.50] },    // Forward Cab-Over-Engine mount
                FrameNode { id: 2, pos: [-0.50, 0.75, -0.25] },  // Twin diesel-block L
                FrameNode { id: 3, pos: [0.50, 0.75, -0.25] },   // Twin diesel-block R
                FrameNode { id: 4, pos: [0.0, 0.75, 0.75] },     // Mid cargo bed bay (200 kg)
                FrameNode { id: 5, pos: [0.0, 0.75, 2.00] },     // Rear cargo bed bay (200 kg)
                FrameNode { id: 6, pos: [-1.00, 0.75, -1.75] },  // Front axle L
                FrameNode { id: 7, pos: [1.00, 0.75, -1.75] },   // Front axle R
                FrameNode { id: 8, pos: [-1.00, 0.75, 0.75] },   // Mid bogie axle L
                FrameNode { id: 9, pos: [1.00, 0.75, 0.75] },    // Mid bogie axle R
                FrameNode { id: 10, pos: [-1.00, 0.75, 2.00] },  // Rear bogie axle L
                FrameNode { id: 11, pos: [1.00, 0.75, 2.00] },   // Rear bogie axle R
                FrameNode { id: 12, pos: [0.0, 1.50, -0.25] },   // Headache-rack truss kingpost
            ],
            struts: vec![
                FrameStrut { id: 13, a: 1, b: 2 },
                FrameStrut { id: 14, a: 1, b: 3 },
                FrameStrut { id: 15, a: 2, b: 3 },
                FrameStrut { id: 16, a: 2, b: 4 },
                FrameStrut { id: 17, a: 3, b: 4 },
                FrameStrut { id: 18, a: 4, b: 5 },
                FrameStrut { id: 19, a: 1, b: 6 },
                FrameStrut { id: 20, a: 1, b: 7 },
                FrameStrut { id: 21, a: 6, b: 7 },
                FrameStrut { id: 22, a: 6, b: 8 },
                FrameStrut { id: 23, a: 7, b: 9 },
                FrameStrut { id: 24, a: 4, b: 8 },
                FrameStrut { id: 25, a: 4, b: 9 },
                FrameStrut { id: 26, a: 8, b: 9 },
                FrameStrut { id: 27, a: 8, b: 10 },
                FrameStrut { id: 28, a: 9, b: 11 },
                FrameStrut { id: 29, a: 5, b: 10 },
                FrameStrut { id: 30, a: 5, b: 11 },
                FrameStrut { id: 31, a: 10, b: 11 },
                FrameStrut { id: 32, a: 1, b: 12 },
                FrameStrut { id: 33, a: 2, b: 12 },
                FrameStrut { id: 34, a: 3, b: 12 },
                FrameStrut { id: 35, a: 4, b: 12 },
                FrameStrut { id: 36, a: 5, b: 12 },
                FrameStrut { id: 37, a: 6, b: 12 },
                FrameStrut { id: 38, a: 7, b: 12 },
                FrameStrut { id: 39, a: 8, b: 12 },
                FrameStrut { id: 45, a: 9, b: 12 },
                FrameStrut { id: 46, a: 10, b: 12 },
                FrameStrut { id: 47, a: 11, b: 12 },
            ],
            mounts: vec![
                PartMount::simple(40, 1, MountKind::Cab),
                PartMount::simple(41, 2, MountKind::Motor),
                PartMount::simple(42, 3, MountKind::Motor),
                PartMount::simple(43, 4, MountKind::Weight),
                PartMount::simple(44, 5, MountKind::Weight),
            ],
            wheels: vec![
                WheelMount::preset(50, 6, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(51, 7, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(52, 8, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(53, 9, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(54, 10, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
                WheelMount::preset(55, 11, WheelSize::Standard, TireKind::Pneumatic, SuspensionKind::LiveAxle),
            ],
            chains: vec![
                DriveChain { motor_id: 41, wheel_id: 50, reversed: false },
                DriveChain { motor_id: 42, wheel_id: 51, reversed: false },
                DriveChain { motor_id: 41, wheel_id: 52, reversed: false },
                DriveChain { motor_id: 42, wheel_id: 53, reversed: false },
                DriveChain { motor_id: 41, wheel_id: 54, reversed: false },
                DriveChain { motor_id: 42, wheel_id: 55, reversed: false },
            ],
            steer_rods: vec![
                SteerRod { wheel_id: 50, inverted: false },
                SteerRod { wheel_id: 51, inverted: false },
            ],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning {
                diff: DiffKind::Locked,
                spring_scale: 1.35,
                damping_scale: 1.25,
                grip_scale: 1.08,
                ..PhysicsTuning::default()
            },
            grid_spec: None,
        }
    }

    pub fn preset_skeletal_runner() -> Self {
        crate::grid_compiler::GridBlueprint::preset_skeletal_runner().compile_default()
    }

    pub fn preset_cab_nucleus() -> Self {
        crate::grid_compiler::GridBlueprint::preset_cab_nucleus().compile_default()
    }

    pub fn from_preset_slug(slug: &str) -> Option<Self> {
        match slug {
            "skeletal_runner" => Some(Self::preset_skeletal_runner()),
            "cab_nucleus" => Some(Self::preset_cab_nucleus()),
            "compact_hatch" => Some(Self::preset_compact_hatch()),
            "muscle_coupe" => Some(Self::preset_muscle_coupe()),
            "pickup_4x4" => Some(Self::preset_pickup_4x4()),
            "baja_buggy" => Some(Self::preset_baja_buggy()),
            "cargo_6x6" => Some(Self::preset_cargo_6x6()),
            "yard_skate" => Some(Self::preset_yard_skate()),
            "cantilever_noodle" => Some(Self::preset_cantilever_noodle()),
            "stilt_tower" => Some(Self::preset_stilt_tower()),
            "half_track" => Some(Self::preset_half_track()),
            "doom_dozer" => Some(Self::preset_doom_dozer()),
            "sidecar_weirdo" => Some(Self::preset_sidecar_weirdo()),
            _ => None,
        }
    }

    pub fn grid_starter_presets() -> Vec<(&'static str, &'static str, Self)> {
        vec![
            ("skeletal_runner", "grid_compiled", Self::preset_skeletal_runner()),
            ("cab_nucleus", "grid_compiled", Self::preset_cab_nucleus()),
        ]
    }

    /// Full 11-vehicle catalog (`(slug, category, blueprint)`): 5 Real-World Reference Vehicles + 6 Extreme Contraptions.
    pub fn all_presets() -> Vec<(&'static str, &'static str, Self)> {
        vec![
            ("compact_hatch", "real_world", Self::preset_compact_hatch()),
            ("muscle_coupe", "real_world", Self::preset_muscle_coupe()),
            ("pickup_4x4", "real_world", Self::preset_pickup_4x4()),
            ("baja_buggy", "real_world", Self::preset_baja_buggy()),
            ("cargo_6x6", "real_world", Self::preset_cargo_6x6()),
            ("yard_skate", "contraption", Self::preset_yard_skate()),
            ("cantilever_noodle", "contraption", Self::preset_cantilever_noodle()),
            ("stilt_tower", "contraption", Self::preset_stilt_tower()),
            ("half_track", "contraption", Self::preset_half_track()),
            ("doom_dozer", "contraption", Self::preset_doom_dozer()),
            ("sidecar_weirdo", "contraption", Self::preset_sidecar_weirdo()),
        ]
    }
}
