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
}

impl MountKind {
    pub fn mass_kg(self) -> f32 {
        match self {
            MountKind::Cab => 420.0,
            MountKind::Motor => 160.0,
            MountKind::Weight => 200.0,
        }
    }

    /// Full XYZ cuboid dimensions in metres.
    pub fn dimensions_m(self) -> Vec3 {
        match self {
            MountKind::Cab => Vec3::new(1.25, 1.15, 1.35),
            MountKind::Motor => Vec3::new(0.65, 0.55, 0.75),
            MountKind::Weight => Vec3::new(0.60, 0.40, 0.60),
        }
    }

    /// Vertical center offset above the attached frame node so parts sit ON the frame cleanly.
    pub fn local_offset(self) -> Vec3 {
        match self {
            MountKind::Cab => Vec3::new(0.0, 0.52, 0.0),
            MountKind::Motor => Vec3::new(0.0, 0.24, 0.0),
            MountKind::Weight => Vec3::new(0.0, 0.20, 0.0),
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

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PartMount {
    pub id: u32,
    pub node_id: u32,
    pub kind: MountKind,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct WheelMount {
    pub id: u32,
    pub node_id: u32,
    pub size: WheelSize,
    #[serde(default)]
    pub tire: TireKind,
    #[serde(default)]
    pub suspension: SuspensionKind,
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
                return np + cab.kind.local_offset() + Vec3::new(0.0, 0.24, -0.10);
            }
        }
        Vec3::new(0.0, 1.35, -0.10)
    }

    pub fn cab_center_local(&self) -> Vec3 {
        if let Some(cab) = self.cab_mount() {
            if let Some(np) = self.node_pos(cab.node_id) {
                return np + cab.kind.local_offset();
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
                self.mounts.push(PartMount { id, node_id, kind });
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
                self.mounts.push(PartMount {
                    id,
                    node_id: tid,
                    kind,
                });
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
        let m_node = self.find_mirror_node(w.node_id)?;
        self.wheels
            .iter()
            .find(|ow| ow.node_id == m_node)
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
                // Triangulated spine kingpost truss
                FrameStrut { id: 18, a: 1, b: 8 },
                FrameStrut { id: 19, a: 2, b: 8 },
                FrameStrut { id: 20, a: 3, b: 8 },
            ],
            mounts: vec![
                PartMount { id: 21, node_id: 1, kind: MountKind::Cab },
                PartMount { id: 22, node_id: 2, kind: MountKind::Motor },
            ],
            wheels: vec![
                WheelMount { id: 30, node_id: 4, size: WheelSize::Standard, tire: TireKind::Pneumatic, suspension: SuspensionKind::Coilover },
                WheelMount { id: 31, node_id: 5, size: WheelSize::Standard, tire: TireKind::Pneumatic, suspension: SuspensionKind::Coilover },
                WheelMount { id: 32, node_id: 6, size: WheelSize::Standard, tire: TireKind::Pneumatic, suspension: SuspensionKind::TrailingArm },
                WheelMount { id: 33, node_id: 7, size: WheelSize::Standard, tire: TireKind::Pneumatic, suspension: SuspensionKind::TrailingArm },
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
                FrameStrut { id: 12, a: 2, b: 4 },
                FrameStrut { id: 13, a: 2, b: 5 },
                FrameStrut { id: 14, a: 2, b: 6 },
                FrameStrut { id: 15, a: 2, b: 7 },
                FrameStrut { id: 16, a: 4, b: 6 },
                FrameStrut { id: 17, a: 5, b: 7 },
            ],
            mounts: vec![
                PartMount { id: 20, node_id: 1, kind: MountKind::Cab },
                PartMount { id: 21, node_id: 2, kind: MountKind::Motor },
                PartMount { id: 22, node_id: 3, kind: MountKind::Weight },
            ],
            wheels: vec![
                WheelMount { id: 30, node_id: 4, size: WheelSize::Small, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 31, node_id: 5, size: WheelSize::Small, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 32, node_id: 6, size: WheelSize::Small, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 33, node_id: 7, size: WheelSize::Small, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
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
            ],
            mounts: vec![
                PartMount { id: 21, node_id: 1, kind: MountKind::Cab },
                PartMount { id: 22, node_id: 2, kind: MountKind::Motor },
                PartMount { id: 23, node_id: 3, kind: MountKind::Weight },
            ],
            wheels: vec![
                WheelMount { id: 30, node_id: 4, size: WheelSize::Standard, tire: TireKind::Pneumatic, suspension: SuspensionKind::LiveAxle },
                WheelMount { id: 31, node_id: 5, size: WheelSize::Standard, tire: TireKind::Pneumatic, suspension: SuspensionKind::LiveAxle },
                WheelMount { id: 32, node_id: 6, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 33, node_id: 7, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 34, node_id: 8, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 35, node_id: 9, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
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
                PartMount { id: 22, node_id: 1, kind: MountKind::Cab },
                PartMount { id: 23, node_id: 2, kind: MountKind::Motor },
                PartMount { id: 24, node_id: 3, kind: MountKind::Motor },
            ],
            wheels: vec![
                WheelMount { id: 30, node_id: 4, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 31, node_id: 5, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 32, node_id: 6, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 33, node_id: 7, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 34, node_id: 8, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
                WheelMount { id: 35, node_id: 9, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::Coilover },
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
        }
    }

    pub fn preset_sidecar_weirdo() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            name: "Sidecar Dragster".into(),
            symmetry_x: false,
            nodes: vec![
                FrameNode { id: 1, pos: [-1.25, 0.75, 0.25] },
                FrameNode { id: 2, pos: [0.25, 1.00, -0.50] },
                FrameNode { id: 3, pos: [1.00, 0.75, 0.25] },
                FrameNode { id: 4, pos: [0.0, 0.50, -2.25] },
                FrameNode { id: 5, pos: [-1.25, 1.00, 1.75] },
                FrameNode { id: 6, pos: [1.25, 1.00, 1.75] },
            ],
            struts: vec![
                FrameStrut { id: 10, a: 1, b: 2 },
                FrameStrut { id: 11, a: 2, b: 3 },
                FrameStrut { id: 12, a: 2, b: 4 },
                FrameStrut { id: 13, a: 1, b: 4 },
                FrameStrut { id: 14, a: 1, b: 5 },
                FrameStrut { id: 15, a: 3, b: 6 },
                FrameStrut { id: 16, a: 5, b: 6 },
            ],
            mounts: vec![
                PartMount { id: 20, node_id: 1, kind: MountKind::Cab },
                PartMount { id: 21, node_id: 2, kind: MountKind::Motor },
                PartMount { id: 22, node_id: 3, kind: MountKind::Weight },
            ],
            wheels: vec![
                WheelMount { id: 30, node_id: 4, size: WheelSize::Small, tire: TireKind::Pneumatic, suspension: SuspensionKind::Coilover },
                WheelMount { id: 31, node_id: 5, size: WheelSize::Monster, tire: TireKind::Pneumatic, suspension: SuspensionKind::TrailingArm },
                WheelMount { id: 32, node_id: 6, size: WheelSize::Monster, tire: TireKind::Pneumatic, suspension: SuspensionKind::TrailingArm },
            ],
            chains: vec![
                DriveChain { motor_id: 21, wheel_id: 31, reversed: false },
                DriveChain { motor_id: 21, wheel_id: 32, reversed: false },
            ],
            steer_rods: vec![SteerRod { wheel_id: 30, inverted: false }],
            tracks: vec![],
            cockpit: CockpitLayout::default(),
            tuning: PhysicsTuning::default(),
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
                PartMount { id: 20, node_id: 1, kind: MountKind::Cab },
                PartMount { id: 21, node_id: 2, kind: MountKind::Motor },
                PartMount { id: 22, node_id: 4, kind: MountKind::Weight },
            ],
            wheels: vec![
                WheelMount { id: 30, node_id: 5, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::LiveAxle },
                WheelMount { id: 31, node_id: 6, size: WheelSize::Standard, tire: TireKind::Solid, suspension: SuspensionKind::LiveAxle },
                WheelMount { id: 32, node_id: 7, size: WheelSize::Standard, tire: TireKind::Pneumatic, suspension: SuspensionKind::TrailingArm },
                WheelMount { id: 33, node_id: 8, size: WheelSize::Standard, tire: TireKind::Pneumatic, suspension: SuspensionKind::TrailingArm },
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
        }
    }
}
