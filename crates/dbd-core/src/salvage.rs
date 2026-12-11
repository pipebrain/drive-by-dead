use crate::blueprint::{Blueprint, MountKind, SuspensionKind};
use crate::frame_flex::FrameFlexSolver;
use crate::grid_compiler::{DrivetrainArchetype, PlatingMode};
use crate::math::{Quat, Vec3};
use crate::terrain::sample_proving_yard;
use serde::{Deserialize, Serialize};

const GRAVITY: f32 = 9.81;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum WinchMode {
    /// FPS Cab HUD reticle auto-starts magnetic tether & auto-reels when inside range at low speed.
    #[default]
    AutoMag,
    /// Player manually fires harpoon (~3x faster latch even while drifting!) & feathers reel tension.
    ManualSkill,
}

impl WinchMode {
    pub fn toggle(self) -> Self {
        match self {
            Self::AutoMag => Self::ManualSkill,
            Self::ManualSkill => Self::AutoMag,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::AutoMag => "AUTO-MAG HUD",
            Self::ManualSkill => "MANUAL HARPOON",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum WinchTier {
    #[default]
    Mk1ScrapWire,
    Mk2ElectroHawser,
    Mk3HarpoonCrane,
}

impl WinchTier {
    pub fn label(self) -> &'static str {
        match self {
            Self::Mk1ScrapWire => "MK1 · FRAYED WIRE (10.5m / 16kN)",
            Self::Mk2ElectroHawser => "MK2 · MAG-HAWSER (17m / 28kN)",
            Self::Mk3HarpoonCrane => "MK3 · HARPOON CRANE (25.5m / 46kN)",
        }
    }

    pub fn max_length_m(self) -> f32 {
        match self {
            Self::Mk1ScrapWire => 10.5,
            Self::Mk2ElectroHawser => 17.0,
            Self::Mk3HarpoonCrane => 25.5,
        }
    }

    pub fn break_load_kn(self) -> f32 {
        match self {
            Self::Mk1ScrapWire => 16.0,
            Self::Mk2ElectroHawser => 28.0,
            Self::Mk3HarpoonCrane => 46.0,
        }
    }

    pub fn reel_speed_mps(self) -> f32 {
        match self {
            Self::Mk1ScrapWire => 2.4,
            Self::Mk2ElectroHawser => 4.4,
            Self::Mk3HarpoonCrane => 6.8,
        }
    }

    pub fn auto_latch_sec(self) -> f32 {
        match self {
            Self::Mk1ScrapWire => 3.6,
            Self::Mk2ElectroHawser => 1.85,
            Self::Mk3HarpoonCrane => 0.95,
        }
    }

    pub fn manual_latch_sec(self) -> f32 {
        match self {
            Self::Mk1ScrapWire => 1.10,
            Self::Mk2ElectroHawser => 0.60,
            Self::Mk3HarpoonCrane => 0.32,
        }
    }

    pub fn active_draw_kw(self) -> f32 {
        match self {
            Self::Mk1ScrapWire => 4.0,
            Self::Mk2ElectroHawser => 8.5,
            Self::Mk3HarpoonCrane => 14.0,
        }
    }

    pub fn step(self, delta: i32, max_unlocked: WinchTier) -> Self {
        let all = [
            Self::Mk1ScrapWire,
            Self::Mk2ElectroHawser,
            Self::Mk3HarpoonCrane,
        ];
        let allowed: Vec<Self> = all.into_iter().filter(|&t| t <= max_unlocked).collect();
        let idx = allowed.iter().position(|&t| t == self).unwrap_or(0) as i32;
        allowed[(idx + delta).rem_euclid(allowed.len() as i32) as usize]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TechByte {
    /// Zone 1 (210 kg): Unlocks Mk2 Electro-Mag Hawser (17m, 28 kN, fast latch) + Sheet Skin
    WinchMk2,
    /// Zone 2 East (440 kg): Foundry Tier 1 — raises Committed Weld Recycling Yield 60% -> 85%
    PlasmaTorch,
    /// Zone 2 West (360 kg): Unlocks Radar/Thermal Cam Pod + Baja Trailing-Arm Suspension
    ThermalRadar,
    /// Zone 3 East (520 kg): Unlocks Locked Crawler 4x4 + Monster Tires (>0.55m)
    LockedSpool,
    /// Zone 3 Deep Center (840 kg): Master Foundry (100% Zero-Loss Recycling!) + Mk3 Harpoon + Heavy Armor
    CryoFoundry,
}

impl TechByte {
    pub const ALL: [TechByte; 5] = [
        Self::WinchMk2,
        Self::PlasmaTorch,
        Self::ThermalRadar,
        Self::LockedSpool,
        Self::CryoFoundry,
    ];

    pub fn title(self) -> &'static str {
        match self {
            Self::WinchMk2 => "BYTE 01 · MAG-HAWSER MK2 & SHEET SKIN",
            Self::PlasmaTorch => "BYTE 02 · PLASMA CUTTER (85% RECYCLE)",
            Self::ThermalRadar => "BYTE 03 · THERMAL RADAR & BAJA ARMS",
            Self::LockedSpool => "BYTE 04 · LOCKED 4X4 & MONSTER TIRES",
            Self::CryoFoundry => "BYTE 05 · MASTER FOUNDRY (100% RECYCLE + MK3 + ARMOR)",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PodState {
    InField,
    Extracted,
    ShatteredToJunk,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SalvagePod {
    pub id: u32,
    pub byte: TechByte,
    pub name: String,
    pub mass_kg: f32,
    pub half_extents: [f32; 3],
    pub pos: [f32; 3],
    pub vel: [f32; 3],
    pub yaw_rad: f32,
    pub integrity_pct: f32,
    pub state: PodState,
    pub grounded: bool,
    pub junk_intact_bits: u32,
    pub junk_shattered_bits: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JunkCluster {
    pub id: u32,
    pub pos: [f32; 3],
    pub bits: u32,
    pub collected: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CrewStatus {
    NoBerth,
    Aboard,
    SprintingOut,
    RiggingSalvage,
    Returning,
    KnockedDown,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DeckhandTelemetry {
    pub status: CrewStatus,
    pub pos: [f32; 3],
    pub target_pod_id: Option<u32>,
    pub recover_sec: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DroneStatus {
    Patrolling,
    AlertPursuit,
    Stunned,
    Wrecked,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PatrolDrone {
    pub id: u32,
    pub home: [f32; 3],
    pub patrol_radius_m: f32,
    pub phase_rad: f32,
    pub pos: [f32; 3],
    pub vel: [f32; 3],
    pub yaw_rad: f32,
    pub status: DroneStatus,
    pub cooldown_sec: f32,
    pub detect_radius_m: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WinchPhase {
    Idle,
    Latching {
        pod_id: u32,
        progress: f32,
    },
    Tethered {
        pod_id: u32,
        cable_len_m: f32,
    },
    Cooldown {
        remaining_sec: f32,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WinchTelemetry {
    pub mode: WinchMode,
    pub tier: WinchTier,
    pub phase: WinchPhase,
    pub winch_world: [f32; 3],
    pub target_world: Option<[f32; 3]>,
    pub aim_target_id: Option<u32>,
    pub aim_target_dist_m: f32,
    pub aim_in_range: bool,
    pub tension_kn: f32,
    pub break_load_kn: f32,
    pub active_draw_kw: f32,
    pub crew_rigging_boost: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WinchInput {
    pub aim_origin: Vec3,
    pub aim_dir: Vec3,
    pub fire_edge: bool,
    pub reel_in: bool,
    pub pay_out: bool,
    pub release_edge: bool,
    pub deploy_crew_edge: bool,
    pub night_mode: bool,
}

/// Career Progression Ledger: "Build with Junk (Bits), Create New Things with Salvage (Bytes)"
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CareerLedger {
    pub career_mode: bool,
    pub junk_bits: u32,
    /// Cost of the rig as last welded & driven out of the bay. Edits above this cost are 100% refundable
    /// "Dry-Fit Chalk", while stripping committed welds below this cost incurs slag loss until Foundry Mastery!
    pub committed_rig_cost: u32,
    pub current_rig_cost: u32,
    pub unlocked_bytes: Vec<TechByte>,
    pub extracted_pods: u32,
    pub shattered_pods: u32,
}

impl Default for CareerLedger {
    fn default() -> Self {
        Self {
            career_mode: false,
            junk_bits: 620,
            committed_rig_cost: 0,
            current_rig_cost: 0,
            unlocked_bytes: Vec::new(),
            extracted_pods: 0,
            shattered_pods: 0,
        }
    }
}

impl CareerLedger {
    pub const BRUTE_FORCE_CRAFT_COST_BITS: u32 = 750;

    pub fn has_byte(&self, b: TechByte) -> bool {
        !self.career_mode || self.unlocked_bytes.contains(&b)
    }

    /// Base 60% recycling yield (40% torch-slag penalty), upgraded to 85% with PlasmaTorch and 100% with CryoFoundry!
    pub fn recycling_yield_pct(&self) -> u32 {
        if !self.career_mode || self.unlocked_bytes.contains(&TechByte::CryoFoundry) {
            100
        } else if self.unlocked_bytes.contains(&TechByte::PlasmaTorch) {
            85
        } else {
            60
        }
    }

    pub fn max_unlocked_winch(&self) -> WinchTier {
        if !self.career_mode || self.unlocked_bytes.contains(&TechByte::CryoFoundry) {
            WinchTier::Mk3HarpoonCrane
        } else if self.unlocked_bytes.contains(&TechByte::WinchMk2) {
            WinchTier::Mk2ElectroHawser
        } else {
            WinchTier::Mk1ScrapWire
        }
    }

    pub fn is_option_unlocked(&self, category: &str, bp_after: &Blueprint) -> Result<(), String> {
        if !self.career_mode {
            return Ok(());
        }
        if let Some(g) = &bp_after.grid_spec {
            match category {
                "plating" => {
                    if g.plating == PlatingMode::SheetSkin && !self.has_byte(TechByte::WinchMk2) {
                        return Err("LOCKED BYTE: Extract Zone 1 Pod (or craft for 750 Bits) to unlock Scrap Sheet Skin!".into());
                    }
                    if g.plating == PlatingMode::HeavyArmor && !self.has_byte(TechByte::CryoFoundry) {
                        return Err("LOCKED BYTE: Extract Deep Cryo-Foundry Core to unlock Heavy Armor Plating!".into());
                    }
                }
                "suspension" => {
                    if g.suspension == SuspensionKind::TrailingArm
                        && !self.has_byte(TechByte::ThermalRadar)
                    {
                        return Err("LOCKED BYTE: Extract Thermal Radar Pod to unlock Baja Trailing Arms!".into());
                    }
                }
                "drivetrain" => {
                    if g.drivetrain == DrivetrainArchetype::Locked4x4
                        && !self.has_byte(TechByte::LockedSpool)
                    {
                        return Err("LOCKED BYTE: Extract Locked Crawler Pod to unlock Locked 4x4 Spool!".into());
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// Apply dry-fit vs. committed-weld Junk accounting when modifying a Blueprint in the Service Bay!
    pub fn try_apply_build_cost(&mut self, new_bp: &Blueprint) -> Result<i32, String> {
        let new_cost = estimate_blueprint_junk_cost(new_bp);
        if !self.career_mode {
            self.current_rig_cost = new_cost;
            return Ok(0);
        }
        let old_cost = self.current_rig_cost;
        if new_cost > old_cost {
            let needed = new_cost - old_cost;
            if needed > self.junk_bits {
                return Err(format!(
                    "NEED {} MORE JUNK BITS (have {} Bits) — haul scrap or salvage from the yard!",
                    needed - self.junk_bits,
                    self.junk_bits
                ));
            }
            self.junk_bits -= needed;
            self.current_rig_cost = new_cost;
            Ok(-(needed as i32))
        } else if new_cost < old_cost {
            // Uncommitted dry-fit portion above `committed_rig_cost` refunds 100%;
            // cutting into committed/driven welds below `committed_rig_cost` refunds at `recycling_yield_pct()`!
            let dry_fit_refund = old_cost.saturating_sub(self.committed_rig_cost.max(new_cost));
            let committed_cut = self
                .committed_rig_cost
                .min(old_cost)
                .saturating_sub(new_cost);
            let yield_pct = self.recycling_yield_pct();
            let committed_refund = (committed_cut * yield_pct) / 100;
            let total_refund = dry_fit_refund + committed_refund;
            self.junk_bits += total_refund;
            self.committed_rig_cost = self.committed_rig_cost.min(new_cost);
            self.current_rig_cost = new_cost;
            Ok(total_refund as i32)
        } else {
            Ok(0)
        }
    }

    pub fn commit_welds_for_drive(&mut self) {
        if self.career_mode {
            self.committed_rig_cost = self.current_rig_cost;
        }
    }

    /// "Junk are the pennies, but if you have enough, you can scrape something together!"
    pub fn scrape_together_next_byte(&mut self) -> Result<TechByte, String> {
        let Some(&next_byte) = TechByte::ALL
            .iter()
            .find(|b| !self.unlocked_bytes.contains(b))
        else {
            return Err("ALL 5 TECH BYTES UNLOCKED — FULL FOUNDRY MASTERY ACHIEVED!".into());
        };
        if self.junk_bits < Self::BRUTE_FORCE_CRAFT_COST_BITS {
            return Err(format!(
                "Need {} Junk Bits to scrape together {} (have {} Bits).",
                Self::BRUTE_FORCE_CRAFT_COST_BITS,
                next_byte.title(),
                self.junk_bits
            ));
        }
        self.junk_bits -= Self::BRUTE_FORCE_CRAFT_COST_BITS;
        self.unlocked_bytes.push(next_byte);
        Ok(next_byte)
    }
}

/// Deterministic Junk Bit cost of a Blueprint beyond the free starter Cab Nucleus cradle.
pub fn estimate_blueprint_junk_cost(bp: &Blueprint) -> u32 {
    let mut cost = 0u32;
    if let Some(g) = &bp.grid_spec {
        cost += (g.cells.len().saturating_sub(3) as u32) * 32;
        for e in &g.engines {
            let vol = (e.size_cells[0] as u32) * (e.size_cells[1] as u32) * (e.size_cells[2] as u32);
            cost += vol.saturating_sub(2) * 68;
        }
        for w in &g.wheels {
            let size_factor = ((w.radius_m * w.width_m) / (0.38 * 0.28)).max(1.0);
            cost += ((size_factor - 1.0) * 65.0).round() as u32;
        }
        if g.wheels.len() > 4 {
            cost += ((g.wheels.len() - 4) as u32) * 55;
        }
        cost += match g.plating {
            PlatingMode::BareSkeleton => 0,
            PlatingMode::SheetSkin => 150,
            PlatingMode::HeavyArmor => 360,
        };
        for a in &g.accessories {
            cost += match a.kind {
                crate::grid_compiler::AccessoryKind::Winch => 40,
                crate::grid_compiler::AccessoryKind::Floodlight => 55,
                crate::grid_compiler::AccessoryKind::Deckhand => 85,
                crate::grid_compiler::AccessoryKind::RadarCam => 125,
            };
        }
        // Baseline starter winch + 1 lamp on Cab Nucleus is free (95 Bits allowance)
        cost.saturating_sub(95)
    } else {
        let extra_mass = (bp.nodes.len() as u32) * 25 + (bp.wheels.len() as u32) * 45;
        extra_mass.saturating_sub(260)
    }
}

pub struct SalvageStepForces {
    pub chassis_force_world: Vec3,
    pub chassis_torque_world: Vec3,
    pub winch_node_force: Option<(usize, Vec3)>,
    pub extra_alternator_kw: f32,
    pub rammer_impulse_world: Vec3,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SalvageSnapshot {
    pub career: CareerLedger,
    pub winch: WinchTelemetry,
    pub crew: DeckhandTelemetry,
    pub pods: Vec<SalvagePod>,
    pub junk_clusters: Vec<JunkCluster>,
    pub drones: Vec<PatrolDrone>,
    pub stealth_radius_m: f32,
    pub last_event: Option<String>,
}

pub struct SalvageWorld {
    pub enabled: bool,
    pub career: CareerLedger,
    pub winch_mode: WinchMode,
    pub winch_tier: WinchTier,
    pub winch_phase: WinchPhase,
    pub overload_timer_sec: f32,
    pub tension_kn: f32,
    pub active_draw_kw: f32,
    pub winch_world: Vec3,
    pub target_world: Option<Vec3>,
    pub aim_target_id: Option<u32>,
    pub aim_target_dist_m: f32,
    pub aim_in_range: bool,
    pub crew: DeckhandTelemetry,
    pub pods: Vec<SalvagePod>,
    pub junk_clusters: Vec<JunkCluster>,
    pub drones: Vec<PatrolDrone>,
    pub stealth_radius_m: f32,
    pub last_event: Option<String>,
    event_ttl_sec: f32,
    next_junk_id: u32,
}

impl Default for SalvageWorld {
    fn default() -> Self {
        Self::new()
    }
}

impl SalvageWorld {
    pub fn new() -> Self {
        let mut s = Self {
            enabled: true,
            career: CareerLedger::default(),
            winch_mode: WinchMode::AutoMag,
            winch_tier: WinchTier::Mk2ElectroHawser, // Sandbox starts with snappy Mk2; Career starts with Mk1!
            winch_phase: WinchPhase::Idle,
            overload_timer_sec: 0.0,
            tension_kn: 0.0,
            active_draw_kw: 0.0,
            winch_world: Vec3::new(0.0, 0.8, -1.5),
            target_world: None,
            aim_target_id: None,
            aim_target_dist_m: 0.0,
            aim_in_range: false,
            crew: DeckhandTelemetry {
                status: CrewStatus::Aboard,
                pos: [0.0, 0.8, 0.0],
                target_pod_id: None,
                recover_sec: 0.0,
            },
            pods: Vec::new(),
            junk_clusters: Vec::new(),
            drones: Vec::new(),
            stealth_radius_m: 18.5,
            last_event: None,
            event_ttl_sec: 0.0,
            next_junk_id: 500,
        };
        s.reset_expedition_field();
        s
    }

    pub fn set_event(&mut self, msg: impl Into<String>) {
        self.last_event = Some(msg.into());
        self.event_ttl_sec = 4.2;
    }

    pub fn start_career_mode(&mut self, starter_bp: &Blueprint) {
        let base_cost = estimate_blueprint_junk_cost(starter_bp);
        self.career = CareerLedger {
            career_mode: true,
            junk_bits: 540,
            committed_rig_cost: base_cost,
            current_rig_cost: base_cost,
            unlocked_bytes: Vec::new(),
            extracted_pods: 0,
            shattered_pods: 0,
        };
        self.winch_tier = WinchTier::Mk1ScrapWire;
        self.reset_expedition_field();
        self.set_event("SALVAGE RUN STARTED — 540 JUNK BITS · 60% RECYCLE YIELD · MK1 WIRE WINCH!");
    }

    pub fn set_sandbox_mode(&mut self, cur_bp: &Blueprint) {
        self.career.career_mode = false;
        self.career.current_rig_cost = estimate_blueprint_junk_cost(cur_bp);
        if self.winch_tier == WinchTier::Mk1ScrapWire {
            self.winch_tier = WinchTier::Mk2ElectroHawser;
        }
        self.set_event("SANDBOX UNLIMITED — ALL PARTS & WINCH TIERS UNLOCKED!");
    }

    pub fn reset_on_bay_return(&mut self) {
        self.winch_phase = WinchPhase::Idle;
        self.tension_kn = 0.0;
        self.active_draw_kw = 0.0;
        self.target_world = None;
        self.overload_timer_sec = 0.0;
        if self.crew.status != CrewStatus::NoBerth {
            self.crew.status = CrewStatus::Aboard;
            self.crew.target_pod_id = None;
            self.crew.recover_sec = 0.0;
        }
    }

    pub fn reset_expedition_field(&mut self) {
        self.reset_on_bay_return();
        let spawn_pod = |id: u32,
                         byte: TechByte,
                         name: &'static str,
                         mass_kg: f32,
                         he: [f32; 3],
                         x: f32,
                         z: f32,
                         intact_bits: u32,
                         shattered_bits: u32| {
            let y = sample_proving_yard(x, z).height + he[1];
            SalvagePod {
                id,
                byte,
                name: name.into(),
                mass_kg,
                half_extents: he,
                pos: [x, y, z],
                vel: [0.0, 0.0, 0.0],
                yaw_rad: 0.25 * (id as f32),
                integrity_pct: 100.0,
                state: PodState::InField,
                grounded: true,
                junk_intact_bits: intact_bits,
                junk_shattered_bits: shattered_bits,
            }
        };

        // Positioned in the West, East, and Deep North proving-yard salvage pockets
        // (100% clear of the Service Bay, center bollard test lane, and outer 6-station circuit!)
        self.pods = vec![
            spawn_pod(
                101,
                TechByte::WinchMk2,
                "MAG-HAWSER SPOOL (210kg)",
                210.0,
                [0.42, 0.36, 0.42],
                -11.5,
                -20.5,
                220,
                130,
            ),
            spawn_pod(
                102,
                TechByte::ThermalRadar,
                "THERMAL RADAR POD (360kg)",
                360.0,
                [0.48, 0.44, 0.48],
                -13.5,
                -41.0,
                310,
                180,
            ),
            spawn_pod(
                103,
                TechByte::PlasmaTorch,
                "PLASMA RECLAIMER (440kg)",
                440.0,
                [0.54, 0.46, 0.54],
                12.5,
                -35.0,
                380,
                210,
            ),
            spawn_pod(
                104,
                TechByte::LockedSpool,
                "CRAWLER SPOOL CASE (520kg)",
                520.0,
                [0.58, 0.48, 0.58],
                13.5,
                -71.0,
                440,
                240,
            ),
            spawn_pod(
                105,
                TechByte::CryoFoundry,
                "CRYO-FOUNDRY CORE (840kg)",
                840.0,
                [0.72, 0.62, 0.72],
                0.0,
                -75.0,
                680,
                360,
            ),
        ];

        let mk_junk = |id: u32, x: f32, z: f32, bits: u32| {
            let y = sample_proving_yard(x, z).height + 0.18;
            JunkCluster {
                id,
                pos: [x, y, z],
                bits,
                collected: false,
            }
        };
        self.junk_clusters = vec![
            mk_junk(201, -8.5, -13.5, 75),
            mk_junk(202, 9.0, -15.0, 85),
            mk_junk(203, -15.5, -30.0, 110),
            mk_junk(204, 15.0, -52.0, 125),
            mk_junk(205, -7.5, -69.0, 140),
        ];
        self.next_junk_id = 500;

        let mk_drone = |id: u32, hx: f32, hz: f32, r: f32, phase: f32| {
            let px = hx + phase.cos() * r;
            let pz = hz + phase.sin() * r;
            let py = sample_proving_yard(px, pz).height + 0.42;
            PatrolDrone {
                id,
                home: [hx, py, hz],
                patrol_radius_m: r,
                phase_rad: phase,
                pos: [px, py, pz],
                vel: [0.0, 0.0, 0.0],
                yaw_rad: 0.0,
                status: DroneStatus::Patrolling,
                cooldown_sec: 0.0,
                detect_radius_m: 18.5,
            }
        };
        self.drones = vec![
            mk_drone(301, 11.5, -36.5, 5.2, 0.0),
            mk_drone(302, -8.5, -73.5, 5.8, 1.8),
            mk_drone(303, 9.5, -74.0, 5.5, 4.1),
        ];
    }

    pub fn snapshot(&self) -> SalvageSnapshot {
        SalvageSnapshot {
            career: self.career.clone(),
            winch: WinchTelemetry {
                mode: self.winch_mode,
                tier: self.winch_tier,
                phase: self.winch_phase,
                winch_world: self.winch_world.to_array(),
                target_world: self.target_world.map(|v| v.to_array()),
                aim_target_id: self.aim_target_id,
                aim_target_dist_m: self.aim_target_dist_m,
                aim_in_range: self.aim_in_range,
                tension_kn: self.tension_kn,
                break_load_kn: self.winch_tier.break_load_kn(),
                active_draw_kw: self.active_draw_kw,
                crew_rigging_boost: self.crew.status == CrewStatus::RiggingSalvage,
            },
            crew: self.crew.clone(),
            pods: self.pods.clone(),
            junk_clusters: self.junk_clusters.clone(),
            drones: self.drones.clone(),
            stealth_radius_m: self.stealth_radius_m,
            last_event: self.last_event.clone(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        bp: &Blueprint,
        flex: &FrameFlexSolver,
        veh_pos: Vec3,
        veh_rot: Quat,
        veh_lin_vel: Vec3,
        veh_ang_vel: Vec3,
        com_local: Vec3,
        gross_mass_kg: f32,
        veh_impact_g: f32,
        power_efficiency: f32,
        floodlight_count: usize,
        circuit_active: bool,
        w_in: WinchInput,
        dt: f32,
    ) -> SalvageStepForces {
        let mut out = SalvageStepForces {
            chassis_force_world: Vec3::ZERO,
            chassis_torque_world: Vec3::ZERO,
            winch_node_force: None,
            extra_alternator_kw: 0.0,
            rammer_impulse_world: Vec3::ZERO,
        };
        if !self.enabled || circuit_active {
            return out;
        }

        if self.event_ttl_sec > 0.0 {
            self.event_ttl_sec = (self.event_ttl_sec - dt).max(0.0);
            if self.event_ttl_sec <= 0.0 {
                self.last_event = None;
            }
        }

        let local_to_world = |lp: Vec3| -> Vec3 {
            veh_pos + veh_rot.rotate_vec3(lp - com_local)
        };
        let world_to_local_vec = |wv: Vec3| -> Vec3 {
            veh_rot.conjugate().rotate_vec3(wv)
        };

        // 1. Resolve Active Vehicle Winch Fairlead World Position & Attached Frame Node Index
        let mut winch_mounts: Vec<(usize, Vec3)> = Vec::new();
        for m in &bp.mounts {
            if m.kind == MountKind::Winch {
                if let Some(nidx) = flex.nodes.iter().position(|n| n.node_id == m.node_id) {
                    if flex.nodes[nidx].connected_to_cab {
                        let np = flex.nodes[nidx].rest_pos
                            + flex.nodes[nidx].plastic_offset
                            + flex.nodes[nidx].elastic_disp;
                        winch_mounts.push((nidx, local_to_world(np + m.effective_offset())));
                    }
                }
            }
        }
        let has_winch_hardware = !winch_mounts.is_empty() || !self.career.career_mode;
        if winch_mounts.is_empty() && !flex.nodes.is_empty() {
            // In Sandbox mode on legacy reference cars without an explicit Winch mount, allow bumper tow hook!
            let cab_idx = flex.cab_node_idx.min(flex.nodes.len() - 1);
            let np = flex.nodes[cab_idx].rest_pos;
            winch_mounts.push((cab_idx, local_to_world(np + Vec3::new(0.0, 0.15, 1.15))));
        }

        // 2. Compute Stealth vs. Blazing Floodlight Signature Radius!
        let lights_blazing = w_in.night_mode && floodlight_count > 0 && power_efficiency > 0.2;
        let lights_off_stealth = w_in.night_mode && floodlight_count == 0;
        let winch_noise = if matches!(self.winch_phase, WinchPhase::Latching { .. } | WinchPhase::Tethered { .. }) {
            3.5
        } else {
            0.0
        };
        self.stealth_radius_m = if lights_off_stealth {
            8.5 + winch_noise
        } else if lights_blazing {
            27.5 + winch_noise
        } else {
            18.5 + winch_noise
        };

        // 3. FPS Biostasis Cab / Chase Reticle Target Acquisition
        let aim_dir = if w_in.aim_dir.length_sq() > 0.1 {
            w_in.aim_dir.normalize_or_zero()
        } else {
            veh_rot.rotate_vec3(Vec3::FORWARD)
        };
        let aim_orig = if w_in.aim_origin.length_sq() > 0.001 {
            w_in.aim_origin
        } else {
            veh_pos + Vec3::new(0.0, 1.2, 0.0)
        };

        let max_len = self.winch_tier.max_length_m();
        let mut best_aim: Option<(u32, f32, f32, Vec3)> = None;
        for p in &self.pods {
            if p.state != PodState::InField {
                continue;
            }
            let p_pos = Vec3::from_array(p.pos);
            // Distance from closest mounted winch fairlead
            let w_dist = winch_mounts
                .iter()
                .map(|(_, wp)| (*wp - p_pos).length())
                .fold(f32::INFINITY, f32::min);
            if w_dist > 48.0 {
                continue;
            }
            let to_pod = (p_pos - aim_orig).normalize_or_zero();
            let cos_a = aim_dir.dot(to_pod);
            // Prefer pods inside the FPS reticle cone; fallback to close proximity pods within cable reach
            let score = if cos_a > 0.84 {
                cos_a * 40.0 - w_dist * 0.45
            } else if w_dist <= max_len * 1.15 {
                8.0 - w_dist * 0.5
            } else {
                -999.0
            };
            if score > -100.0 && best_aim.map(|b| score > b.2).unwrap_or(true) {
                best_aim = Some((p.id, w_dist, score, p_pos));
            }
        }

        if let Some((pid, dist, _, _)) = best_aim {
            self.aim_target_id = Some(pid);
            self.aim_target_dist_m = dist;
            self.aim_in_range = has_winch_hardware && dist <= max_len;
        } else {
            self.aim_target_id = None;
            self.aim_target_dist_m = 0.0;
            self.aim_in_range = false;
        }

        // Pick the mounted winch closest to active/aimed pod
        let active_pod_pos = match self.winch_phase {
            WinchPhase::Latching { pod_id, .. } | WinchPhase::Tethered { pod_id, .. } => self
                .pods
                .iter()
                .find(|p| p.id == pod_id)
                .map(|p| Vec3::from_array(p.pos)),
            _ => best_aim.map(|b| b.3),
        };
        let (winch_node_idx, winch_world) = if let Some(tpos) = active_pod_pos {
            winch_mounts
                .iter()
                .copied()
                .min_by(|a, b| {
                    (a.1 - tpos)
                        .length()
                        .partial_cmp(&(b.1 - tpos).length())
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .unwrap_or((0, veh_pos))
        } else {
            winch_mounts.first().copied().unwrap_or((0, veh_pos))
        };
        self.winch_world = winch_world;

        // 4. Deckhand Crewman Dismount, Junk Scooping & High-Speed Rigging Assist ("Captain Never Leaves the Ship")
        let has_berth = bp.mounts.iter().any(|m| m.kind == MountKind::DeckhandBerth);
        let board_world = veh_pos + veh_rot.rotate_vec3(Vec3::new(1.15, 0.10, 0.35));
        if !has_berth {
            self.crew.status = CrewStatus::NoBerth;
            self.crew.pos = board_world.to_array();
            self.crew.target_pod_id = None;
        } else {
            if self.crew.status == CrewStatus::NoBerth {
                self.crew.status = CrewStatus::Aboard;
            }
            if w_in.deploy_crew_edge {
                match self.crew.status {
                    CrewStatus::Aboard => {
                        let target_pod = self.aim_target_id.or_else(|| {
                            self.pods
                                .iter()
                                .filter(|p| p.state == PodState::InField)
                                .min_by(|a, b| {
                                    let da = (Vec3::from_array(a.pos) - veh_pos).length();
                                    let db = (Vec3::from_array(b.pos) - veh_pos).length();
                                    da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                                })
                                .filter(|p| (Vec3::from_array(p.pos) - veh_pos).length() < 26.0)
                                .map(|p| p.id)
                        });
                        self.crew.status = if target_pod.is_some() {
                            CrewStatus::SprintingOut
                        } else {
                            CrewStatus::Returning
                        };
                        self.crew.pos = [
                            board_world.x,
                            sample_proving_yard(board_world.x, board_world.z).height + 0.45,
                            board_world.z,
                        ];
                        self.crew.target_pod_id = target_pod;
                        self.set_event("DECKHAND DEPLOYED — SPRINTING TO RIG SALVAGE & SCOOP JUNK!");
                    }
                    CrewStatus::SprintingOut | CrewStatus::RiggingSalvage => {
                        self.crew.status = CrewStatus::Returning;
                        self.set_event("RECALLING DECKHAND TO RUNNING BOARD!");
                    }
                    _ => {}
                }
            }

            match self.crew.status {
                CrewStatus::Aboard => {
                    self.crew.pos = board_world.to_array();
                }
                CrewStatus::KnockedDown => {
                    self.crew.recover_sec = (self.crew.recover_sec - dt).max(0.0);
                    if self.crew.recover_sec <= 0.0 {
                        self.crew.status = CrewStatus::Returning;
                    }
                }
                CrewStatus::SprintingOut | CrewStatus::RiggingSalvage => {
                    let mut cpos = Vec3::from_array(self.crew.pos);
                    // Recall automatically if Captain drives >24m away!
                    if (cpos - veh_pos).length() > 24.0 {
                        self.crew.status = CrewStatus::Returning;
                    } else if let Some(tid) = self.crew.target_pod_id {
                        if let Some(pod) = self
                            .pods
                            .iter()
                            .find(|p| p.id == tid && p.state == PodState::InField)
                        {
                            let ppos = Vec3::from_array(pod.pos);
                            let delta = Vec3::new(ppos.x - cpos.x, 0.0, ppos.z - cpos.z);
                            let d = delta.length();
                            if d > 1.35 {
                                let step = (6.0 * dt).min(d);
                                cpos += delta.normalize_or_zero() * step;
                                cpos.y = sample_proving_yard(cpos.x, cpos.z).height + 0.45;
                                self.crew.pos = cpos.to_array();
                                self.crew.status = CrewStatus::SprintingOut;
                            } else {
                                self.crew.status = CrewStatus::RiggingSalvage;
                                // Once cable finishes clamping onto this pod, Deckhand sprints back aboard!
                                if matches!(self.winch_phase, WinchPhase::Tethered { pod_id, .. } if pod_id == tid)
                                {
                                    self.crew.status = CrewStatus::Returning;
                                }
                            }
                        } else {
                            self.crew.status = CrewStatus::Returning;
                        }
                    } else {
                        self.crew.status = CrewStatus::Returning;
                    }
                }
                CrewStatus::Returning => {
                    let mut cpos = Vec3::from_array(self.crew.pos);
                    let delta = Vec3::new(board_world.x - cpos.x, 0.0, board_world.z - cpos.z);
                    let d = delta.length();
                    if d <= 2.35 && veh_lin_vel.length() < 9.5 {
                        self.crew.status = CrewStatus::Aboard;
                        self.crew.target_pod_id = None;
                        self.set_event("DECKHAND BACK ABOARD!");
                    } else {
                        let step = (6.6 * dt).min(d);
                        cpos += delta.normalize_or_zero() * step;
                        cpos.y = sample_proving_yard(cpos.x, cpos.z).height + 0.45;
                        self.crew.pos = cpos.to_array();
                    }
                }
                CrewStatus::NoBerth => {}
            }
        }

        // 5. Patrolling Scrap-Rammer Drones (Stealth vs. Combat Interruption!)
        let mut rammed_this_tick = false;
        let mut spawned_drone_junk: Vec<([f32; 3], u32)> = Vec::new();
        for d in &mut self.drones {
            if d.status == DroneStatus::Wrecked {
                continue;
            }
            d.detect_radius_m = self.stealth_radius_m;
            let mut dpos = Vec3::from_array(d.pos);
            let home = Vec3::from_array(d.home);
            let to_veh = Vec3::new(veh_pos.x - dpos.x, 0.0, veh_pos.z - dpos.z);
            let dist_veh = to_veh.length();
            let dist_home = Vec3::new(veh_pos.x - home.x, 0.0, veh_pos.z - home.z).length();

            // Do not enter the central 4-post Service Bay safe zone!
            let veh_in_bay = veh_pos.x.abs() < 7.0 && veh_pos.z.abs() < 7.0;

            match d.status {
                DroneStatus::Stunned => {
                    d.cooldown_sec = (d.cooldown_sec - dt).max(0.0);
                    dpos += Vec3::from_array(d.vel) * dt;
                    d.vel = (Vec3::from_array(d.vel) * (1.0 - 4.0 * dt).max(0.0)).to_array();
                    dpos.y = sample_proving_yard(dpos.x, dpos.z).height + 0.42;
                    d.pos = dpos.to_array();
                    if d.cooldown_sec <= 0.0 {
                        d.status = DroneStatus::Patrolling;
                    }
                }
                DroneStatus::Patrolling | DroneStatus::AlertPursuit => {
                    if !veh_in_bay && dist_veh <= d.detect_radius_m && dist_home <= 26.0 {
                        if d.status != DroneStatus::AlertPursuit {
                            d.status = DroneStatus::AlertPursuit;
                        }
                    } else if d.status == DroneStatus::AlertPursuit
                        && (veh_in_bay || dist_home > 28.5 || dist_veh > d.detect_radius_m + 6.0)
                    {
                        d.status = DroneStatus::Patrolling;
                    }

                    if d.status == DroneStatus::AlertPursuit {
                        let dir = to_veh.normalize_or_zero();
                        let speed = 11.2;
                        let step_v = dir * speed;
                        dpos += step_v * dt;
                        dpos.y = sample_proving_yard(dpos.x, dpos.z).height + 0.42;
                        d.vel = step_v.to_array();
                        d.yaw_rad = (-dir.x).atan2(-dir.z);
                        d.pos = dpos.to_array();

                        // Knock down exposed dismounted Deckhand if caught in the drone's path!
                        if matches!(
                            self.crew.status,
                            CrewStatus::SprintingOut | CrewStatus::RiggingSalvage | CrewStatus::Returning
                        ) {
                            let cpos = Vec3::from_array(self.crew.pos);
                            if (cpos - dpos).length() < 2.1 {
                                self.crew.status = CrewStatus::KnockedDown;
                                self.crew.recover_sec = 4.0;
                                rammed_this_tick = true;
                            }
                        }

                        // Vehicle vs. Scrap-Rammer Drone Collision!
                        if dist_veh < 2.35 {
                            let rel_v = (veh_lin_vel - step_v).length();
                            let hit_momentum = gross_mass_kg * rel_v;
                            let away = to_veh.normalize_or_zero();
                            if hit_momentum >= 14_500.0 && veh_lin_vel.length() > 7.5 {
                                // Heavy armored brawler SMASHES the patrol drone into scrap!
                                d.status = DroneStatus::Wrecked;
                                spawned_drone_junk.push((d.pos, 165));
                                out.rammer_impulse_world += -away * 4_200.0;
                            } else {
                                // Drone rams vehicle: interrupts active salvage latch & jolts chassis!
                                rammed_this_tick = true;
                                out.rammer_impulse_world += away * 11_500.0;
                                d.status = DroneStatus::Stunned;
                                d.cooldown_sec = 2.8;
                                d.vel = (-away * 6.5).to_array();
                            }
                        }
                    } else {
                        d.phase_rad = (d.phase_rad + 0.72 * dt) % std::f32::consts::TAU;
                        let target_x = home.x + d.phase_rad.cos() * d.patrol_radius_m;
                        let target_z = home.z + (d.phase_rad * 2.0).sin() * (d.patrol_radius_m * 0.65);
                        let move_dir =
                            Vec3::new(target_x - dpos.x, 0.0, target_z - dpos.z).normalize_or_zero();
                        let step_v = move_dir * 4.2;
                        dpos += step_v * dt;
                        dpos.y = sample_proving_yard(dpos.x, dpos.z).height + 0.42;
                        d.vel = step_v.to_array();
                        if move_dir.length_sq() > 0.01 {
                            d.yaw_rad = (-move_dir.x).atan2(-move_dir.z);
                        }
                        d.pos = dpos.to_array();
                    }
                }
                DroneStatus::Wrecked => {}
            }
        }
        for (jpos, bits) in spawned_drone_junk {
            let id = self.next_junk_id;
            self.next_junk_id += 1;
            self.junk_clusters.push(JunkCluster {
                id,
                pos: jpos,
                bits,
                collected: false,
            });
            self.set_event("SMASHED SCRAP-RAMMER DRONE — ZONE CLEARED (+165 JUNK DROPPED)!");
        }

        // 6. Dual-Mode Winch State Machine (AUTO-MAG vs. MANUAL HARPOON + Interruption + Cable Tension!)
        self.tension_kn = 0.0;
        self.active_draw_kw = 0.0;
        self.target_world = None;

        if w_in.release_edge && !matches!(self.winch_phase, WinchPhase::Idle) {
            self.winch_phase = WinchPhase::Cooldown { remaining_sec: 0.45 };
            self.set_event("WINCH CABLE RELEASED");
        }

        let crew_boosting = |pid: u32, crew: &DeckhandTelemetry| -> bool {
            crew.status == CrewStatus::RiggingSalvage && crew.target_pod_id == Some(pid)
        };

        match self.winch_phase {
            WinchPhase::Cooldown { remaining_sec } => {
                let rem = remaining_sec - dt;
                self.winch_phase = if rem <= 0.0 {
                    WinchPhase::Idle
                } else {
                    WinchPhase::Cooldown { remaining_sec: rem }
                };
            }
            WinchPhase::Idle => {
                if has_winch_hardware {
                    if self.winch_mode == WinchMode::ManualSkill {
                        if w_in.fire_edge {
                            if let Some(pid) = self.aim_target_id {
                                if self.aim_target_dist_m <= max_len + 0.8 {
                                    self.winch_phase = WinchPhase::Latching {
                                        pod_id: pid,
                                        progress: 0.0,
                                    };
                                } else {
                                    self.set_event(format!(
                                        "TARGET OUT OF WINCH REACH ({:.1}m > {:.1}m)!",
                                        self.aim_target_dist_m, max_len
                                    ));
                                }
                            }
                        }
                    } else if self.winch_mode == WinchMode::AutoMag {
                        // Auto-Mag starts magnetically when aimed target enters cable range at controllable speed
                        if let Some(pid) = self.aim_target_id {
                            let reach_bonus = if crew_boosting(pid, &self.crew) { 2.0 } else { 0.0 };
                            if self.aim_target_dist_m <= max_len + reach_bonus
                                && (veh_lin_vel.length() < 8.2 || w_in.fire_edge)
                            {
                                self.winch_phase = WinchPhase::Latching {
                                    pod_id: pid,
                                    progress: 0.0,
                                };
                            }
                        }
                    }
                }
            }
            WinchPhase::Latching { pod_id, mut progress } => {
                let pod_opt = self
                    .pods
                    .iter()
                    .find(|p| p.id == pod_id && p.state == PodState::InField)
                    .map(|p| Vec3::from_array(p.pos));

                if let Some(ppos) = pod_opt {
                    let dist = (winch_world - ppos).length();
                    self.target_world = Some(ppos + Vec3::new(0.0, 0.35, 0.0));
                    self.active_draw_kw = self.winch_tier.active_draw_kw() * 0.65;
                    out.extra_alternator_kw = self.active_draw_kw;

                    let reach_limit = max_len + if crew_boosting(pod_id, &self.crew) { 2.5 } else { 1.1 };
                    if rammed_this_tick || veh_impact_g > 1.80 {
                        self.winch_phase = WinchPhase::Cooldown { remaining_sec: 1.35 };
                        self.set_event("HIT INTERRUPTED SALVAGE LATCH — CLEAR THREAT OR GO STEALTH!");
                    } else if dist > reach_limit {
                        self.winch_phase = WinchPhase::Cooldown { remaining_sec: 0.75 };
                        self.set_event("LEFT CABLE CAPTURE RING — TOW LATCH BROKEN!");
                    } else {
                        let base_sec = match self.winch_mode {
                            WinchMode::AutoMag => self.winch_tier.auto_latch_sec(),
                            WinchMode::ManualSkill => self.winch_tier.manual_latch_sec(),
                        };
                        let crew_mult = if crew_boosting(pod_id, &self.crew) {
                            2.55
                        } else {
                            1.0
                        };
                        let pwr_mult = power_efficiency.clamp(0.45, 1.0);
                        progress += (dt / base_sec.max(0.2)) * crew_mult * pwr_mult;
                        if progress >= 1.0 {
                            self.overload_timer_sec = 0.0;
                            self.winch_phase = WinchPhase::Tethered {
                                pod_id,
                                cable_len_m: dist.clamp(1.15, max_len),
                            };
                            self.set_event("MAG-CLAMP LOCKED — HAUL SALVAGE BACK TO SERVICE BAY INTACT!");
                        } else {
                            self.winch_phase = WinchPhase::Latching { pod_id, progress };
                        }
                    }
                } else {
                    self.winch_phase = WinchPhase::Idle;
                }
            }
            WinchPhase::Tethered {
                pod_id,
                mut cable_len_m,
            } => {
                // Manual mode toggle-release if pressing F cleanly without holding reel, or handle reel_in / pay_out
                let Some(pidx) = self
                    .pods
                    .iter()
                    .position(|p| p.id == pod_id && p.state == PodState::InField)
                else {
                    self.winch_phase = WinchPhase::Idle;
                    return out;
                };

                let pod_pos = Vec3::from_array(self.pods[pidx].pos);
                let pod_vel = Vec3::from_array(self.pods[pidx].vel);
                let pod_hook = pod_pos + Vec3::new(0.0, self.pods[pidx].half_extents[1] * 0.85, 0.0);
                self.target_world = Some(pod_hook);

                let reel_spd = self.winch_tier.reel_speed_mps() * power_efficiency.clamp(0.45, 1.0);
                let mut actively_reeling = false;
                if self.winch_mode == WinchMode::ManualSkill {
                    if w_in.reel_in {
                        cable_len_m = (cable_len_m - reel_spd * dt).max(0.75);
                        actively_reeling = true;
                    } else if w_in.pay_out {
                        cable_len_m = (cable_len_m + reel_spd * 1.15 * dt).min(max_len);
                    }
                } else {
                    // AutoMag: smoothly reels snug to 1.45m when tension < 65% break limit; pays out slightly on harsh spikes
                    if w_in.reel_in {
                        cable_len_m = (cable_len_m - reel_spd * dt).max(0.80);
                        actively_reeling = true;
                    } else if w_in.pay_out {
                        cable_len_m = (cable_len_m + reel_spd * dt).min(max_len);
                    } else if cable_len_m > 1.55 {
                        cable_len_m = (cable_len_m - reel_spd * 0.68 * dt).max(1.55);
                        actively_reeling = true;
                    }
                }

                let delta = winch_world - pod_hook;
                let dist = delta.length();
                if dist > cable_len_m && dist > 1e-3 {
                    let dir = delta * (1.0 / dist); // Pod -> Vehicle Winch
                    let stretch = dist - cable_len_m;
                    let veh_winch_vel = veh_lin_vel + veh_ang_vel.cross(winch_world - veh_pos);
                    let v_sep = (pod_vel - veh_winch_vel).dot(-dir);
                    let raw_t_n = (26_000.0 * stretch + 3_200.0 * v_sep).max(0.0);
                    let break_kn = self.winch_tier.break_load_kn();
                    self.tension_kn = raw_t_n / 1000.0;

                    if actively_reeling || self.tension_kn > 1.2 {
                        self.active_draw_kw = self.winch_tier.active_draw_kw()
                            * (0.45 + 0.55 * (self.tension_kn / break_kn).clamp(0.0, 1.2));
                        out.extra_alternator_kw = self.active_draw_kw;
                    }

                    // Overload Cable Snap Check!
                    if self.tension_kn > break_kn {
                        self.overload_timer_sec += dt;
                        if self.overload_timer_sec > 0.06 || self.tension_kn > break_kn * 1.38 {
                            self.winch_phase = WinchPhase::Cooldown { remaining_sec: 1.5 };
                            self.overload_timer_sec = 0.0;
                            self.set_event(format!(
                                "WINCH CABLE SNAPPED AT {:.1} kN (LIMIT {:.0} kN) — UPGRADE HAWSER OR FEATHER THROTTLE!",
                                self.tension_kn, break_kn
                            ));
                        }
                    } else {
                        self.overload_timer_sec = (self.overload_timer_sec - 2.0 * dt).max(0.0);
                    }

                    if matches!(self.winch_phase, WinchPhase::Tethered { .. }) {
                        let capped_n = raw_t_n.min(break_kn * 1_350.0);
                        let f_on_pod = dir * capped_n;
                        let f_on_veh = -f_on_pod;

                        // Apply equal & opposite tension impulse to Salvage Pod and Vehicle Chassis + Frame Flex Node!
                        let inv_mp = 1.0 / self.pods[pidx].mass_kg.max(50.0);
                        let new_pvel = pod_vel + f_on_pod * (inv_mp * dt);
                        self.pods[pidx].vel = new_pvel.to_array();

                        out.chassis_force_world += f_on_veh;
                        out.chassis_torque_world += (winch_world - veh_pos).cross(f_on_veh);
                        let node_f_cap = gross_mass_kg * GRAVITY * 1.45;
                        let f_veh_flex = if capped_n > node_f_cap {
                            f_on_veh * (node_f_cap / capped_n)
                        } else {
                            f_on_veh
                        };
                        out.winch_node_force =
                            Some((winch_node_idx, world_to_local_vec(f_veh_flex)));
                        self.winch_phase = WinchPhase::Tethered {
                            pod_id,
                            cable_len_m,
                        };
                    }
                } else {
                    self.winch_phase = WinchPhase::Tethered {
                        pod_id,
                        cable_len_m,
                    };
                }
            }
        }

        // 7. Step 120 Hz Rigid-Body Salvage Pods, Integrity Shocks, Shatter-to-Junk & Service Bay Extraction!
        let mut newly_shattered_junk: Vec<([f32; 3], u32)> = Vec::new();
        let mut shattered_msg: Option<String> = None;
        let mut extracted_info: Option<(TechByte, String, u32, f32)> = None;

        for p in &mut self.pods {
            if p.state != PodState::InField {
                continue;
            }
            let pre_v = Vec3::from_array(p.vel);
            let mut pos = Vec3::from_array(p.pos);
            let mut vel = pre_v;

            // Gravity & air damping
            vel.y -= GRAVITY * dt;
            vel = vel * (1.0 - 0.18 * dt).max(0.0);

            // Direct vehicle bumper push contact if driving into a pod
            let to_pod = pos - veh_pos;
            let horiz_d = Vec3::new(to_pod.x, 0.0, to_pod.z).length();
            let min_sep = 1.35 + p.half_extents[0];
            if horiz_d < min_sep && horiz_d > 1e-3 && (pos.y - veh_pos.y).abs() < 1.35 {
                let push_n = Vec3::new(to_pod.x, 0.0, to_pod.z) * (1.0 / horiz_d);
                let pen = min_sep - horiz_d;
                let rel_vn = (vel - veh_lin_vel).dot(push_n);
                let f_push = (28_000.0 * pen - 2_400.0 * rel_vn.min(0.0)).max(0.0);
                vel += push_n * ((f_push / p.mass_kg) * dt);
                out.chassis_force_world += -push_n * (f_push * 0.65);
            }

            // Terrain contact & sliding friction
            let samp = sample_proving_yard(pos.x, pos.z);
            let bottom_y = pos.y - p.half_extents[1];
            if bottom_y <= samp.height + 0.01 {
                p.grounded = true;
                let pen = (samp.height - bottom_y).max(0.0);
                pos.y = samp.height + p.half_extents[1] - pen * 0.15;
                let vn = vel.dot(samp.normal);
                if vn < 0.0 {
                    vel -= samp.normal * (vn * 1.12);
                }
                let v_tan = vel - samp.normal * vel.dot(samp.normal);
                let tan_spd = v_tan.length();
                if tan_spd > 0.02 {
                    let mu = samp.surface.grip_mu() * 0.56;
                    let decel = (mu * GRAVITY * dt).min(tan_spd);
                    vel -= (v_tan * (1.0 / tan_spd)) * decel;
                    if tan_spd > 0.4 {
                        p.yaw_rad = (-v_tan.x).atan2(-v_tan.z);
                    }
                    // High-speed ground-drag abrasion chips fragile Salvage Integrity (hoisting off ground avoids this!)
                    if tan_spd > 10.5 {
                        p.integrity_pct -= (tan_spd - 10.5) * 2.8 * dt;
                    }
                }
            } else {
                p.grounded = false;
            }

            pos += vel * dt;
            p.pos = pos.to_array();
            p.vel = vel.to_array();

            // Impact G-shock integrity damage!
            let inst_g = (vel - pre_v).length() / (dt * GRAVITY);
            if inst_g > 3.6 {
                p.integrity_pct -= (inst_g - 3.6) * 8.5;
            }

            if p.integrity_pct <= 0.0 {
                p.integrity_pct = 0.0;
                p.state = PodState::ShatteredToJunk;
                self.career.shattered_pods += 1;
                if matches!(self.winch_phase, WinchPhase::Tethered { pod_id, .. } | WinchPhase::Latching { pod_id, .. } if pod_id == p.id)
                {
                    self.winch_phase = WinchPhase::Idle;
                }
                let each = (p.junk_shattered_bits / 3).max(25);
                for k in 0..3 {
                    let ang = (k as f32) * 2.094;
                    newly_shattered_junk.push((
                        [
                            pos.x + ang.cos() * 1.1,
                            samp.height + 0.18,
                            pos.z + ang.sin() * 1.1,
                        ],
                        each,
                    ));
                }
                shattered_msg = Some(format!(
                    "{} SHATTERED INTO {} JUNK BITS — SCOOP THE PENNIES!",
                    p.name,
                    each * 3
                ));
                continue;
            }

            // Check Service Bay Extraction Pad (`|x| < 5.7 && |z| < 5.7`)!
            if pos.x.abs() < 5.7 && pos.z.abs() < 5.7 {
                p.state = PodState::Extracted;
                let bonus_bits = ((p.junk_intact_bits as f32) * (0.5 + 0.5 * (p.integrity_pct / 100.0)))
                    .round() as u32;
                extracted_info = Some((p.byte, p.name.clone(), bonus_bits, p.integrity_pct));
                if matches!(self.winch_phase, WinchPhase::Tethered { pod_id, .. } | WinchPhase::Latching { pod_id, .. } if pod_id == p.id)
                {
                    self.winch_phase = WinchPhase::Idle;
                }
            }
        }

        for (jpos, bits) in newly_shattered_junk {
            let id = self.next_junk_id;
            self.next_junk_id += 1;
            self.junk_clusters.push(JunkCluster {
                id,
                pos: jpos,
                bits,
                collected: false,
            });
        }
        if let Some(msg) = shattered_msg {
            self.set_event(msg);
        }

        if let Some((byte, pname, bonus_bits, integ)) = extracted_info {
            self.career.extracted_pods += 1;
            self.career.junk_bits += bonus_bits;
            let is_new = !self.career.unlocked_bytes.contains(&byte);
            if is_new {
                self.career.unlocked_bytes.push(byte);
                if byte == TechByte::WinchMk2 && self.winch_tier < WinchTier::Mk2ElectroHawser {
                    self.winch_tier = WinchTier::Mk2ElectroHawser;
                } else if byte == TechByte::CryoFoundry {
                    self.winch_tier = WinchTier::Mk3HarpoonCrane;
                }
                self.set_event(format!(
                    "EXTRACTED {} ({:.0}% INTACT) → UNLOCKED {} + {} JUNK BITS!",
                    pname,
                    integ,
                    byte.title(),
                    bonus_bits
                ));
            } else {
                self.set_event(format!(
                    "EXTRACTED {} ({:.0}% INTACT) → +{} JUNK BITS!",
                    pname, integ, bonus_bits
                ));
            }
        }

        // 8. Collect Loose Junk Clusters (Vehicle proximity OR Dismounted Deckhand Runner!)
        let crew_outside = matches!(
            self.crew.status,
            CrewStatus::SprintingOut | CrewStatus::RiggingSalvage | CrewStatus::Returning
        );
        let crew_pos = Vec3::from_array(self.crew.pos);
        let mut scooped_bits = 0u32;
        for jc in &mut self.junk_clusters {
            if jc.collected {
                continue;
            }
            let jp = Vec3::from_array(jc.pos);
            let d_veh = Vec3::new(jp.x - veh_pos.x, 0.0, jp.z - veh_pos.z).length();
            let d_crew = if crew_outside {
                Vec3::new(jp.x - crew_pos.x, 0.0, jp.z - crew_pos.z).length()
            } else {
                999.0
            };
            if d_veh < 3.1 || d_crew < 3.8 {
                jc.collected = true;
                scooped_bits += jc.bits;
            }
        }
        if scooped_bits > 0 {
            self.career.junk_bits += scooped_bits;
            self.set_event(format!(
                "SCOOPED +{} JUNK BITS (POOL: {} BITS)",
                scooped_bits, self.career.junk_bits
            ));
        }

        out
    }
}
