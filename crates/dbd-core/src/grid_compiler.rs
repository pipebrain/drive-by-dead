use crate::blueprint::{
    Blueprint, CockpitLayout, DiffKind, DriveChain, FrameNode, FrameStrut, MountKind, PartMount,
    PhysicsTuning, SteerRod, SuspensionKind, TireKind, WheelMount, WheelSize, SCHEMA_VERSION,
};
use crate::math::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub const GRID_CELL_M: f32 = 0.50;
pub const BASE_CHASSIS_Y_M: f32 = 0.75;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum CellShape {
    #[default]
    Block,
    WedgeFront,
    WedgeBack,
    SlopeSide,
}

impl CellShape {
    pub fn from_slug(s: &str) -> Self {
        match s {
            "wedge_front" | "wedge" => Self::WedgeFront,
            "wedge_back" => Self::WedgeBack,
            "slope_side" | "slope" => Self::SlopeSide,
            _ => Self::Block,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum DrivetrainArchetype {
    Fwd,
    Rwd,
    #[default]
    AwdLsd,
    Locked4x4,
}

impl DrivetrainArchetype {
    pub fn step(self, delta: i32) -> Self {
        let all = [Self::Fwd, Self::Rwd, Self::AwdLsd, Self::Locked4x4];
        let idx = all.iter().position(|&x| x == self).unwrap_or(2) as i32;
        let next = (idx + delta).rem_euclid(all.len() as i32) as usize;
        all[next]
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Fwd => "FRONT PULL (FWD)",
            Self::Rwd => "REAR PUSH (RWD)",
            Self::AwdLsd => "ALL-WHEEL (AWD)",
            Self::Locked4x4 => "LOCKED CRAWLER",
        }
    }

    pub fn diff_kind(self) -> DiffKind {
        match self {
            Self::Fwd => DiffKind::Open,
            Self::Rwd => DiffKind::LimitedSlip,
            Self::AwdLsd => DiffKind::LimitedSlip,
            Self::Locked4x4 => DiffKind::Locked,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PlatingMode {
    /// Leave compiled vehicle skeletal by default: minimum weight, 100% Cab visibility, exposed mechanics!
    #[default]
    BareSkeleton,
    /// Light painted scrap sheet-metal body panels with auto-carved wheel arches.
    SheetSkin,
    /// Thick bolted armor plating: high impact mass/heft, shutters cockpit sightlines unless Radar/Cam mounted.
    HeavyArmor,
}

impl PlatingMode {
    pub fn step(self, delta: i32) -> Self {
        let all = [Self::BareSkeleton, Self::SheetSkin, Self::HeavyArmor];
        let idx = all.iter().position(|&x| x == self).unwrap_or(0) as i32;
        let next = (idx + delta).rem_euclid(all.len() as i32) as usize;
        all[next]
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::BareSkeleton => "BARE SKELETON",
            Self::SheetSkin => "SCRAP SHEET SKIN",
            Self::HeavyArmor => "HEAVY ARMOR",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AccessoryKind {
    Floodlight,
    RadarCam,
    Winch,
    Deckhand,
}

impl AccessoryKind {
    pub fn from_slug(s: &str) -> Option<Self> {
        match s {
            "floodlight" | "light" => Some(Self::Floodlight),
            "radar_cam" | "radar" | "cam" => Some(Self::RadarCam),
            "winch" => Some(Self::Winch),
            "deckhand" | "crew" => Some(Self::Deckhand),
            _ => None,
        }
    }

    pub fn mount_kind(self) -> MountKind {
        match self {
            Self::Floodlight => MountKind::Floodlight,
            Self::RadarCam => MountKind::RadarCam,
            Self::Winch => MountKind::Winch,
            Self::Deckhand => MountKind::DeckhandBerth,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GridCell {
    pub pos: [i32; 3],
    #[serde(default)]
    pub shape: CellShape,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GridEngine {
    pub id: u32,
    pub cell: [i32; 3],
    /// Volumetric bounding box [Width, Height, Length] in 0.50m grid units (each 1..=4).
    pub size_cells: [u8; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GridWheel {
    pub id: u32,
    pub pos: [f32; 3],
    pub radius_m: f32,
    pub width_m: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub steerable: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub driven: Option<bool>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GridAccessory {
    pub id: u32,
    pub pos: [f32; 3],
    pub kind: AccessoryKind,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GridBlueprint {
    pub name: String,
    pub symmetry_x: bool,
    pub cab_cell: [i32; 3],
    pub cells: Vec<GridCell>,
    pub engines: Vec<GridEngine>,
    pub wheels: Vec<GridWheel>,
    pub accessories: Vec<GridAccessory>,
    #[serde(default)]
    pub drivetrain: DrivetrainArchetype,
    #[serde(default)]
    pub suspension: SuspensionKind,
    #[serde(default)]
    pub tire: TireKind,
    #[serde(default)]
    pub plating: PlatingMode,
    #[serde(default)]
    pub paint_swatch: u8,
    /// Computed during compile: sculpted hull cells overlapping wheel steering + travel arcs.
    #[serde(default)]
    pub clearance_cells: Vec<[i32; 3]>,
}

#[inline]
pub fn grid_cell_to_local(cell: [i32; 3]) -> Vec3 {
    Vec3::new(
        cell[0] as f32 * GRID_CELL_M,
        BASE_CHASSIS_Y_M + cell[1] as f32 * GRID_CELL_M,
        cell[2] as f32 * GRID_CELL_M,
    )
}

#[inline]
pub fn local_to_grid_cell(p: Vec3) -> [i32; 3] {
    [
        (p.x / GRID_CELL_M).round() as i32,
        ((p.y - BASE_CHASSIS_Y_M) / GRID_CELL_M).round() as i32,
        (p.z / GRID_CELL_M).round() as i32,
    ]
}

#[inline]
fn snap_quarter(v: f32) -> f32 {
    (v / 0.25).round() * 0.25
}

fn classify_wheel_size(radius_m: f32) -> WheelSize {
    if radius_m < 0.34 {
        WheelSize::Small
    } else if radius_m < 0.54 {
        WheelSize::Standard
    } else {
        WheelSize::Monster
    }
}

impl GridBlueprint {
    pub fn next_item_id(&self) -> u32 {
        let max_e = self.engines.iter().map(|e| e.id).max().unwrap_or(0);
        let max_w = self.wheels.iter().map(|w| w.id).max().unwrap_or(0);
        let max_a = self.accessories.iter().map(|a| a.id).max().unwrap_or(0);
        max_e.max(max_w).max(max_a) + 1
    }

    /// Flagship default starter rig: Sculpted skeletal scout buggy with volumetric V8, resizable wishbone wheels,
    /// front starter winch, and dual roof floodlights for pitch-night proving runs!
    pub fn preset_skeletal_runner() -> Self {
        let mut cells = Vec::new();
        // Lower structural spine & side sills (z = -3 .. +3 -> -1.5m .. +1.5m)
        for gz in -3..=3 {
            cells.push(GridCell {
                pos: [0, 0, gz],
                shape: if gz == -3 {
                    CellShape::WedgeFront
                } else if gz == 3 {
                    CellShape::WedgeBack
                } else {
                    CellShape::Block
                },
            });
            if gz >= -2 && gz <= 2 {
                for &gx in &[-1, 1] {
                    cells.push(GridCell {
                        pos: [gx, 0, gz],
                        shape: if gz == -2 {
                            CellShape::WedgeFront
                        } else if gz == 2 {
                            CellShape::WedgeBack
                        } else {
                            CellShape::SlopeSide
                        },
                    });
                }
            }
        }
        // Upper Warren truss hood/deck ridge (gives 2-layer 3D triangulation!)
        for gz in [-2, -1, 1, 2] {
            cells.push(GridCell {
                pos: [0, 1, gz],
                shape: if gz < 0 {
                    CellShape::WedgeFront
                } else {
                    CellShape::WedgeBack
                },
            });
        }

        Self {
            name: "Skeletal Scout Rig".into(),
            symmetry_x: true,
            cab_cell: [0, 0, 0],
            cells,
            engines: vec![GridEngine {
                id: 1,
                cell: [0, 0, -2],
                size_cells: [2, 1, 2], // 4-cell V8: 48 kW alternator, punchy torque!
            }],
            wheels: vec![
                GridWheel {
                    id: 10,
                    pos: [-0.90, 0.75, -1.25],
                    radius_m: 0.44,
                    width_m: 0.34,
                    steerable: Some(true),
                    driven: None,
                },
                GridWheel {
                    id: 11,
                    pos: [0.90, 0.75, -1.25],
                    radius_m: 0.44,
                    width_m: 0.34,
                    steerable: Some(true),
                    driven: None,
                },
                GridWheel {
                    id: 12,
                    pos: [-0.95, 0.75, 1.25],
                    radius_m: 0.48,
                    width_m: 0.38,
                    steerable: Some(false),
                    driven: None,
                },
                GridWheel {
                    id: 13,
                    pos: [0.95, 0.75, 1.25],
                    radius_m: 0.48,
                    width_m: 0.38,
                    steerable: Some(false),
                    driven: None,
                },
            ],
            accessories: vec![
                GridAccessory {
                    id: 20,
                    pos: [0.0, 0.75, -1.75],
                    kind: AccessoryKind::Winch,
                },
                GridAccessory {
                    id: 21,
                    pos: [-0.45, 1.85, -0.50],
                    kind: AccessoryKind::Floodlight,
                },
                GridAccessory {
                    id: 22,
                    pos: [0.45, 1.85, -0.50],
                    kind: AccessoryKind::Floodlight,
                },
                GridAccessory {
                    id: 23,
                    pos: [0.65, 1.00, 0.50],
                    kind: AccessoryKind::Deckhand,
                },
            ],
            drivetrain: DrivetrainArchetype::AwdLsd,
            suspension: SuspensionKind::Coilover,
            tire: TireKind::Pneumatic,
            plating: PlatingMode::BareSkeleton,
            paint_swatch: 0,
            clearance_cells: Vec::new(),
        }
    }

    /// Minimalist "Strip to Nucleus" seed: Sealed Biostasis Cab + 3-cell cradle + compact starter motor & 4 wheels.
    pub fn preset_cab_nucleus() -> Self {
        Self {
            name: "Biostasis Cab Nucleus".into(),
            symmetry_x: true,
            cab_cell: [0, 0, 0],
            cells: vec![
                GridCell {
                    pos: [0, 0, -1],
                    shape: CellShape::WedgeFront,
                },
                GridCell {
                    pos: [0, 0, 0],
                    shape: CellShape::Block,
                },
                GridCell {
                    pos: [0, 0, 1],
                    shape: CellShape::Block,
                },
            ],
            engines: vec![GridEngine {
                id: 1,
                cell: [0, 0, -1],
                size_cells: [1, 1, 2],
            }],
            wheels: vec![
                GridWheel {
                    id: 10,
                    pos: [-0.80, 0.75, -0.75],
                    radius_m: 0.38,
                    width_m: 0.28,
                    steerable: None,
                    driven: None,
                },
                GridWheel {
                    id: 11,
                    pos: [0.80, 0.75, -0.75],
                    radius_m: 0.38,
                    width_m: 0.28,
                    steerable: None,
                    driven: None,
                },
                GridWheel {
                    id: 12,
                    pos: [-0.80, 0.75, 0.75],
                    radius_m: 0.38,
                    width_m: 0.28,
                    steerable: None,
                    driven: None,
                },
                GridWheel {
                    id: 13,
                    pos: [0.80, 0.75, 0.75],
                    radius_m: 0.38,
                    width_m: 0.28,
                    steerable: None,
                    driven: None,
                },
            ],
            accessories: vec![
                GridAccessory {
                    id: 20,
                    pos: [0.0, 0.75, -1.00],
                    kind: AccessoryKind::Winch,
                },
                GridAccessory {
                    id: 21,
                    pos: [0.0, 1.85, -0.50],
                    kind: AccessoryKind::Floodlight,
                },
            ],
            drivetrain: DrivetrainArchetype::Rwd,
            suspension: SuspensionKind::Coilover,
            tire: TireKind::Pneumatic,
            plating: PlatingMode::BareSkeleton,
            paint_swatch: 1,
            clearance_cells: Vec::new(),
        }
    }

    /// Lift any existing tube-frame Blueprint into a sculptable GridBlueprint on demand!
    pub fn from_blueprint(bp: &Blueprint) -> Self {
        if let Some(existing) = &bp.grid_spec {
            return existing.clone();
        }
        let cab_pos = bp
            .cab_mount()
            .and_then(|m| bp.node_pos(m.node_id))
            .unwrap_or(Vec3::new(0.0, BASE_CHASSIS_Y_M, 0.0));
        let cab_cell = local_to_grid_cell(cab_pos);

        let mut cell_set = BTreeSet::new();
        cell_set.insert(cab_cell);
        for n in &bp.nodes {
            cell_set.insert(local_to_grid_cell(n.vec()));
        }
        for s in &bp.struts {
            if let (Some(pa), Some(pb)) = (bp.node_pos(s.a), bp.node_pos(s.b)) {
                let steps = ((pb - pa).length() / 0.45).ceil() as usize;
                for i in 1..steps {
                    let t = i as f32 / steps as f32;
                    cell_set.insert(local_to_grid_cell(pa * (1.0 - t) + pb * t));
                }
            }
        }
        let cells: Vec<GridCell> = cell_set
            .into_iter()
            .map(|pos| GridCell {
                pos,
                shape: CellShape::Block,
            })
            .collect();

        let mut next_id = 1u32;
        let mut engines = Vec::new();
        let mut accessories = Vec::new();
        let mut armor_count = 0usize;

        for m in &bp.mounts {
            let Some(np) = bp.node_pos(m.node_id) else {
                continue;
            };
            match m.kind {
                MountKind::Motor => {
                    let dims = m.effective_dims_m();
                    let w = ((dims.x / 0.46).round() as i32).clamp(1, 4) as u8;
                    let h = ((dims.y / 0.44).round() as i32).clamp(1, 4) as u8;
                    let l = ((dims.z / 0.46).round() as i32).clamp(1, 4) as u8;
                    engines.push(GridEngine {
                        id: next_id,
                        cell: local_to_grid_cell(np),
                        size_cells: [w.max(1), h.max(1), l.max(1)],
                    });
                    next_id += 1;
                }
                MountKind::Floodlight => {
                    accessories.push(GridAccessory {
                        id: next_id,
                        pos: (np + m.effective_offset()).to_array(),
                        kind: AccessoryKind::Floodlight,
                    });
                    next_id += 1;
                }
                MountKind::RadarCam => {
                    accessories.push(GridAccessory {
                        id: next_id,
                        pos: (np + m.effective_offset()).to_array(),
                        kind: AccessoryKind::RadarCam,
                    });
                    next_id += 1;
                }
                MountKind::Winch => {
                    accessories.push(GridAccessory {
                        id: next_id,
                        pos: (np + m.effective_offset()).to_array(),
                        kind: AccessoryKind::Winch,
                    });
                    next_id += 1;
                }
                MountKind::DeckhandBerth => {
                    accessories.push(GridAccessory {
                        id: next_id,
                        pos: (np + m.effective_offset()).to_array(),
                        kind: AccessoryKind::Deckhand,
                    });
                    next_id += 1;
                }
                MountKind::Armor => {
                    armor_count += 1;
                }
                _ => {}
            }
        }

        let mut wheels = Vec::new();
        for w in &bp.wheels {
            if let Some(np) = bp.node_pos(w.node_id) {
                let steerable = Some(bp.steer_rods.iter().any(|s| s.wheel_id == w.id));
                wheels.push(GridWheel {
                    id: next_id,
                    pos: [np.x + w.lateral_offset_m(), np.y, np.z],
                    radius_m: w.radius_m(),
                    width_m: w.width_m(),
                    steerable,
                    driven: None,
                });
                next_id += 1;
            }
        }

        // Infer drivetrain archetype from existing chains + diff
        let total_w = bp.wheels.len();
        let driven_w = bp
            .wheels
            .iter()
            .filter(|w| bp.chains.iter().any(|c| c.wheel_id == w.id))
            .count();
        let drivetrain = if driven_w >= total_w && total_w > 0 {
            if bp.tuning.diff == DiffKind::Locked {
                DrivetrainArchetype::Locked4x4
            } else {
                DrivetrainArchetype::AwdLsd
            }
        } else {
            let avg_driven_z: f32 = bp
                .wheels
                .iter()
                .filter(|w| bp.chains.iter().any(|c| c.wheel_id == w.id))
                .filter_map(|w| bp.node_pos(w.node_id).map(|p| p.z))
                .sum();
            if avg_driven_z < -0.05 {
                DrivetrainArchetype::Fwd
            } else {
                DrivetrainArchetype::Rwd
            }
        };

        let suspension = bp
            .wheels
            .first()
            .map(|w| w.suspension)
            .unwrap_or(SuspensionKind::Coilover);
        let tire = bp
            .wheels
            .first()
            .map(|w| w.tire)
            .unwrap_or(TireKind::Pneumatic);
        let plating = if armor_count > 6 {
            PlatingMode::HeavyArmor
        } else if armor_count > 0 {
            PlatingMode::SheetSkin
        } else {
            PlatingMode::BareSkeleton
        };

        Self {
            name: bp.name.clone(),
            symmetry_x: bp.symmetry_x,
            cab_cell,
            cells,
            engines,
            wheels,
            accessories,
            drivetrain,
            suspension,
            tire,
            plating,
            paint_swatch: 0,
            clearance_cells: Vec::new(),
        }
    }

    pub fn add_cell(&mut self, pos: [i32; 3], shape: CellShape) {
        let clamped = [
            pos[0].clamp(-7, 7),
            pos[1].clamp(-1, 7),
            pos[2].clamp(-10, 10),
        ];
        self.upsert_single_cell(clamped, shape);
        if self.symmetry_x && clamped[0] != 0 {
            self.upsert_single_cell([-clamped[0], clamped[1], clamped[2]], shape);
        }
    }

    fn upsert_single_cell(&mut self, pos: [i32; 3], shape: CellShape) {
        if let Some(c) = self.cells.iter_mut().find(|c| c.pos == pos) {
            c.shape = shape;
        } else {
            self.cells.push(GridCell { pos, shape });
        }
    }

    pub fn remove_cell(&mut self, pos: [i32; 3]) {
        if pos == self.cab_cell {
            return; // Cab Nucleus cannot be deleted!
        }
        self.cells.retain(|c| c.pos != pos);
        if self.symmetry_x && pos[0] != 0 {
            let mirror = [-pos[0], pos[1], pos[2]];
            if mirror != self.cab_cell {
                self.cells.retain(|c| c.pos != mirror);
            }
        }
    }

    pub fn place_or_resize_engine(&mut self, cell: [i32; 3], size_cells: [u8; 3]) -> u32 {
        let c = [
            cell[0].clamp(-6, 6),
            cell[1].clamp(-1, 6),
            cell[2].clamp(-9, 9),
        ];
        let sz = [
            size_cells[0].clamp(1, 4),
            size_cells[1].clamp(1, 4),
            size_cells[2].clamp(1, 4),
        ];
        let id = self.upsert_single_engine(c, sz);
        if self.symmetry_x && c[0] != 0 {
            self.upsert_single_engine([-c[0], c[1], c[2]], sz);
        }
        id
    }

    fn upsert_single_engine(&mut self, cell: [i32; 3], size_cells: [u8; 3]) -> u32 {
        if let Some(existing) = self.engines.iter_mut().find(|e| e.cell == cell) {
            existing.size_cells = size_cells;
            return existing.id;
        }
        let id = self.next_item_id();
        self.engines.push(GridEngine {
            id,
            cell,
            size_cells,
        });
        id
    }

    pub fn resize_engine_by_id(&mut self, engine_id: u32, size_cells: [u8; 3]) {
        let sz = [
            size_cells[0].clamp(1, 4),
            size_cells[1].clamp(1, 4),
            size_cells[2].clamp(1, 4),
        ];
        let Some(cell) = self.engines.iter().find(|e| e.id == engine_id).map(|e| e.cell) else {
            return;
        };
        for e in &mut self.engines {
            if e.id == engine_id
                || (self.symmetry_x && e.cell == [-cell[0], cell[1], cell[2]])
            {
                e.size_cells = sz;
            }
        }
    }

    pub fn remove_engine(&mut self, engine_id: u32) {
        let Some(cell) = self.engines.iter().find(|e| e.id == engine_id).map(|e| e.cell) else {
            return;
        };
        let mirror = [-cell[0], cell[1], cell[2]];
        self.engines.retain(|e| {
            !(e.id == engine_id || (self.symmetry_x && cell[0] != 0 && e.cell == mirror))
        });
    }

    pub fn place_or_update_wheel(&mut self, pos: [f32; 3], radius_m: f32, width_m: f32) -> u32 {
        let mut x = snap_quarter(pos[0]).clamp(-3.5, 3.5);
        if self.symmetry_x && x.abs() < 0.25 {
            x = -0.75;
        }
        let y = snap_quarter(pos[1]).clamp(0.25, 3.5);
        let z = snap_quarter(pos[2]).clamp(-4.5, 4.5);
        let r = radius_m.clamp(0.20, 0.90);
        let w = width_m.clamp(0.14, 0.72);

        let id = self.upsert_single_wheel([x, y, z], r, w);
        if self.symmetry_x && x.abs() > 0.12 {
            self.upsert_single_wheel([-x, y, z], r, w);
        }
        id
    }

    fn upsert_single_wheel(&mut self, pos: [f32; 3], radius_m: f32, width_m: f32) -> u32 {
        if let Some(existing) = self.wheels.iter_mut().find(|w| {
            (Vec3::from_array(w.pos) - Vec3::from_array(pos)).length() < 0.20
        }) {
            existing.pos = pos;
            existing.radius_m = radius_m;
            existing.width_m = width_m;
            return existing.id;
        }
        let id = self.next_item_id();
        self.wheels.push(GridWheel {
            id,
            pos,
            radius_m,
            width_m,
            steerable: None,
            driven: None,
        });
        id
    }

    pub fn resize_wheel_by_id(&mut self, wheel_id: u32, radius_m: f32, width_m: f32) {
        let r = radius_m.clamp(0.20, 0.90);
        let w = width_m.clamp(0.14, 0.72);
        let Some(pos) = self.wheels.iter().find(|wh| wh.id == wheel_id).map(|wh| wh.pos) else {
            return;
        };
        let mirror_pos = Vec3::new(-pos[0], pos[1], pos[2]);
        for wh in &mut self.wheels {
            if wh.id == wheel_id
                || (self.symmetry_x
                    && pos[0].abs() > 0.12
                    && (Vec3::from_array(wh.pos) - mirror_pos).length() < 0.22)
            {
                wh.radius_m = r;
                wh.width_m = w;
            }
        }
    }

    pub fn remove_wheel(&mut self, wheel_id: u32) {
        let Some(pos) = self.wheels.iter().find(|wh| wh.id == wheel_id).map(|wh| wh.pos) else {
            return;
        };
        let mirror_pos = Vec3::new(-pos[0], pos[1], pos[2]);
        self.wheels.retain(|wh| {
            !(wh.id == wheel_id
                || (self.symmetry_x
                    && pos[0].abs() > 0.12
                    && (Vec3::from_array(wh.pos) - mirror_pos).length() < 0.22))
        });
    }

    pub fn toggle_accessory(&mut self, pos: [f32; 3], kind: AccessoryKind) {
        let p = [
            snap_quarter(pos[0]).clamp(-3.5, 3.5),
            snap_quarter(pos[1]).clamp(0.25, 4.0),
            snap_quarter(pos[2]).clamp(-4.75, 4.75),
        ];
        let had = self.toggle_single_accessory(p, kind);
        let mirror_kind = matches!(kind, AccessoryKind::Floodlight);
        if self.symmetry_x && mirror_kind && p[0].abs() > 0.18 {
            let mp = [-p[0], p[1], p[2]];
            if had {
                self.accessories.retain(|a| {
                    !(a.kind == kind && (Vec3::from_array(a.pos) - Vec3::from_array(mp)).length() < 0.24)
                });
            } else {
                let _ = self.toggle_single_accessory(mp, kind);
            }
        }
    }

    fn toggle_single_accessory(&mut self, pos: [f32; 3], kind: AccessoryKind) -> bool {
        let pv = Vec3::from_array(pos);
        if let Some(idx) = self
            .accessories
            .iter()
            .position(|a| a.kind == kind && (Vec3::from_array(a.pos) - pv).length() < 0.24)
        {
            self.accessories.remove(idx);
            true
        } else {
            let id = self.next_item_id();
            self.accessories.push(GridAccessory { id, pos, kind });
            false
        }
    }

    pub fn step_option(&mut self, category: &str, delta: i32) {
        match category {
            "drivetrain" => self.drivetrain = self.drivetrain.step(delta),
            "suspension" => {
                let all = [
                    SuspensionKind::Coilover,
                    SuspensionKind::TrailingArm,
                    SuspensionKind::LiveAxle,
                ];
                let idx = all.iter().position(|&x| x == self.suspension).unwrap_or(0) as i32;
                self.suspension = all[(idx + delta).rem_euclid(all.len() as i32) as usize];
            }
            "tire" => {
                self.tire = if delta != 0 {
                    self.tire.cycle_next()
                } else {
                    self.tire
                };
            }
            "plating" => self.plating = self.plating.step(delta),
            "paint" => {
                self.paint_swatch = (self.paint_swatch as i32 + delta).rem_euclid(6) as u8;
            }
            _ => {}
        }
    }

    pub fn compile_default(&self) -> Blueprint {
        compile_grid_blueprint(self, CockpitLayout::default(), PhysicsTuning::default())
    }
}

/// Compile a sculpted `GridBlueprint` into a physical skeletal `Blueprint` (bounded 3D Warren truss,
/// raycasted wheel wishbones/axles, volumetric engines with alternator kW, plating & hardpoints).
pub fn compile_grid_blueprint(
    raw_grid: &GridBlueprint,
    cockpit: CockpitLayout,
    mut tuning: PhysicsTuning,
) -> Blueprint {
    let mut grid = raw_grid.clone();
    tuning.diff = grid.drivetrain.diff_kind();

    // 1. Flag wheel-arch clearance cells so body skin / armor carves clean wheel wells around tires!
    let mut clearance_set = BTreeSet::new();
    for w in &grid.wheels {
        let r = w.radius_m.clamp(0.20, 0.90);
        let wid = w.width_m.clamp(0.14, 0.72);
        let rest_travel = (0.14 + 0.72 * r).clamp(0.26, 0.78);
        let hub_rest_y = w.pos[1] - rest_travel * 0.65;
        let steer_pad = if w.steerable.unwrap_or(true) {
            0.16
        } else {
            0.06
        };
        for c in &grid.cells {
            if c.pos == grid.cab_cell {
                continue;
            }
            let cp = grid_cell_to_local(c.pos);
            let in_x = (cp.x - w.pos[0]).abs() < wid * 0.65 + 0.25;
            let in_z = (cp.z - w.pos[2]).abs() < r * 1.08 + steer_pad + 0.16;
            let in_y = cp.y >= hub_rest_y - r - 0.12 && cp.y <= w.pos[1] + r * 0.45 + 0.14;
            if in_x && in_z && in_y {
                clearance_set.insert(c.pos);
            }
        }
    }
    grid.clearance_cells = clearance_set.iter().copied().collect();

    // 2. Collect strictly bounded structural grid cells (Cab 2-layer roll-cage + player hull cells + engine cradles).
    let mut struct_cells = BTreeSet::new();
    struct_cells.insert(grid.cab_cell);
    struct_cells.insert([grid.cab_cell[0], grid.cab_cell[1] + 1, grid.cab_cell[2]]);

    for c in &grid.cells {
        struct_cells.insert(c.pos);
    }

    // Ensure every engine cradle is in struct_cells; if dropped floating in air, weld a 1-cell thin boom back to hull!
    for eng in &grid.engines {
        if !struct_cells.contains(&eng.cell) {
            bridge_cell_to_structure(eng.cell, &mut struct_cells);
        }
    }
    // Also ensure any disconnected floating hull island is tethered by a minimal 1-cell tube to the Cab component
    ensure_single_connected_truss(grid.cab_cell, &mut struct_cells);

    // 3. Allocate deterministic FrameNodes for every occupied structural cell
    let mut cell_to_node: BTreeMap<[i32; 3], u32> = BTreeMap::new();
    let mut nodes: Vec<FrameNode> = Vec::with_capacity(struct_cells.len() + grid.wheels.len());
    let mut next_id = 1u32;

    // Guarantee cab_cell gets node 1
    cell_to_node.insert(grid.cab_cell, next_id);
    nodes.push(FrameNode {
        id: next_id,
        pos: grid_cell_to_local(grid.cab_cell).to_array(),
    });
    next_id += 1;

    for &cell in &struct_cells {
        if cell == grid.cab_cell {
            continue;
        }
        cell_to_node.insert(cell, next_id);
        nodes.push(FrameNode {
            id: next_id,
            pos: grid_cell_to_local(cell).to_array(),
        });
        next_id += 1;
    }

    // 4. Auto-Generate Bounded 3D Spaceframe Truss (strictly inside struct_cells!)
    let mut strut_pairs = BTreeSet::new();
    let mut add_edge = |na: u32, nb: u32| {
        if na != nb {
            let (lo, hi) = if na < nb { (na, nb) } else { (nb, na) };
            strut_pairs.insert((lo, hi));
        }
    };

    for (&c, &nid) in &cell_to_node {
        let [gx, gy, gz] = c;
        // Orthogonal chords (+X, +Y, +Z)
        for nbr in [[gx + 1, gy, gz], [gx, gy + 1, gz], [gx, gy, gz + 1]] {
            if let Some(&nb_id) = cell_to_node.get(&nbr) {
                add_edge(nid, nb_id);
            }
        }

        // Side-elevation Y-Z Warren shear web (ONLY forms when hull is >= 2 cells tall at this bay!)
        let has_up = cell_to_node.get(&[gx, gy + 1, gz]).copied();
        let has_fwd = cell_to_node.get(&[gx, gy, gz + 1]).copied();
        let has_up_fwd = cell_to_node.get(&[gx, gy + 1, gz + 1]).copied();
        if has_up.is_some() || has_fwd.is_some() {
            if ((gy + gz).rem_euclid(2) == 0 || gz == grid.cab_cell[2] || gz + 1 == grid.cab_cell[2])
                && has_up_fwd.is_some()
            {
                add_edge(nid, has_up_fwd.unwrap());
            } else if let (Some(u), Some(f)) = (has_up, has_fwd) {
                add_edge(u, f);
            } else if let Some(uf) = has_up_fwd {
                add_edge(nid, uf);
            }
        }

        // Plan-view X-Z torsional shear web (ONLY forms when hull is >= 2 cells wide!)
        let has_right = cell_to_node.get(&[gx + 1, gy, gz]).copied();
        let has_right_fwd = cell_to_node.get(&[gx + 1, gy, gz + 1]).copied();
        if has_right.is_some() || has_fwd.is_some() {
            if (gx + gz).rem_euclid(2) == 0 {
                if let Some(rf) = has_right_fwd {
                    add_edge(nid, rf);
                } else if let (Some(r), Some(f)) = (has_right, has_fwd) {
                    add_edge(r, f);
                }
            } else if let (Some(r), Some(f)) = (has_right, has_fwd) {
                add_edge(r, f);
            } else if let Some(rf) = has_right_fwd {
                add_edge(nid, rf);
            }
        }

        // Bulkhead X-Y roll-cage diagonal (ONLY forms when hull is >= 2 wide AND >= 2 tall!)
        let has_right_up = cell_to_node.get(&[gx + 1, gy + 1, gz]).copied();
        if has_right.is_some() || has_up.is_some() {
            if gx < 0 {
                if let Some(ru) = has_right_up {
                    add_edge(nid, ru);
                } else if let (Some(r), Some(u)) = (has_right, has_up) {
                    add_edge(r, u);
                }
            } else if let (Some(r), Some(u)) = (has_right, has_up) {
                add_edge(r, u);
            } else if let Some(ru) = has_right_up {
                add_edge(nid, ru);
            }
        }
    }

    // 5. Mount Sealed Biostasis Cab Nucleus + Volumetric L*W*H Engines
    let mut mounts: Vec<PartMount> = Vec::new();
    let cab_node_id = cell_to_node[&grid.cab_cell];
    mounts.push(PartMount::simple(next_id, cab_node_id, MountKind::Cab));
    next_id += 1;

    let mut motor_mount_ids: Vec<(u32, Vec3)> = Vec::new();
    for eng in &grid.engines {
        let Some(&enode) = cell_to_node.get(&eng.cell) else {
            continue;
        };
        let ew = eng.size_cells[0].clamp(1, 4) as f32;
        let eh = eng.size_cells[1].clamp(1, 4) as f32;
        let el = eng.size_cells[2].clamp(1, 4) as f32;
        let vol = ew * eh * el;

        let dims = [ew * 0.46, eh * 0.44, el * 0.46];
        let offset = [0.0, 0.20 + (eh - 1.0) * 0.22, 0.0];
        let mass_kg = 95.0 * vol.powf(0.84);
        let power_scale = 0.62 * vol.powf(0.72);
        let alternator_kw = 8.0 + 10.0 * vol;

        let mid = next_id;
        next_id += 1;
        mounts.push(PartMount {
            id: mid,
            node_id: enode,
            kind: MountKind::Motor,
            dims_override: Some(dims),
            mass_override_kg: Some(mass_kg),
            offset_override: Some(offset),
            power_scale: Some(power_scale),
            alternator_kw: Some(alternator_kw),
        });
        motor_mount_ids.push((mid, grid_cell_to_local(eng.cell)));
    }

    // 6. Raycast Wheels Inward to Nearest Structural Truss Node (or weld skeletal suspension outrigger!)
    let core_node_count = nodes.len();
    let mut wheels: Vec<WheelMount> = Vec::with_capacity(grid.wheels.len());
    let mut wheel_positions: Vec<(u32, Vec3, Option<bool>, Option<bool>)> =
        Vec::with_capacity(grid.wheels.len());

    for gw in &grid.wheels {
        let w_pos = Vec3::from_array(gw.pos);
        // Search core structural nodes at matching (Y, Z) inward along X toward centerline
        let mut best_anchor: Option<(u32, Vec3, f32)> = None;
        for n in &nodes[..core_node_count] {
            let np = n.vec();
            let dy = (np.y - w_pos.y).abs();
            let dz = (np.z - w_pos.z).abs();
            if dy > 0.26 || dz > 0.26 {
                continue;
            }
            let same_side_inward = if w_pos.x < -0.10 {
                np.x <= 0.05 && np.x >= w_pos.x + 0.10
            } else if w_pos.x > 0.10 {
                np.x >= -0.05 && np.x <= w_pos.x - 0.10
            } else {
                np.x.abs() <= 0.15
            };
            if !same_side_inward {
                continue;
            }
            let lat_span = (w_pos.x - np.x).abs();
            if lat_span <= 1.05 {
                let score = lat_span + (dy + dz) * 2.0;
                if best_anchor.map(|b| score < b.2).unwrap_or(true) {
                    best_anchor = Some((n.id, np, score));
                }
            }
        }

        let (anchor_id, anchor_pos) = if let Some((aid, apos, _)) = best_anchor {
            // Tie shock pickup upward if an upper truss chord exists nearby for proper Baja shock-tower triangulation!
            for n in &nodes[..core_node_count] {
                let np = n.vec();
                if np.y > apos.y + 0.25
                    && np.y <= apos.y + 0.78
                    && (np.z - apos.z).abs() <= 0.55
                    && (np.x - apos.x).abs() <= 0.55
                {
                    add_edge(aid, n.id);
                }
            }
            (aid, apos)
        } else {
            // Wheel sits outside the sculpted block footprint -> weld a skeletal suspension pickup node!
            let inner_x = if w_pos.x.abs() > 0.45 {
                (w_pos.x.abs() - 0.40).clamp(0.25, 0.95) * w_pos.x.signum()
            } else {
                0.0
            };
            let pickup_pos = Vec3::new(inner_x, w_pos.y, w_pos.z);

            // Reuse existing pickup node if symmetric/coincident
            let existing_pickup = nodes
                .iter()
                .find(|n| (n.vec() - pickup_pos).length() < 0.08)
                .map(|n| (n.id, n.vec()));

            let (pid, ppos) = if let Some(found) = existing_pickup {
                found
            } else {
                let pid = next_id;
                next_id += 1;
                nodes.push(FrameNode {
                    id: pid,
                    pos: pickup_pos.to_array(),
                });
                (pid, pickup_pos)
            };

            // Connect pickup node to the 2 nearest core chassis truss nodes + nearest upper shock-tower node if present
            let mut nearest_core: Vec<(u32, Vec3, f32)> = nodes[..core_node_count]
                .iter()
                .map(|n| {
                    let np = n.vec();
                    // Prefer same-side or centerline nodes
                    let side_pen = if w_pos.x * np.x < -0.05 { 0.85 } else { 0.0 };
                    (n.id, np, (np - ppos).length() + side_pen)
                })
                .collect();
            nearest_core.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));
            for &(cid, _, _) in nearest_core.iter().take(2) {
                add_edge(pid, cid);
            }
            if let Some(&(upper_id, _, _)) = nearest_core
                .iter()
                .find(|&&(_, np, dist)| np.y > ppos.y + 0.25 && dist < 1.65)
            {
                add_edge(pid, upper_id);
            }
            (pid, ppos)
        };

        // Note: anchor_pos is at ppos; vertical/longitudinal delta is small, lateral wishbone span is exact!
        let wid = next_id;
        next_id += 1;
        let r = gw.radius_m.clamp(0.20, 0.90);
        let w = gw.width_m.clamp(0.14, 0.72);
        wheels.push(WheelMount {
            id: wid,
            node_id: anchor_id,
            size: classify_wheel_size(r),
            tire: grid.tire,
            suspension: grid.suspension,
            custom_radius_m: Some(r),
            custom_width_m: Some(w),
            hub_lateral_offset_m: Some(w_pos.x - anchor_pos.x),
        });
        wheel_positions.push((wid, Vec3::new(w_pos.x, anchor_pos.y, anchor_pos.z), gw.steerable, gw.driven));
    }

    // Cross-brace opposite left/right suspension pickup nodes on the same axle station
    for i in 0..nodes.len() {
        for j in (i + 1)..nodes.len() {
            let pa = nodes[i].vec();
            let pb = nodes[j].vec();
            if (pa.x + pb.x).abs() < 0.08
                && (pa.y - pb.y).abs() < 0.08
                && (pa.z - pb.z).abs() < 0.08
                && (pa.x - pb.x).abs() <= 1.25
            {
                add_edge(nodes[i].id, nodes[j].id);
            }
        }
    }

    // 7. Auto-Solve Steering & Drivetrain Chains
    let mut steer_rods = Vec::new();
    let mut chains = Vec::new();
    if !wheel_positions.is_empty() {
        let min_z = wheel_positions
            .iter()
            .map(|w| w.1.z)
            .fold(f32::INFINITY, f32::min);
        let max_z = wheel_positions
            .iter()
            .map(|w| w.1.z)
            .fold(f32::NEG_INFINITY, f32::max);
        let mid_z = 0.5 * (min_z + max_z);
        let span_z = (max_z - min_z).abs();

        for &(wid, wpos, steerable_opt, driven_opt) in &wheel_positions {
            let is_front = if span_z > 0.25 {
                wpos.z < mid_z - 0.08
            } else {
                true
            };
            let is_rear = if span_z > 0.25 {
                wpos.z > mid_z + 0.08
            } else {
                true
            };

            let should_steer = steerable_opt.unwrap_or(is_front && span_z > 0.25);
            if should_steer {
                steer_rods.push(SteerRod {
                    wheel_id: wid,
                    inverted: wpos.z > mid_z + 0.35,
                });
            }

            let archetype_drives = match grid.drivetrain {
                DrivetrainArchetype::Fwd => is_front,
                DrivetrainArchetype::Rwd => is_rear,
                DrivetrainArchetype::AwdLsd | DrivetrainArchetype::Locked4x4 => true,
            };
            let should_drive = driven_opt.unwrap_or(archetype_drives);
            if should_drive && !motor_mount_ids.is_empty() {
                // Connect wheel to nearest motor (or side-matched twin motor!)
                let best_motor = motor_mount_ids
                    .iter()
                    .min_by(|a, b| {
                        let da = (a.1 - wpos).length();
                        let db = (b.1 - wpos).length();
                        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .map(|m| m.0)
                    .unwrap();
                chains.push(DriveChain {
                    motor_id: best_motor,
                    wheel_id: wid,
                    reversed: false,
                });
            }
        }
    }

    // 8. Plating Skin / Heavy Armor Layer (only when player skins or armors their skeleton!)
    if grid.plating != PlatingMode::BareSkeleton {
        let cell_lookup: BTreeSet<[i32; 3]> = grid.cells.iter().map(|c| c.pos).collect();
        let panel_mass = match grid.plating {
            PlatingMode::BareSkeleton => 0.0,
            PlatingMode::SheetSkin => 11.0,
            PlatingMode::HeavyArmor => 32.0,
        };
        if grid.plating == PlatingMode::HeavyArmor {
            // Heavy armored Biostasis Cab window shutters
            mounts.push(PartMount {
                id: next_id,
                node_id: cab_node_id,
                kind: MountKind::Armor,
                dims_override: Some([1.32, 1.18, 1.40]),
                mass_override_kg: Some(115.0),
                offset_override: Some([0.0, 0.52, 0.0]),
                power_scale: None,
                alternator_kw: None,
            });
            next_id += 1;
        }
        for c in &grid.cells {
            if clearance_set.contains(&c.pos) {
                continue;
            }
            let [gx, gy, gz] = c.pos;
            let is_exterior = [
                [gx + 1, gy, gz],
                [gx - 1, gy, gz],
                [gx, gy + 1, gz],
                [gx, gy - 1, gz],
                [gx, gy, gz + 1],
                [gx, gy, gz - 1],
            ]
            .iter()
            .any(|nbr| !cell_lookup.contains(nbr));

            if is_exterior {
                if let Some(&nid) = cell_to_node.get(&c.pos) {
                    mounts.push(PartMount {
                        id: next_id,
                        node_id: nid,
                        kind: MountKind::Armor,
                        dims_override: Some([0.50, 0.50, 0.50]),
                        mass_override_kg: Some(panel_mass),
                        offset_override: Some([0.0, 0.0, 0.0]),
                        power_scale: None,
                        alternator_kw: None,
                    });
                    next_id += 1;
                }
            }
        }
    }

    // 9. Surface Hardpoints & Accessories (Floodlights, RadarCam, Starter Winch)
    for acc in &grid.accessories {
        let ap = Vec3::from_array(acc.pos);
        if let Some((nid, np)) = nodes
            .iter()
            .map(|n| (n.id, n.vec()))
            .min_by(|a, b| {
                (a.1 - ap)
                    .length()
                    .partial_cmp(&(b.1 - ap).length())
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
        {
            mounts.push(PartMount {
                id: next_id,
                node_id: nid,
                kind: acc.kind.mount_kind(),
                dims_override: None,
                mass_override_kg: None,
                offset_override: Some((ap - np).to_array()),
                power_scale: None,
                alternator_kw: None,
            });
            next_id += 1;
        }
    }

    let mut struts = Vec::with_capacity(strut_pairs.len());
    for (a, b) in strut_pairs {
        struts.push(FrameStrut {
            id: next_id,
            a,
            b,
        });
        next_id += 1;
    }

    Blueprint {
        schema_version: SCHEMA_VERSION,
        name: grid.name.clone(),
        symmetry_x: grid.symmetry_x,
        nodes,
        struts,
        mounts,
        wheels,
        chains,
        steer_rods,
        tracks: Vec::new(),
        cockpit,
        tuning,
        grid_spec: Some(grid),
    }
}

fn bridge_cell_to_structure(target: [i32; 3], struct_cells: &mut BTreeSet<[i32; 3]>) {
    let Some(&nearest) = struct_cells.iter().min_by_key(|c| {
        (c[0] - target[0]).abs() + (c[1] - target[1]).abs() + (c[2] - target[2]).abs()
    }) else {
        struct_cells.insert(target);
        return;
    };
    let mut cur = nearest;
    while cur != target {
        if cur[2] != target[2] {
            cur[2] += (target[2] - cur[2]).signum();
        } else if cur[0] != target[0] {
            cur[0] += (target[0] - cur[0]).signum();
        } else if cur[1] != target[1] {
            cur[1] += (target[1] - cur[1]).signum();
        }
        struct_cells.insert(cur);
    }
}

fn ensure_single_connected_truss(root: [i32; 3], struct_cells: &mut BTreeSet<[i32; 3]>) {
    loop {
        let mut visited = BTreeSet::new();
        let mut queue = vec![root];
        visited.insert(root);
        while let Some([gx, gy, gz]) = queue.pop() {
            for d in [
                [1, 0, 0],
                [-1, 0, 0],
                [0, 1, 0],
                [0, -1, 0],
                [0, 0, 1],
                [0, 0, -1],
            ] {
                let nbr = [gx + d[0], gy + d[1], gz + d[2]];
                if struct_cells.contains(&nbr) && visited.insert(nbr) {
                    queue.push(nbr);
                }
            }
        }
        if visited.len() >= struct_cells.len() {
            break;
        }
        // Find disconnected cell closest to visited component and bridge it with a 1-cell thin tube
        let mut best_pair: Option<([i32; 3], [i32; 3], i32)> = None;
        for &u in struct_cells.iter() {
            if visited.contains(&u) {
                continue;
            }
            for &v in &visited {
                let dist = (u[0] - v[0]).abs() + (u[1] - v[1]).abs() + (u[2] - v[2]).abs();
                if best_pair.map(|b| dist < b.2).unwrap_or(true) {
                    best_pair = Some((u, v, dist));
                }
            }
        }
        let Some((target, from, _)) = best_pair else {
            break;
        };
        let mut cur = from;
        while cur != target {
            if cur[2] != target[2] {
                cur[2] += (target[2] - cur[2]).signum();
            } else if cur[0] != target[0] {
                cur[0] += (target[0] - cur[0]).signum();
            } else if cur[1] != target[1] {
                cur[1] += (target[1] - cur[1]).signum();
            }
            struct_cells.insert(cur);
        }
    }
}
