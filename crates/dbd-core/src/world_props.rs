use crate::assembly::{AssemblySummary, TUBE_WIDTH_M};
use crate::blueprint::{Blueprint, MountKind};
use crate::frame_flex::FrameFlexSolver;
use crate::math::{Quat, Vec3};
use crate::terrain::{
    sample_proving_yard, ARENA_X_MAX, ARENA_X_MIN, ARENA_Z_MAX, ARENA_Z_MIN,
};
use rapier3d::na::{DMatrix, Quaternion, UnitQuaternion};
use rapier3d::parry::shape::HeightFieldFlags;
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

const GROUP_TERRAIN: Group = Group::GROUP_1;
const GROUP_PROPS: Group = Group::GROUP_2;
const GROUP_VEHICLE: Group = Group::GROUP_3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PropKind {
    GantryPost,
    GantryBeam,
    HazardBeam,
    Bollard,
    HazardBollard,
    ChicaneCone,
    FrangibleGate,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PropTelemetry {
    pub id: u32,
    pub kind: PropKind,
    pub pos: [f32; 3],
    pub rot: [f32; 4],
    pub half_extents: [f32; 3],
    pub broken: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SavedPropBody {
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub broken: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorldPropsSnapshot {
    pub bodies: Vec<SavedPropBody>,
    pub intact_joints: Vec<bool>,
    pub broken_joint_count: usize,
    pub broken_gantry_joints: usize,
}

#[derive(Debug, Clone)]
struct PropEntry {
    id: u32,
    kind: PropKind,
    is_gantry: bool,
    half_extents: Vec3,
    body_handle: RigidBodyHandle,
    broken: bool,
}

#[derive(Debug, Clone)]
struct BreakableJointEntry {
    joint_handle: Option<ImpulseJointHandle>,
    prop_a_idx: Option<usize>,
    prop_b_idx: Option<usize>,
    max_lin_impulse: f32,
    max_ang_impulse: f32,
    /// Ductile plastic bending time constant [s] (0.0 = instant shear bolt, ~0.045s = ductile steel roof weld)
    ductile_hold_sec: f32,
    damage: f32,
    is_gantry: bool,
}

#[derive(Debug, Clone, Copy)]
enum VehicleColliderBinding {
    Mount { mount_idx: usize, node_idx: usize },
    Strut { strut_idx: usize, node_a: usize, node_b: usize },
    Wheel { wheel_idx: usize, node_idx: usize },
}

#[derive(Debug, Clone, Copy)]
struct BodyStateSnap {
    handle: RigidBodyHandle,
    pos: Isometry<f32>,
    linvel: Vector<f32>,
    angvel: Vector<f32>,
}

pub struct ChassisCollisionOutcome {
    pub had_contact: bool,
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub node_crash_forces_local: Vec<Vec3>,
}

pub struct RapierWorld {
    bodies: RigidBodySet,
    colliders: ColliderSet,
    impulse_joints: ImpulseJointSet,
    multibody_joints: MultibodyJointSet,
    islands: IslandManager,
    broad_phase: DefaultBroadPhase,
    narrow_phase: NarrowPhase,
    ccd_solver: CCDSolver,
    query_pipeline: QueryPipeline,
    physics_pipeline: PhysicsPipeline,
    integration_parameters: IntegrationParameters,

    ground_handle: RigidBodyHandle,
    chassis_handle: RigidBodyHandle,
    chassis_colliders: Vec<(ColliderHandle, VehicleColliderBinding)>,

    props: Vec<PropEntry>,
    joints: Vec<BreakableJointEntry>,
    pub telemetry: Vec<PropTelemetry>,
    pub broken_joint_count: usize,
    pub broken_gantry_joints: usize,
    pub broken_chicane_cones: usize,
    pub workshop_collapsed: bool,
}

impl Default for RapierWorld {
    fn default() -> Self {
        Self::new()
    }
}

impl RapierWorld {
    pub fn new() -> Self {
        let mut integration_parameters = IntegrationParameters::default();
        integration_parameters.dt = 1.0 / 120.0;
        // Single velocity step per 120 Hz tick with 8 internal PGS iterations so `joint.impulses`
        // captures 100% of the exact full-tick N*s and N*m*s constraint impulse without multi-substep overwrite!
        integration_parameters.num_solver_iterations = std::num::NonZeroUsize::new(1).unwrap();
        integration_parameters.num_internal_pgs_iterations = 8;

        let mut world = Self {
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            islands: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::new(),
            ccd_solver: CCDSolver::new(),
            query_pipeline: QueryPipeline::new(),
            physics_pipeline: PhysicsPipeline::new(),
            integration_parameters,
            ground_handle: RigidBodyHandle::invalid(),
            chassis_handle: RigidBodyHandle::invalid(),
            chassis_colliders: Vec::new(),
            props: Vec::new(),
            joints: Vec::new(),
            telemetry: Vec::new(),
            broken_joint_count: 0,
            broken_gantry_joints: 0,
            broken_chicane_cones: 0,
            workshop_collapsed: false,
        };
        world.init_static_terrain_and_chassis();
        world.spawn_workshop_and_bollards();
        world.refresh_telemetry();
        world
    }

    fn init_static_terrain_and_chassis(&mut self) {
        let ground_rb = RigidBodyBuilder::fixed().build();
        self.ground_handle = self.bodies.insert(ground_rb);

        // 112m x 144m proving-yard & 6-station circuit heightfield matching WebGL2 mesh 1:1 (1.0m cells):
        const NX: usize = 112;
        const NZ: usize = 144;
        let nrows = NZ + 1;
        let ncols = NX + 1;
        let span_x = ARENA_X_MAX - ARENA_X_MIN;
        let span_z = ARENA_Z_MAX - ARENA_Z_MIN;
        let center_x = 0.5 * (ARENA_X_MIN + ARENA_X_MAX);
        let center_z = 0.5 * (ARENA_Z_MIN + ARENA_Z_MAX);
        let mut heights = DMatrix::zeros(nrows, ncols);
        for i in 0..nrows {
            let z = ARENA_Z_MIN + (i as f32) * (span_z / NZ as f32);
            for j in 0..ncols {
                let x = ARENA_X_MIN + (j as f32) * (span_x / NX as f32);
                heights[(i, j)] = sample_proving_yard(x, z).height;
            }
        }

        let terrain_col = ColliderBuilder::heightfield_with_flags(
            heights,
            vector![span_x, 1.0, span_z],
            HeightFieldFlags::FIX_INTERNAL_EDGES,
        )
        .translation(vector![center_x, 0.0, center_z])
        .friction(0.78)
        .restitution(0.08)
        .collision_groups(InteractionGroups::new(GROUP_TERRAIN, GROUP_PROPS))
        .build();
        self.colliders
            .insert_with_parent(terrain_col, self.ground_handle, &mut self.bodies);

        // Dynamic vehicle chassis proxy body (gravity_scale = 0 because custom tire3d + suspension + aero
        // compute exact pre-collision velocities, while Rapier resolves 3D OBB collisions with props).
        let chassis_rb = RigidBodyBuilder::dynamic()
            .gravity_scale(0.0)
            .linear_damping(0.0)
            .angular_damping(0.0)
            .ccd_enabled(true)
            .can_sleep(false)
            .additional_mass_properties(MassProperties::new(
                point![0.0, 0.0, 0.0],
                1000.0,
                vector![450.0, 500.0, 250.0],
            ))
            .build();
        self.chassis_handle = self.bodies.insert(chassis_rb);
    }

    /// Remove and respawn all destructible workshop posts, roof lintels, and proving-yard bollards upright.
    pub fn reset_props(&mut self) {
        for j in self.joints.drain(..) {
            if let Some(jh) = j.joint_handle {
                self.impulse_joints.remove(jh, true);
            }
        }
        for p in self.props.drain(..) {
            self.bodies.remove(
                p.body_handle,
                &mut self.islands,
                &mut self.colliders,
                &mut self.impulse_joints,
                &mut self.multibody_joints,
                true,
            );
        }
        self.broken_joint_count = 0;
        self.broken_gantry_joints = 0;
        self.broken_chicane_cones = 0;
        self.workshop_collapsed = false;
        self.spawn_workshop_and_bollards();
        self.query_pipeline.update(&self.colliders);
        self.refresh_telemetry();
    }

    fn add_prop_box(
        &mut self,
        id: u32,
        kind: PropKind,
        is_gantry: bool,
        center: Vec3,
        half_extents: Vec3,
        mass_kg: f32,
    ) -> usize {
        let rb = RigidBodyBuilder::dynamic()
            .translation(vector![center.x, center.y, center.z])
            .linear_damping(0.18)
            .angular_damping(0.24)
            .ccd_enabled(true)
            .build();
        let handle = self.bodies.insert(rb);

        let col = ColliderBuilder::cuboid(half_extents.x, half_extents.y, half_extents.z)
            .mass(mass_kg)
            .friction(0.68)
            .restitution(0.12)
            .collision_groups(InteractionGroups::new(
                GROUP_PROPS,
                GROUP_TERRAIN | GROUP_PROPS | GROUP_VEHICLE,
            ))
            .build();
        self.colliders
            .insert_with_parent(col, handle, &mut self.bodies);

        let idx = self.props.len();
        self.props.push(PropEntry {
            id,
            kind,
            is_gantry,
            half_extents,
            body_handle: handle,
            broken: false,
        });
        idx
    }

    #[allow(clippy::too_many_arguments)]
    fn add_weld(
        &mut self,
        body1: RigidBodyHandle,
        prop_a_idx: Option<usize>,
        body2: RigidBodyHandle,
        prop_b_idx: Option<usize>,
        world_anchor: Vec3,
        max_lin_impulse: f32,
        max_ang_impulse: f32,
        ductile_hold_sec: f32,
        is_gantry: bool,
    ) {
        let p1 = *self.bodies[body1].translation();
        let p2 = *self.bodies[body2].translation();
        let anchor1 = point![
            world_anchor.x - p1.x,
            world_anchor.y - p1.y,
            world_anchor.z - p1.z
        ];
        let anchor2 = point![
            world_anchor.x - p2.x,
            world_anchor.y - p2.y,
            world_anchor.z - p2.z
        ];
        let joint = FixedJointBuilder::new()
            .local_anchor1(anchor1)
            .local_anchor2(anchor2)
            .contacts_enabled(true)
            .build();
        let jh = self.impulse_joints.insert(body1, body2, joint, true);
        self.joints.push(BreakableJointEntry {
            joint_handle: Some(jh),
            prop_a_idx,
            prop_b_idx,
            max_lin_impulse,
            max_ang_impulse,
            ductile_hold_sec,
            damage: 0.0,
            is_gantry,
        });
    }

    fn spawn_workshop_and_bollards(&mut self) {
        let mut next_id = 1_u32;

        // 1. 4-Post Service Bay Gantry Frame:
        //    4 vertical steel posts at x in {-5.6, +5.6}, z in {-5.2, +5.2}, y in [0.01 .. 4.21] (180 kg each)
        let post_coords = [
            (-5.6_f32, -5.2_f32), // 0: Front-Left (FL)
            (5.6_f32, -5.2_f32),  // 1: Front-Right (FR)
            (-5.6_f32, 5.2_f32),  // 2: Rear-Left (RL)
            (5.6_f32, 5.2_f32),   // 3: Rear-Right (RR)
        ];
        let mut post_indices = [0usize; 4];
        for (i, &(px, pz)) in post_coords.iter().enumerate() {
            post_indices[i] = self.add_prop_box(
                next_id,
                PropKind::GantryPost,
                true,
                Vec3::new(px, 2.11, pz),
                Vec3::new(0.20, 2.10, 0.20),
                180.0,
            );
            next_id += 1;
        }

        //    4 heavy overhead roof lintel I-beams (240 kg each = 960 kg total roof frame!):
        //    - Front Yellow Hazard Header (z = -5.2, spans full x in [-5.80 .. +5.80], y in [4.23 .. 4.63])
        //    - Rear Rust Header           (z = +5.2, spans full x in [-5.80 .. +5.80], y in [4.23 .. 4.63])
        //    - Left Side Lintel           (x = -5.6, fits cleanly between headers z in [-4.96 .. +4.96])
        //    - Right Side Lintel          (x = +5.6, fits cleanly between headers z in [-4.96 .. +4.96])
        let front_hdr = self.add_prop_box(
            next_id,
            PropKind::HazardBeam,
            true,
            Vec3::new(0.0, 4.43, -5.2),
            Vec3::new(5.80, 0.20, 0.21),
            240.0,
        );
        next_id += 1;

        let rear_hdr = self.add_prop_box(
            next_id,
            PropKind::GantryBeam,
            true,
            Vec3::new(0.0, 4.43, 5.2),
            Vec3::new(5.80, 0.20, 0.21),
            240.0,
        );
        next_id += 1;

        let left_lintel = self.add_prop_box(
            next_id,
            PropKind::GantryBeam,
            true,
            Vec3::new(-5.6, 4.43, 0.0),
            Vec3::new(0.19, 0.19, 4.96),
            240.0,
        );
        next_id += 1;

        let right_lintel = self.add_prop_box(
            next_id,
            PropKind::GantryBeam,
            true,
            Vec3::new(5.6, 4.43, 0.0),
            Vec3::new(0.19, 0.19, 4.96),
            240.0,
        );
        next_id += 1;

        let ground = self.ground_handle;

        // Floor anchor bolts: hold against static 960 kg roof (~35 N*s/tick) and light slow bumps
        // (< 4,300 N*s, e.g. 1,030 kg Yard Skate at <= 3.5 m/s), but shear when rammed by a heavy
        // Doom Dozer (1,515 kg at >= 5.2 m/s) or high-speed battering-ram rig!
        for (i, &(px, pz)) in post_coords.iter().enumerate() {
            let p_idx = post_indices[i];
            let p_body = self.props[p_idx].body_handle;
            self.add_weld(
                ground,
                None,
                p_body,
                Some(p_idx),
                Vec3::new(px, 0.01, pz),
                4_600.0,
                5_200.0,
                0.0,
                true,
            );
        }

        // Post-top cap welds: ductile structural steel gussets (45 ms plastic yield hold absorbs
        // 1-tick acoustic rings from light slow bumps, while snapping immediately if the post itself
        // rips out or within ~50 ms once an unsupported 480 kg roof corner cantilevers!).
        let post_top_pairs = [
            (post_indices[0], front_hdr, Vec3::new(-5.6, 4.22, -5.2)),
            (post_indices[1], front_hdr, Vec3::new(5.6, 4.22, -5.2)),
            (post_indices[2], rear_hdr, Vec3::new(-5.6, 4.22, 5.2)),
            (post_indices[3], rear_hdr, Vec3::new(5.6, 4.22, 5.2)),
        ];
        for (p_idx, hdr_idx, anchor) in post_top_pairs {
            let b1 = self.props[p_idx].body_handle;
            let b2 = self.props[hdr_idx].body_handle;
            self.add_weld(
                b1,
                Some(p_idx),
                b2,
                Some(hdr_idx),
                anchor,
                1_600.0,
                85.0,
                0.055,
                true,
            );
        }

        // Roof corner gusset welds tying left/right lintels into front/rear headers
        let roof_corners = [
            (left_lintel, front_hdr, Vec3::new(-5.6, 4.43, -4.98)),
            (left_lintel, rear_hdr, Vec3::new(-5.6, 4.43, 4.98)),
            (right_lintel, front_hdr, Vec3::new(5.6, 4.43, -4.98)),
            (right_lintel, rear_hdr, Vec3::new(5.6, 4.43, 4.98)),
        ];
        for (lin_idx, hdr_idx, anchor) in roof_corners {
            let b1 = self.props[lin_idx].body_handle;
            let b2 = self.props[hdr_idx].body_handle;
            self.add_weld(
                b1,
                Some(lin_idx),
                b2,
                Some(hdr_idx),
                anchor,
                2_100.0,
                95.0,
                0.065,
                true,
            );
        }

        // 2. Smashable Proving-Yard Distance & Ramp-Gate Bollards (38 kg breakaway steel posts)
        let bollards = [
            (0.0_f32, -18.0_f32, PropKind::HazardBollard),
            (0.0_f32, -28.0_f32, PropKind::Bollard),
            (0.0_f32, -38.0_f32, PropKind::HazardBollard),
            (-6.8_f32, -46.0_f32, PropKind::HazardBollard),
            (6.8_f32, -46.0_f32, PropKind::HazardBollard),
        ];
        for (bx, bz, kind) in bollards {
            let gy = sample_proving_yard(bx, bz).height;
            let hy = 0.68_f32;
            let b_idx = self.add_prop_box(
                next_id,
                kind,
                false,
                Vec3::new(bx, gy + hy + 0.01, bz),
                Vec3::new(0.14, hy, 0.14),
                38.0,
            );
            next_id += 1;
            let b_body = self.props[b_idx].body_handle;
            self.add_weld(
                ground,
                None,
                b_body,
                Some(b_idx),
                Vec3::new(bx, gy + 0.01, bz),
                480.0,
                340.0,
                0.0,
                false,
            );
        }

        // 3. Station 3 Frangible Crash-Test Gate across East Circuit Straight (x = 30.0, z = -84.0)
        // Bumper-height balsa/foam-core crash bar (0.52m height, 18 kg) so vehicles smash cleanly through without hood-vaulting!
        let fg_y = sample_proving_yard(30.0, -84.0).height;
        let fg_left = self.add_prop_box(
            next_id,
            PropKind::FrangibleGate,
            false,
            Vec3::new(26.8, fg_y + 0.46, -84.0),
            Vec3::new(0.11, 0.45, 0.11),
            16.0,
        );
        next_id += 1;
        let fg_right = self.add_prop_box(
            next_id,
            PropKind::FrangibleGate,
            false,
            Vec3::new(33.2, fg_y + 0.46, -84.0),
            Vec3::new(0.11, 0.45, 0.11),
            16.0,
        );
        next_id += 1;
        let fg_bar = self.add_prop_box(
            next_id,
            PropKind::FrangibleGate,
            false,
            Vec3::new(30.0, fg_y + 0.52, -84.0),
            Vec3::new(3.05, 0.09, 0.09),
            18.0,
        );
        next_id += 1;
        let b_fgl = self.props[fg_left].body_handle;
        let b_fgr = self.props[fg_right].body_handle;
        let b_fgb = self.props[fg_bar].body_handle;
        self.add_weld(ground, None, b_fgl, Some(fg_left), Vec3::new(26.8, fg_y + 0.01, -84.0), 190.0, 140.0, 0.0, false);
        self.add_weld(ground, None, b_fgr, Some(fg_right), Vec3::new(33.2, fg_y + 0.01, -84.0), 190.0, 140.0, 0.0, false);
        self.add_weld(b_fgl, Some(fg_left), b_fgb, Some(fg_bar), Vec3::new(26.9, fg_y + 0.52, -84.0), 110.0, 70.0, 0.0, false);
        self.add_weld(b_fgr, Some(fg_right), b_fgb, Some(fg_bar), Vec3::new(33.1, fg_y + 0.52, -84.0), 110.0, 70.0, 0.0, false);

        // 4. Station 5 ISO 3888-2 Moose-Test Double-Lane-Change Chicane Cones (West Return Leg, x ~ -30)
        // Entry funnel (z = -80): [-32.8, -27.2]
        // Offset left lane (z = -67): [-36.2, -30.2] + center blocker at -28.4
        // Exit recovery gate (z = -54): [-32.8, -27.2]
        let chicane_cones = [
            (-32.8_f32, -80.0_f32),
            (-27.2_f32, -80.0_f32),
            (-36.4_f32, -67.0_f32),
            (-29.6_f32, -67.0_f32),
            (-27.4_f32, -67.0_f32),
            (-32.8_f32, -54.0_f32),
            (-27.2_f32, -54.0_f32),
        ];
        for (cx, cz) in chicane_cones {
            let cy = sample_proving_yard(cx, cz).height;
            let c_idx = self.add_prop_box(
                next_id,
                PropKind::ChicaneCone,
                false,
                Vec3::new(cx, cy + 0.46, cz),
                Vec3::new(0.15, 0.45, 0.15),
                14.0,
            );
            next_id += 1;
            let c_body = self.props[c_idx].body_handle;
            self.add_weld(
                ground,
                None,
                c_body,
                Some(c_idx),
                Vec3::new(cx, cy + 0.01, cz),
                120.0,
                85.0,
                0.0,
                false,
            );
        }
    }

    /// Rebuild compound vehicle colliders on the dynamic chassis proxy whenever the blueprint changes.
    pub fn rebuild_vehicle_colliders(
        &mut self,
        bp: &Blueprint,
        summary: &AssemblySummary,
        flex: &FrameFlexSolver,
    ) {
        for (ch, _) in self.chassis_colliders.drain(..) {
            self.colliders
                .remove(ch, &mut self.islands, &mut self.bodies, false);
        }

        let gross_mass = summary.gross_mass.max(80.0);
        let ic = summary.sprung.inertia_com.m;
        let scale = (gross_mass / summary.sprung.total_mass.max(50.0)).clamp(1.0, 1.8);
        let ixx = (ic[0][0] * scale).max(40.0);
        let iyy = (ic[1][1] * scale).max(40.0);
        let izz = (ic[2][2] * scale).max(40.0);
        if let Some(rb) = self.bodies.get_mut(self.chassis_handle) {
            rb.set_additional_mass_properties(
                MassProperties::new(point![0.0, 0.0, 0.0], gross_mass, vector![ixx, iyy, izz]),
                true,
            );
        }

        let com = summary.sprung.center_of_mass;
        let groups = InteractionGroups::new(GROUP_VEHICLE, GROUP_PROPS);

        // 1. Mounted organs (Biostasis Cab, Motors, 200kg Slabs)
        for (mi, m) in bp.mounts.iter().enumerate() {
            let Some(node_idx) = flex.nodes.iter().position(|n| n.node_id == m.node_id) else {
                continue;
            };
            let np = flex.nodes[node_idx].rest_pos;
            let rel = np + m.effective_offset() - com;
            let half = m.effective_dims_m() * 0.5;
            let col = ColliderBuilder::cuboid(half.x, half.y, half.z)
                .density(0.0)
                .friction(0.45)
                .restitution(0.10)
                .translation(vector![rel.x, rel.y, rel.z])
                .collision_groups(groups)
                .user_data(node_idx as u128)
                .build();
            let ch = self
                .colliders
                .insert_with_parent(col, self.chassis_handle, &mut self.bodies);
            self.chassis_colliders
                .push((ch, VehicleColliderBinding::Mount { mount_idx: mi, node_idx }));
        }

        // 2. Structural steel tubes (so front battering-ram tubes & outriggers collide accurately!)
        for (si, s) in bp.struts.iter().enumerate() {
            let Some(ia) = flex.nodes.iter().position(|n| n.node_id == s.a) else {
                continue;
            };
            let Some(ib) = flex.nodes.iter().position(|n| n.node_id == s.b) else {
                continue;
            };
            let pa = flex.nodes[ia].rest_pos;
            let pb = flex.nodes[ib].rest_pos;
            let delta = pb - pa;
            let len = delta.length();
            if len < 0.05 {
                continue;
            }
            let mid = (pa + pb) * 0.5 - com;
            let q = Quat::from_rotation_arc(Vec3::new(0.0, 0.0, 1.0), delta * (1.0 / len));
            // Tag with whichever endpoint is farther from Cab CoM so front/side ram hits stress the tip node!
            let tip_idx = if (pa - com).length_sq() >= (pb - com).length_sq() {
                ia
            } else {
                ib
            };
            let iso = to_rapier_iso(mid, q);
            let hw = TUBE_WIDTH_M * 0.72;
            let col = ColliderBuilder::cuboid(hw, hw, len * 0.5)
                .density(0.0)
                .friction(0.42)
                .restitution(0.08)
                .position(iso)
                .collision_groups(groups)
                .user_data(tip_idx as u128)
                .build();
            let ch = self
                .colliders
                .insert_with_parent(col, self.chassis_handle, &mut self.bodies);
            self.chassis_colliders.push((
                ch,
                VehicleColliderBinding::Strut {
                    strut_idx: si,
                    node_a: ia,
                    node_b: ib,
                },
            ));
        }

        // 3. Upper/mid wheel & track hub bumpers (hits upright posts & bollards while leaving bottom rolling
        //    clearance so Monster tires & Dozer tracks climb cleanly over fallen 0.38m steel beams!)
        for (wi, w) in bp.wheels.iter().enumerate() {
            let Some(node_idx) = flex.nodes.iter().position(|n| n.node_id == w.node_id) else {
                continue;
            };
            let np = flex.nodes[node_idx].rest_pos + Vec3::new(w.lateral_offset_m(), 0.0, 0.0);
            let r = w.radius_m();
            let hw = w.width_m() * 0.52;
            let hub_rel = np - Vec3::new(0.0, w.rest_travel_m() * 0.62 - r * 0.24, 0.0) - com;
            let col = ColliderBuilder::cuboid(hw, r * 0.56, r * 0.86)
                .density(0.0)
                .friction(0.45)
                .restitution(0.10)
                .translation(vector![hub_rel.x, hub_rel.y, hub_rel.z])
                .collision_groups(groups)
                .user_data(node_idx as u128)
                .build();
            let ch = self
                .colliders
                .insert_with_parent(col, self.chassis_handle, &mut self.bodies);
            self.chassis_colliders
                .push((ch, VehicleColliderBinding::Wheel { wheel_idx: wi, node_idx }));
        }
    }

    /// Sync deformed / fractured frame geometry onto the vehicle's compound Rapier colliders.
    pub fn sync_vehicle_deformed_colliders(
        &mut self,
        bp: &Blueprint,
        summary: &AssemblySummary,
        flex: &FrameFlexSolver,
    ) {
        let com = summary.sprung.center_of_mass;
        for &(ch, binding) in &self.chassis_colliders {
            let Some(col) = self.colliders.get_mut(ch) else {
                continue;
            };
            match binding {
                VehicleColliderBinding::Mount { mount_idx, node_idx } => {
                    let Some(m) = bp.mounts.get(mount_idx) else {
                        col.set_enabled(false);
                        continue;
                    };
                    let Some(nf) = flex.nodes.get(node_idx) else {
                        col.set_enabled(false);
                        continue;
                    };
                    let active = nf.connected_to_cab || m.kind == MountKind::Cab;
                    col.set_enabled(active);
                    if active {
                        let p = nf.rest_pos + nf.plastic_offset + nf.elastic_disp
                            + m.effective_offset()
                            - com;
                        col.set_position_wrt_parent(Isometry::translation(p.x, p.y, p.z));
                    }
                }
                VehicleColliderBinding::Strut {
                    strut_idx,
                    node_a,
                    node_b,
                } => {
                    let broken = flex
                        .struts
                        .get(strut_idx)
                        .map(|s| s.broken)
                        .unwrap_or(true);
                    let active = !broken
                        && flex
                            .nodes
                            .get(node_a)
                            .map(|n| n.connected_to_cab)
                            .unwrap_or(false)
                        && flex
                            .nodes
                            .get(node_b)
                            .map(|n| n.connected_to_cab)
                            .unwrap_or(false);
                    col.set_enabled(active);
                    if active {
                        let pa = flex.nodes[node_a].rest_pos
                            + flex.nodes[node_a].plastic_offset
                            + flex.nodes[node_a].elastic_disp;
                        let pb = flex.nodes[node_b].rest_pos
                            + flex.nodes[node_b].plastic_offset
                            + flex.nodes[node_b].elastic_disp;
                        let delta = pb - pa;
                        let len = delta.length();
                        if len > 0.05 {
                            let mid = (pa + pb) * 0.5 - com;
                            let q = Quat::from_rotation_arc(
                                Vec3::new(0.0, 0.0, 1.0),
                                delta * (1.0 / len),
                            );
                            col.set_position_wrt_parent(to_rapier_iso(mid, q));
                        }
                    }
                }
                VehicleColliderBinding::Wheel { wheel_idx, node_idx } => {
                    let Some(w) = bp.wheels.get(wheel_idx) else {
                        col.set_enabled(false);
                        continue;
                    };
                    let Some(nf) = flex.nodes.get(node_idx) else {
                        col.set_enabled(false);
                        continue;
                    };
                    col.set_enabled(nf.connected_to_cab);
                    if nf.connected_to_cab {
                        let r = w.radius_m();
                        let np = nf.rest_pos
                            + nf.plastic_offset
                            + nf.elastic_disp
                            + Vec3::new(w.lateral_offset_m(), 0.0, 0.0);
                        let hub_rel =
                            np - Vec3::new(0.0, w.rest_travel_m() * 0.62 - r * 0.24, 0.0) - com;
                        col.set_position_wrt_parent(Isometry::translation(
                            hub_rel.x, hub_rel.y, hub_rel.z,
                        ));
                    }
                }
            }
        }
    }

    /// Downward raycast from wheel/track upper envelope onto fallen dynamic props (posts, beams, bollards)
    /// so 3D tires and tank tracks physically climb over collapsed workshop rubble!
    pub fn sample_rubble_surface(
        &self,
        probe_top_y: f32,
        terrain_h: f32,
        x: f32,
        z: f32,
    ) -> Option<(f32, Vec3, RigidBodyHandle)> {
        let max_toi = probe_top_y - terrain_h;
        if max_toi <= 0.02 {
            return None;
        }
        let ray = Ray::new(point![x, probe_top_y, z], vector![0.0, -1.0, 0.0]);
        let filter = QueryFilter::default()
            .groups(InteractionGroups::new(GROUP_VEHICLE, GROUP_PROPS));
        let (col_h, hit) = self.query_pipeline.cast_ray_and_get_normal(
            &self.bodies,
            &self.colliders,
            &ray,
            max_toi,
            false,
            filter,
        )?;
        // Reject toi == 0 / exit-bottom faces so tires never glitch-climb upright 4.2m columns
        // or overhead intact roof lintels!
        if hit.time_of_impact > 1e-4 && hit.normal.y > 0.38 {
            let hit_y = probe_top_y - hit.time_of_impact;
            if hit_y > terrain_h + 0.005 {
                let col = self.colliders.get(col_h)?;
                let parent = col.parent()?;
                let n = Vec3::new(hit.normal.x, hit.normal.y, hit.normal.z).normalize_or_zero();
                return Some((hit_y, n, parent));
            }
        }
        None
    }

    /// Apply equal-and-opposite tire/track contact impulse onto a fallen beam or bollard under the wheel.
    pub fn apply_wheel_impulse_to_prop(
        &mut self,
        body_handle: RigidBodyHandle,
        impulse_world: Vec3,
        point_world: Vec3,
    ) {
        if let Some(rb) = self.bodies.get_mut(body_handle) {
            rb.apply_impulse_at_point(
                vector![impulse_world.x, impulse_world.y, impulse_world.z],
                point![point_world.x, point_world.y, point_world.z],
                true,
            );
        }
    }

    fn snapshot_dynamic_bodies(&self) -> Vec<BodyStateSnap> {
        let mut out = Vec::with_capacity(self.props.len() + 1);
        if let Some(rb) = self.bodies.get(self.chassis_handle) {
            out.push(BodyStateSnap {
                handle: self.chassis_handle,
                pos: *rb.position(),
                linvel: *rb.linvel(),
                angvel: *rb.angvel(),
            });
        }
        for p in &self.props {
            if let Some(rb) = self.bodies.get(p.body_handle) {
                out.push(BodyStateSnap {
                    handle: p.body_handle,
                    pos: *rb.position(),
                    linvel: *rb.linvel(),
                    angvel: *rb.angvel(),
                });
            }
        }
        out
    }

    fn restore_dynamic_bodies(&mut self, snaps: &[BodyStateSnap]) {
        for s in snaps {
            if let Some(rb) = self.bodies.get_mut(s.handle) {
                rb.set_position(s.pos, true);
                rb.set_linvel(s.linvel, true);
                rb.set_angvel(s.angvel, true);
            }
        }
    }

    fn step_pipeline_once(&mut self, dt: f32) {
        self.integration_parameters.dt = dt;
        let gravity = vector![0.0, -9.81, 0.0];
        self.physics_pipeline.step(
            &gravity,
            &self.integration_parameters,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.ccd_solver,
            Some(&mut self.query_pipeline),
            &(),
            &(),
        );
    }

    /// Advance Rapier world by `dt`, evaluate breakable workshop/bollard welds with momentum-conserving
    /// fracture interpolation, and return chassis collision impulse + per-node structural crash loads.
    #[allow(clippy::too_many_arguments)]
    pub fn step_and_couple_chassis(
        &mut self,
        pos: Vec3,
        rot: Quat,
        v_pred: Vec3,
        w_pred: Vec3,
        gross_mass: f32,
        dt: f32,
        allow_workshop_break: bool,
        num_flex_nodes: usize,
    ) -> ChassisCollisionOutcome {
        if let Some(rb) = self.bodies.get_mut(self.chassis_handle) {
            rb.set_position(to_rapier_iso(pos, rot), true);
            rb.set_linvel(vector![v_pred.x, v_pred.y, v_pred.z], true);
            rb.set_angvel(vector![w_pred.x, w_pred.y, w_pred.z], true);
        }

        let pre_step = self.snapshot_dynamic_bodies();
        self.step_pipeline_once(dt);

        let locked_dv_sq = self
            .bodies
            .get(self.chassis_handle)
            .map(|rb| {
                let dv = rb.linvel() - vector![v_pred.x, v_pred.y, v_pred.z];
                let dw = rb.angvel() - vector![w_pred.x, w_pred.y, w_pred.z];
                dv.norm_squared() + dw.norm_squared()
            })
            .unwrap_or(0.0);

        // Inspect all active breakable joints for shear force or ductile bending torque overload!
        let mut newly_broken_any = false;
        let mut newly_broken_gantry = false;
        let mut max_overload = 0.0_f32;

        if allow_workshop_break {
            // Pass 0: Check floor anchor bolts (posts & bollards).
            // Pass 1: Check overhead roof welds (direct impact shear always active; cantilever bending
            //         fracture active as soon as at least one vertical support column has been knocked out!).
            for pass in 0..2 {
                let any_post_sheared = self
                    .props
                    .iter()
                    .any(|p| p.kind == PropKind::GantryPost && p.broken);

                for j_entry in &mut self.joints {
                    let is_roof_weld = j_entry.ductile_hold_sec > 0.0;
                    if (pass == 0 && is_roof_weld) || (pass == 1 && !is_roof_weld) {
                        continue;
                    }
                    let Some(jh) = j_entry.joint_handle else {
                        continue;
                    };
                    let Some(j) = self.impulse_joints.get(jh) else {
                        j_entry.joint_handle = None;
                        continue;
                    };
                    let imp = j.impulses;
                    let lin_imp = (imp[0] * imp[0] + imp[1] * imp[1] + imp[2] * imp[2]).sqrt();
                    let ang_imp = (imp[3] * imp[3] + imp[4] * imp[4] + imp[5] * imp[5]).sqrt();
                    let ratio_lin = lin_imp / j_entry.max_lin_impulse;
                    let ratio_ang = ang_imp / j_entry.max_ang_impulse;
                    let overload = ratio_lin.max(ratio_ang);

                    let attached_to_sheared_post = j_entry
                        .prop_a_idx
                        .map(|ia| {
                            self.props[ia].kind == PropKind::GantryPost && self.props[ia].broken
                        })
                        .unwrap_or(false)
                        || j_entry
                            .prop_b_idx
                            .map(|ib| {
                                self.props[ib].kind == PropKind::GantryPost && self.props[ib].broken
                            })
                            .unwrap_or(false);

                    let should_snap = if !is_roof_weld {
                        overload > 1.0
                    } else if attached_to_sheared_post {
                        // Post ripped out from underneath -> shear the post's top cap weld cleanly!
                        true
                    } else if ratio_lin > 2.0 {
                        // Direct high-force clothesline impact against an overhead header beam!
                        true
                    } else if any_post_sheared && ratio_ang > 1.0 {
                        // Missing column -> unsupported 11.2m roof beam cantilevers & snaps neighboring welds!
                        j_entry.damage +=
                            ((ratio_ang - 0.80).min(4.0) * dt) / j_entry.ductile_hold_sec;
                        j_entry.damage >= 1.0
                    } else {
                        j_entry.damage = (j_entry.damage - 3.0 * dt).max(0.0);
                        false
                    };

                    if should_snap {
                        self.impulse_joints.remove(jh, true);
                        j_entry.joint_handle = None;
                        self.broken_joint_count += 1;
                        newly_broken_any = true;
                        if !is_roof_weld {
                            max_overload = max_overload.max(overload.max(1.01));
                        } else if max_overload == 0.0 {
                            max_overload = overload.max(1.01);
                        }
                        if j_entry.is_gantry {
                            self.broken_gantry_joints += 1;
                            newly_broken_gantry = true;
                        }
                        if let Some(ia) = j_entry.prop_a_idx {
                            if !self.props[ia].broken && self.props[ia].kind == PropKind::ChicaneCone {
                                self.broken_chicane_cones += 1;
                            }
                            self.props[ia].broken = true;
                        }
                        if let Some(ib) = j_entry.prop_b_idx {
                            if !self.props[ib].broken && self.props[ib].kind == PropKind::ChicaneCone {
                                self.broken_chicane_cones += 1;
                            }
                            self.props[ib].broken = true;
                        }
                    }
                }
            }
        }

        if newly_broken_any {
            // Wake every gantry prop so cantilevered roof beams immediately sag and collapse under gravity!
            if newly_broken_gantry {
                for p in &self.props {
                    if p.is_gantry {
                        if let Some(rb) = self.bodies.get_mut(p.body_handle) {
                            rb.wake_up(true);
                        }
                    }
                }
            }

            // If the vehicle directly sheared a bolt/weld with excess momentum (overload > 1.05),
            // blend Locked (full fracture work J_break absorbed) and Free (post-fracture dynamic plow-through)
            // so a heavy Doom Dozer loses realistic bolt-shear momentum AND blasts cleanly through!
            if locked_dv_sq > 1e-6 && max_overload > 1.05 {
                let locked_state = self.snapshot_dynamic_bodies();
                let alpha = (1.0 / max_overload).clamp(0.08, 0.96);

                self.restore_dynamic_bodies(&pre_step);
                self.step_pipeline_once(dt);

                for s_locked in &locked_state {
                    if let Some(rb) = self.bodies.get_mut(s_locked.handle) {
                        let p_free = rb.position().translation.vector;
                        let p_lock = s_locked.pos.translation.vector;
                        let p_blend = p_free * (1.0 - alpha) + p_lock * alpha;

                        let r_free = rb.position().rotation;
                        let r_lock = s_locked.pos.rotation;
                        let r_blend = r_free.slerp(&r_lock, alpha);

                        let v_blend = rb.linvel() * (1.0 - alpha) + s_locked.linvel * alpha;
                        let w_blend = rb.angvel() * (1.0 - alpha) + s_locked.angvel * alpha;

                        rb.set_position(
                            Isometry::from_parts(Translation::from(p_blend), r_blend),
                            true,
                        );
                        rb.set_linvel(v_blend, true);
                        rb.set_angvel(w_blend, true);
                    }
                }
                self.query_pipeline.update(&self.colliders);
            }
        }

        self.refresh_telemetry();

        let mut node_crash_forces_local = vec![Vec3::ZERO; num_flex_nodes];
        let Some(chassis_rb) = self.bodies.get(self.chassis_handle) else {
            return ChassisCollisionOutcome {
                had_contact: false,
                pos,
                rot,
                lin_vel: v_pred,
                ang_vel: w_pred,
                node_crash_forces_local,
            };
        };

        let out_v = Vec3::new(
            chassis_rb.linvel().x,
            chassis_rb.linvel().y,
            chassis_rb.linvel().z,
        );
        let out_w = Vec3::new(
            chassis_rb.angvel().x,
            chassis_rb.angvel().y,
            chassis_rb.angvel().z,
        );
        let dv = out_v - v_pred;
        let dw = out_w - w_pred;
        let had_contact = dv.length_sq() > 1e-9 || dw.length_sq() > 1e-9;

        if !had_contact {
            return ChassisCollisionOutcome {
                had_contact: false,
                pos,
                rot,
                lin_vel: v_pred,
                ang_vel: w_pred,
                node_crash_forces_local,
            };
        }

        let iso = chassis_rb.position();
        let out_pos = Vec3::new(iso.translation.x, iso.translation.y, iso.translation.z);
        let rq = iso.rotation.quaternion();
        let out_rot = Quat::from_xyzw(rq.i, rq.j, rq.k, rq.w);

        // Route the 3D collision force F_crash = m * dv / dt into the impacted FrameFlexSolver nodes
        // so ramming a standing post with an unbraced cantilever tube visibly spikes beam stress & bends/snaps it!
        let f_crash_world = dv * (gross_mass / dt.max(1e-4));
        let f_crash_local = out_rot.conjugate().rotate_vec3(f_crash_world);

        let mut hit_nodes: Vec<usize> = Vec::new();
        for &(ch, _) in &self.chassis_colliders {
            let has_active_pair = self
                .narrow_phase
                .contact_pairs_with(ch)
                .any(|pair| pair.has_any_active_contact);
            if has_active_pair {
                if let Some(col) = self.colliders.get(ch) {
                    let ni = col.user_data as usize;
                    if ni < num_flex_nodes && !hit_nodes.contains(&ni) {
                        hit_nodes.push(ni);
                    }
                }
            }
        }

        if !hit_nodes.is_empty() {
            let share = 1.0 / (hit_nodes.len() as f32);
            for ni in hit_nodes {
                node_crash_forces_local[ni] += f_crash_local * share;
            }
        }

        ChassisCollisionOutcome {
            had_contact: true,
            pos: out_pos,
            rot: out_rot,
            lin_vel: out_v,
            ang_vel: out_w,
            node_crash_forces_local,
        }
    }

    pub fn export_snapshot(&self) -> WorldPropsSnapshot {
        let bodies = self
            .props
            .iter()
            .map(|p| {
                let rb = &self.bodies[p.body_handle];
                let t = rb.translation();
                let rq = rb.rotation().quaternion();
                let lv = rb.linvel();
                let av = rb.angvel();
                SavedPropBody {
                    pos: Vec3::new(t.x, t.y, t.z),
                    rot: Quat::from_xyzw(rq.i, rq.j, rq.k, rq.w),
                    lin_vel: Vec3::new(lv.x, lv.y, lv.z),
                    ang_vel: Vec3::new(av.x, av.y, av.z),
                    broken: p.broken,
                }
            })
            .collect();
        let intact_joints = self
            .joints
            .iter()
            .map(|j| j.joint_handle.is_some())
            .collect();
        WorldPropsSnapshot {
            bodies,
            intact_joints,
            broken_joint_count: self.broken_joint_count,
            broken_gantry_joints: self.broken_gantry_joints,
        }
    }

    pub fn restore_snapshot(&mut self, snap: &WorldPropsSnapshot) {
        self.reset_props();
        if snap.bodies.len() != self.props.len() || snap.intact_joints.len() != self.joints.len() {
            return;
        }
        for (i, sb) in snap.bodies.iter().enumerate() {
            self.props[i].broken = sb.broken;
            if let Some(rb) = self.bodies.get_mut(self.props[i].body_handle) {
                rb.set_position(to_rapier_iso(sb.pos, sb.rot), true);
                rb.set_linvel(vector![sb.lin_vel.x, sb.lin_vel.y, sb.lin_vel.z], true);
                rb.set_angvel(vector![sb.ang_vel.x, sb.ang_vel.y, sb.ang_vel.z], true);
            }
        }
        for (ji, &intact) in snap.intact_joints.iter().enumerate() {
            if !intact {
                if let Some(jh) = self.joints[ji].joint_handle.take() {
                    self.impulse_joints.remove(jh, true);
                }
            }
        }
        self.broken_joint_count = snap.broken_joint_count;
        self.broken_gantry_joints = snap.broken_gantry_joints;
        self.query_pipeline.update(&self.colliders);
        self.refresh_telemetry();
    }

    fn refresh_telemetry(&mut self) {
        self.telemetry.clear();
        let mut any_roof_dropped = false;
        for p in &self.props {
            let Some(rb) = self.bodies.get(p.body_handle) else {
                continue;
            };
            let t = rb.translation();
            let rq = rb.rotation().quaternion();
            if matches!(p.kind, PropKind::GantryBeam | PropKind::HazardBeam) && t.y < 3.45 {
                any_roof_dropped = true;
            }
            self.telemetry.push(PropTelemetry {
                id: p.id,
                kind: p.kind,
                pos: [t.x, t.y, t.z],
                rot: [rq.i, rq.j, rq.k, rq.w],
                half_extents: p.half_extents.to_array(),
                broken: p.broken,
            });
        }
        self.workshop_collapsed = any_roof_dropped || self.broken_gantry_joints >= 3;
    }
}

#[inline]
fn to_rapier_iso(pos: Vec3, rot: Quat) -> Isometry<f32> {
    let q = rot.normalize();
    let uq = UnitQuaternion::new_normalize(Quaternion::new(q.w, q.x, q.y, q.z));
    Isometry::from_parts(Translation::new(pos.x, pos.y, pos.z), uq)
}
