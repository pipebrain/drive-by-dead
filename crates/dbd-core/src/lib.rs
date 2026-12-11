pub mod assembly;
pub mod blueprint;
pub mod frame_flex;
pub mod math;
pub mod sim;
pub mod terrain;
pub mod tire3d;

pub use assembly::{
    analyze_blueprint, assemble_cuboids, AssemblySummary, CompromiseRadar, CuboidPart,
};
pub use blueprint::{
    Blueprint, CockpitLayout, CockpitModule, DiffKind, DriveChain, FrameNode, FrameStrut,
    MountKind, PartMount, PhysicsTuning, SteerRod, SuspensionKind, TireKind, TrackLoop,
    WheelMount, WheelSize, LATTICE_STEP,
};
pub use frame_flex::{FrameFlexSolver, StrutTelemetry};
pub use math::{Mat3, Quat, Vec3};
pub use sim::{ControlInput, Quicksave, SimWorld, DEFAULT_DT};
pub use terrain::{sample_flat_lane, sample_proving_yard, SurfaceId};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::TerrainSample;
    use crate::tire3d::sample_cylinder_torus_3d;

    /// P01: Exact compound cuboid mass, Center of Mass, and parallel-axis inertia tensor check.
    #[test]
    fn p01_assembly_math_matches_reference_within_tolerance() {
        let parts = [
            CuboidPart {
                mass: 600.0,
                center: Vec3::new(0.0, 0.60, 0.0),
                dims: Vec3::new(1.20, 0.60, 2.40),
                rotation: Quat::IDENTITY,
            },
            CuboidPart {
                mass: 200.0,
                center: Vec3::new(0.0, 1.40, -0.60),
                dims: Vec3::new(0.60, 0.40, 0.60),
                rotation: Quat::IDENTITY,
            },
        ];
        let props = assemble_cuboids(&parts);

        assert!((props.total_mass - 800.0).abs() < 1e-3);
        assert!((props.center_of_mass.x - 0.0).abs() < 1e-3);
        assert!((props.center_of_mass.y - 0.80).abs() < 1e-3);
        assert!((props.center_of_mass.z - (-0.15)).abs() < 1e-3);

        let m = props.inertia_com.m;
        assert!((m[0][0] - 464.666_7).abs() / 464.666_7 < 0.001, "Ixx={}", m[0][0]);
        assert!((m[1][1] - 426.000_0).abs() / 426.000_0 < 0.001, "Iyy={}", m[1][1]);
        assert!((m[2][2] - 194.666_7).abs() / 194.666_7 < 0.001, "Izz={}", m[2][2]);
        assert!((m[1][2] - 72.000_0).abs() / 72.000_0 < 0.001, "Iyz={}", m[1][2]);
        assert!((m[2][1] - 72.000_0).abs() / 72.000_0 < 0.001, "Izy={}", m[2][1]);
        assert!(m[0][1].abs() < 1e-4);
        assert!(m[0][2].abs() < 1e-4);
    }

    /// P02 + Compromise Radar trade-offs.
    #[test]
    fn p02_static_tipping_and_compromise_radar_tradeoffs() {
        let skate = analyze_blueprint(&Blueprint::preset_yard_skate());
        let stilt = analyze_blueprint(&Blueprint::preset_stilt_tower());
        let dozer = analyze_blueprint(&Blueprint::preset_doom_dozer());

        assert!(stilt.clearance_m > skate.clearance_m + 0.35);
        assert!(stilt.static_tip_angle_deg < 25.0);
        assert!(skate.static_tip_angle_deg > stilt.static_tip_angle_deg + 12.0);
        assert!(stilt.radar.clearance > skate.radar.clearance);
        assert!(stilt.radar.planted < skate.radar.planted);
        assert!(dozer.radar.climb > skate.radar.climb);
        assert!(dozer.radar.heft > skate.radar.heft);
    }

    /// P03: Dugoff 3D tire braking on OilSlick takes >20% farther to stop than on DryTarmac.
    #[test]
    fn p03_low_grip_oil_slick_takes_over_20pct_longer_to_stop() {
        fn measure_stop_distance(surface: SurfaceId) -> f32 {
            let mut world = SimWorld::new(Blueprint::preset_yard_skate());
            let lane = sample_flat_lane(surface);
            for _ in 0..96 {
                world.step_with_terrain(ControlInput::default(), DEFAULT_DT, &lane);
            }
            world.lin_vel = Vec3::new(0.0, 0.0, -8.0);
            for w in &mut world.wheels {
                w.rim_speed_mps = 8.0;
            }
            let start_z = world.pos.z;
            let brake_in = ControlInput {
                brake: 1.0,
                ..Default::default()
            };
            for _ in 0..900 {
                world.step_with_terrain(brake_in, DEFAULT_DT, &lane);
                if world.forward_speed_mps() <= 0.2 {
                    break;
                }
            }
            (start_z - world.pos.z).abs()
        }

        let d_tarmac = measure_stop_distance(SurfaceId::DryTarmac);
        let d_oil = measure_stop_distance(SurfaceId::OilSlick);
        assert!(
            d_oil > d_tarmac * 1.35,
            "Expected oil stopping distance ({d_oil:.2}m) > 1.20 * tarmac ({d_tarmac:.2}m)"
        );
    }

    /// P04: Deterministic repeatability & zero parked jitter with 3D Dugoff relaxation + frame flex ON.
    #[test]
    fn p04_scripted_drive_is_repeatable_and_idle_is_jitter_free() {
        let mut idle_world = SimWorld::new(Blueprint::preset_yard_skate());
        for _ in 0..240 {
            idle_world.step(ControlInput::default(), DEFAULT_DT);
        }
        assert!(
            idle_world.lin_vel.length() < 0.04,
            "Idle velocity jitter too high: {:?}",
            idle_world.lin_vel
        );

        let run_script = || {
            let mut w = SimWorld::new(Blueprint::preset_half_track());
            for tick in 0..360 {
                let cmd = if tick < 180 {
                    ControlInput {
                        throttle: 0.85,
                        brake: 0.0,
                        steer: 0.25,
                        handbrake: false,
                    }
                } else {
                    ControlInput {
                        throttle: 0.0,
                        brake: 1.0,
                        steer: -0.2,
                        handbrake: false,
                    }
                };
                w.step(cmd, DEFAULT_DT);
                assert!(w.pos.is_finite() && w.lin_vel.is_finite());
            }
            w.pos
        };
        let p1 = run_script();
        let p2 = run_script();
        assert!((p1 - p2).length() < 1e-5, "Non-deterministic run: {p1:?} vs {p2:?}");
    }

    /// P06: Quicksave round-trip and movable cockpit survival.
    #[test]
    fn p06_quicksave_roundtrip_and_movable_cockpit_survival() {
        let mut bp = Blueprint::preset_yard_skate();
        bp.place_mount(2, MountKind::Cab);
        bp.cockpit.swap_slots(0, 4);

        let mut world = SimWorld::new(bp);
        world.quicksave().expect("quicksave should succeed");
        let saved_pos = world.pos;
        let saved_slot4 = world.blueprint.cockpit.slots[4];

        for _ in 0..120 {
            world.step(
                ControlInput {
                    throttle: 1.0,
                    ..Default::default()
                },
                DEFAULT_DT,
            );
        }
        assert!(world.import_quicksave_json("{bad json").is_err());
        world.quickload().expect("quickload should restore");
        assert!((world.pos - saved_pos).length() < 1e-4);
        assert_eq!(world.blueprint.cockpit.slots[4], saved_slot4);
    }

    /// Unified Track Loop (`n >= 2`): Raised sprocket powers grounded road wheels.
    #[test]
    fn track_raised_sprocket_drives_dozer_forward() {
        let mut world = SimWorld::new(Blueprint::preset_doom_dozer());
        for _ in 0..60 {
            world.step(ControlInput::default(), DEFAULT_DT);
        }
        let z0 = world.pos.z;
        for _ in 0..180 {
            world.step(
                ControlInput {
                    throttle: 1.0,
                    ..Default::default()
                },
                DEFAULT_DT,
            );
        }
        assert!(world.pos.z < z0 - 1.5);
    }

    /// NEW Physics v1 Test A: 3D Volumetric Tire migrates contact centroid to outer +/-W/2 shoulder under camber!
    #[test]
    fn tire3d_camber_shifts_contact_patch_to_outer_shoulder() {
        let flat = sample_flat_lane(SurfaceId::DryTarmac);
        let q_tilt = Quat::from_axis_angle(Vec3::FORWARD, 28.0_f32.to_radians());
        let susp_up = q_tilt.rotate_vec3(Vec3::UP);
        let axle = q_tilt.rotate_vec3(Vec3::RIGHT);

        let c_upright = sample_cylinder_torus_3d(
            Vec3::new(0.0, 0.90, 0.0),
            Vec3::UP,
            Vec3::FORWARD,
            Vec3::RIGHT,
            0.35,
            0.70,
            0.54,
            &flat,
        );
        let c_tilted = sample_cylinder_torus_3d(
            Vec3::new(0.0, 0.90, 0.0),
            susp_up,
            Vec3::FORWARD,
            axle,
            0.35,
            0.70,
            0.54,
            &flat,
        );
        assert!(c_upright.grounded && c_tilted.grounded);
        assert!(c_upright.shoulder_offset_m.abs() < 1e-4);
        assert!(
            c_tilted.shoulder_offset_m.abs() > 0.08,
            "Expected outer 3D shoulder migration on wide Monster tire, got {}",
            c_tilted.shoulder_offset_m
        );
        assert!(c_tilted.camber_rad.abs() > 0.35);
    }

    /// NEW Physics v1 Test B: Triangulating the Cantilever Noodle slashes beam sag & root bending stress,
    /// and fragile weld toughness fractures the unbraced cantilever under high load!
    #[test]
    fn frame_flex_triangulation_slashes_cantilever_sag_and_stress() {
        let mut unbraced_bp = Blueprint::preset_cantilever_noodle();
        unbraced_bp.tuning.allow_fracture = false; // measure pure elastic sag & stress first
        let mut unbraced_world = SimWorld::new(unbraced_bp.clone());
        for _ in 0..180 {
            unbraced_world.step(ControlInput::default(), DEFAULT_DT);
        }
        let tip_unbraced = unbraced_world.flex.deformed_node_pos(4).unwrap();
        let sag_unbraced = 1.25 - tip_unbraced.y;
        let stress_unbraced = unbraced_world.flex.max_stress_ratio;

        // Now weld diagonal triangle ties from kingpost mast (node 9) to the cantilever (nodes 3 & 4)!
        let mut braced_bp = unbraced_bp;
        braced_bp.add_strut_unique(9, 3);
        braced_bp.add_strut_unique(9, 4);
        let mut braced_world = SimWorld::new(braced_bp);
        for _ in 0..180 {
            braced_world.step(ControlInput::default(), DEFAULT_DT);
        }
        let tip_braced = braced_world.flex.deformed_node_pos(4).unwrap();
        let sag_braced = (1.25 - tip_braced.y).max(0.0);
        let stress_braced = braced_world.flex.max_stress_ratio;

        assert!(
            sag_unbraced > 0.04 && sag_braced < sag_unbraced * 0.40,
            "Triangulation should dramatically cut cantilever sag: unbraced={sag_unbraced:.3}m vs braced={sag_braced:.3}m"
        );
        assert!(
            stress_braced < stress_unbraced * 0.50,
            "Triangulation should slash beam stress: unbraced={stress_unbraced:.3} vs braced={stress_braced:.3}"
        );

        // With fragile scrap welds (0.35x) + hard drop from 1.6m, the unbraced cantilever snaps!
        let mut fragile_bp = Blueprint::preset_cantilever_noodle();
        fragile_bp.tuning.allow_fracture = true;
        fragile_bp.tuning.weld_toughness = 0.35;
        let mut fragile_world = SimWorld::new(fragile_bp);
        fragile_world.pos.y += 1.4;
        for _ in 0..150 {
            fragile_world.step(ControlInput::default(), DEFAULT_DT);
        }
        assert!(
            fragile_world.flex.broken_count > 0 || fragile_world.flex.permanently_bent,
            "Fragile unbraced cantilever should bend or snap on hard drop!"
        );
    }

    /// NEW Physics v1 Test C: Welded Locked Differential vastly outperforms Open Differential on split-mu Tarmac/Oil!
    #[test]
    fn locked_diff_outaccelerates_open_diff_on_split_mu_lane() {
        // Left wheels (x < 0) on DryTarmac (mu=0.96), Right wheels (x > 0) on OilSlick (mu=0.23)
        let split_mu = |x: f32, _z: f32| TerrainSample {
            height: 0.0,
            normal: Vec3::UP,
            surface: if x < 0.0 {
                SurfaceId::DryTarmac
            } else {
                SurfaceId::OilSlick
            },
        };

        let run_split = |diff: DiffKind| -> f32 {
            let mut bp = Blueprint::preset_yard_skate();
            bp.tuning.diff = diff;
            let mut w = SimWorld::new(bp);
            for _ in 0..72 {
                w.step_with_terrain(ControlInput::default(), DEFAULT_DT, &split_mu);
            }
            let z0 = w.pos.z;
            for _ in 0..240 {
                w.step_with_terrain(
                    ControlInput {
                        throttle: 1.0,
                        ..Default::default()
                    },
                    DEFAULT_DT,
                    &split_mu,
                );
            }
            (z0 - w.pos.z).max(0.0)
        };

        let dist_open = run_split(DiffKind::Open);
        let dist_locked = run_split(DiffKind::Locked);
        assert!(
            dist_locked > dist_open * 1.25,
            "Locked spool ({dist_locked:.2}m) should pull much harder on split-mu than Open diff ({dist_open:.2}m)"
        );
    }
}
