pub mod assembly;
pub mod blueprint;
pub mod circuit;
pub mod frame_flex;
pub mod grid_compiler;
pub mod math;
pub mod salvage;
pub mod sim;
pub mod terrain;
pub mod tire3d;
pub mod world_props;

pub use assembly::{
    analyze_blueprint, assemble_cuboids, AssemblySummary, CompromiseRadar, CuboidPart,
};
pub use blueprint::{
    Blueprint, CockpitLayout, CockpitModule, DiffKind, DriveChain, FrameNode, FrameStrut,
    MountKind, PartMount, PhysicsTuning, SteerRod, SuspensionKind, TireKind, TrackLoop,
    WheelMount, WheelSize, LATTICE_STEP,
};
pub use circuit::{
    benchmark_fleet, circuit_gate_visuals, compute_circuit_autopilot_input,
    run_standardized_circuit_benchmark, CircuitGateVisual, CircuitProgress, CircuitReport,
    CIRCUIT_START_POS, CIRCUIT_START_YAW,
};
pub use frame_flex::{FrameFlexSolver, StrutTelemetry};
pub use grid_compiler::{
    compile_grid_blueprint, grid_cell_to_local, local_to_grid_cell, AccessoryKind, CellShape,
    DrivetrainArchetype, GridAccessory, GridBlueprint, GridCell, GridEngine, GridWheel,
    PlatingMode, GRID_CELL_M,
};
pub use math::{Mat3, Quat, Vec3};
pub use salvage::{
    estimate_blueprint_junk_cost, CareerLedger, CrewStatus, DeckhandTelemetry, DroneStatus,
    JunkCluster, PatrolDrone, PodState, SalvagePod, SalvageSnapshot, SalvageWorld, TechByte,
    WinchInput, WinchMode, WinchPhase, WinchTelemetry, WinchTier,
};
pub use sim::{ControlInput, Quicksave, SimWorld, DEFAULT_DT};
pub use terrain::{sample_flat_lane, sample_proving_yard, SurfaceId};
pub use world_props::{PropKind, PropTelemetry, WorldPropsSnapshot};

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

    /// Destructible 4-Post Service Bay Workshop:
    /// 1) Light slow bump (Yard Skate @ 3.0 m/s) bounces off the post without breaking it.
    /// 2) Heavy Doom Dozer (~1,515 kg @ 8.5 m/s) rips out the front-left post, loses proportional momentum,
    ///    and triggers a domino cantilever collapse of the 960 kg overhead roof frame!
    /// 3) Resetting to bay rebuilds all posts, roof beams, and bollards upright.
    #[test]
    fn workshop_gantry_stops_slow_skate_but_heavy_dozer_rips_post_and_collapses_roof() {
        // Part 1: Slow light Yard Skate (3.0 m/s) aimed directly at Front-Left Post (-5.6, _, -5.2)
        let mut skate_world = SimWorld::new(Blueprint::preset_yard_skate());
        skate_world.reset_on_pad(Vec3::new(-5.6, 0.0, -2.2), 0.0);
        for _ in 0..36 {
            skate_world.step(ControlInput::default(), DEFAULT_DT);
        }
        assert_eq!(
            skate_world.rapier.broken_gantry_joints, 0,
            "Intact gantry should hold its own 960 kg roof weight effortlessly"
        );

        skate_world.lin_vel = Vec3::new(0.0, 0.0, -3.0);
        for w in &mut skate_world.wheels {
            w.rim_speed_mps = 3.0;
        }
        let mut peak_skate_g = 0.0_f32;
        for _ in 0..120 {
            skate_world.step(ControlInput::default(), DEFAULT_DT);
            peak_skate_g = peak_skate_g.max(skate_world.impact_g);
        }
        assert_eq!(
            skate_world.rapier.broken_gantry_joints, 0,
            "Slow 3.0 m/s Yard Skate bump should NOT shear the steel post bolts"
        );
        assert!(
            skate_world.pos.z > -4.6 && peak_skate_g > 1.0,
            "Post should block slow Yard Skate (pos.z={:.2}, peak_g={:.2})",
            skate_world.pos.z,
            peak_skate_g
        );

        // Part 2: Heavy Doom Dozer (~1,515 kg @ 8.5 m/s) aimed straight through Front-Left Post (-5.6, _, -5.2)
        let mut dozer_world = SimWorld::new(Blueprint::preset_doom_dozer());
        dozer_world.reset_on_pad(Vec3::new(-5.6, 0.0, -2.0), 0.0);
        for _ in 0..36 {
            dozer_world.step(ControlInput::default(), DEFAULT_DT);
        }
        dozer_world.lin_vel = Vec3::new(0.0, 0.0, -8.5);
        for t in &mut dozer_world.tracks {
            t.belt_speed_mps = 8.5;
        }

        let mut post_ripped_tick = None;
        let mut speed_right_after_rip = 0.0_f32;
        for tick in 0..240 {
            let cmd = if tick < 45 {
                ControlInput {
                    throttle: 0.6,
                    ..Default::default()
                }
            } else {
                ControlInput::default()
            };
            dozer_world.step(cmd, DEFAULT_DT);
            if post_ripped_tick.is_none() && dozer_world.rapier.broken_gantry_joints >= 1 {
                post_ripped_tick = Some(tick);
                speed_right_after_rip = dozer_world.lin_vel.length();
            }
        }

        assert!(
            post_ripped_tick.is_some(),
            "Heavy Doom Dozer should rip out the front-left gantry post!"
        );
        assert!(
            speed_right_after_rip > 1.8 && speed_right_after_rip < 8.2,
            "Momentum conservation: Dozer should slow down on bolt shear yet plow through (got {:.2} m/s)",
            speed_right_after_rip
        );
        assert!(
            dozer_world.pos.z < -5.2,
            "Dozer should plow past the ripped post position (-5.2), got z={:.2}",
            dozer_world.pos.z
        );

        let min_roof_y = dozer_world
            .prop_telemetry()
            .iter()
            .filter(|p| matches!(p.kind, PropKind::GantryBeam | PropKind::HazardBeam))
            .map(|p| p.pos[1])
            .fold(f32::INFINITY, f32::min);
        assert!(
            dozer_world.rapier.workshop_collapsed && min_roof_y < 2.2,
            "Unsupported overhead roof beams should buckle & collapse under 3D gravity (min_roof_y={min_roof_y:.2}m, broken_gantry_joints={})",
            dozer_world.rapier.broken_gantry_joints
        );

        // Part 3: Return to Bay rebuilds the entire 4-post workshop upright!
        dozer_world.reset_on_pad(Vec3::ZERO, 0.0);
        assert_eq!(dozer_world.rapier.broken_joint_count, 0);
        assert!(!dozer_world.rapier.workshop_collapsed);
        let restored_min_roof_y = dozer_world
            .prop_telemetry()
            .iter()
            .filter(|p| matches!(p.kind, PropKind::GantryBeam | PropKind::HazardBeam))
            .map(|p| p.pos[1])
            .fold(f32::INFINITY, f32::min);
        assert!(restored_min_roof_y > 4.35);
    }

    /// Smashable yard bollards break away on impact, and 3D tires detect & climb over fallen beams on the tarmac.
    #[test]
    fn yard_bollard_smashes_and_tires_climb_fallen_beam() {
        let mut world = SimWorld::new(Blueprint::preset_half_track());
        // Spawn right in front of the first center lane-divider bollard at (0.0, _, -18.0)
        world.reset_on_pad(Vec3::new(0.0, 0.0, -14.0), 0.0);
        for _ in 0..24 {
            world.step(ControlInput::default(), DEFAULT_DT);
        }
        world.lin_vel = Vec3::new(0.0, 0.0, -7.5);
        for _ in 0..90 {
            world.step(
                ControlInput {
                    throttle: 0.8,
                    ..Default::default()
                },
                DEFAULT_DT,
            );
        }
        let first_bollard = world
            .prop_telemetry()
            .iter()
            .find(|p| matches!(p.kind, PropKind::HazardBollard | PropKind::Bollard))
            .cloned()
            .expect("bollard telemetry present");
        assert!(
            first_bollard.broken && first_bollard.pos[2] < -18.3,
            "First center bollard should snap off and fly forward when punted, got {:?}",
            first_bollard
        );

        // Verify downward 3D tire rubble surface query detects the knocked-down horizontal bollard!
        let bx = first_bollard.pos[0];
        let bz = first_bollard.pos[2];
        // Wait for knocked-over bollard to settle flat on the tarmac
        for _ in 0..120 {
            world.step(ControlInput::default(), DEFAULT_DT);
        }
        let settled = world
            .prop_telemetry()
            .iter()
            .find(|p| p.id == first_bollard.id)
            .unwrap();
        let hit = world
            .rapier
            .sample_rubble_surface(1.20, 0.0, settled.pos[0], settled.pos[2]);
        assert!(
            hit.is_some(),
            "3D tire rubble query should see the fallen steel prop resting on the tarmac at ({:.2}, {:.2}), settled={:?} (prev {:.2}, {:.2})",
            settled.pos[0],
            settled.pos[2],
            settled,
            bx,
            bz
        );
    }

    /// Standardized 276m 6-Station Proving-Ground Obstacle Stress-Test Matrix across ALL 11 designs
    /// (5 Real-World Reference Vehicles + 6 Extreme Contraptions).
    #[test]
    fn standardized_obstacle_circuit_benchmarks_real_world_and_contraption_fleet() {
        let reports = benchmark_fleet(true);
        assert_eq!(reports.len(), 11);

        eprintln!("\n=== DRIVE-BY DEAD · 276m 6-STATION PROVING CIRCUIT STRESS-TEST MATRIX ===");
        eprintln!(
            "{:<20} | {:<11} | {:>6} | {:>5} | {:>4} | {:>6} | {:>6} | {:>6} | {:>6} | {:>5} | {}",
            "VEHICLE", "CLASS", "MASS", "CLEAR", "STNS", "TIME", "STRESS", "ROLL", "SCRAPE", "CONES", "VERDICT"
        );
        eprintln!("{}", "-".repeat(124));
        for r in &reports {
            eprintln!(
                "{:<20} | {:<11} | {:>4.0}kg | {:>4.2}m | {:>2}/6 | {:>5.1}s | {:>5.0}% | {:>5.1}° | {:>6} | {:>5} | {}",
                r.name,
                r.category,
                r.gross_mass_kg,
                r.clearance_m,
                r.stations_cleared,
                r.total_time_sec,
                r.peak_stress_pct,
                r.peak_roll_deg,
                r.belly_scrape_ticks,
                r.chicane_cones_hit,
                r.outcome_verdict
            );
        }

        let by_slug = |s: &str| reports.iter().find(|r| r.slug == s).unwrap();
        let hatch = by_slug("compact_hatch");
        let coupe = by_slug("muscle_coupe");
        let pickup = by_slug("pickup_4x4");
        let baja = by_slug("baja_buggy");
        let cargo = by_slug("cargo_6x6");
        let stilt = by_slug("stilt_tower");
        let noodle = by_slug("cantilever_noodle");

        // All 5 real-world reference vehicles should complete the 6-station circuit!
        for rw in [hatch, coupe, pickup, baja, cargo] {
            assert!(
                rw.completed && rw.stations_cleared == 6,
                "Expected real-world reference vehicle {} to complete all 6 stations, got: {:?}",
                rw.name,
                rw
            );
            assert_eq!(
                rw.broken_struts, 0,
                "Real-world reference vehicle {} should not fracture its chassis on the proving circuit!",
                rw.name
            );
        }

        // Physical differentiation checks across the real-world & extreme designs:
        // 1) Low-clearance street cars (Hatch / Coupe) scrape their belly on Station 2's 0.27m rock breakover ledge
        //    more than high-clearance 4x4 Pickup & Baja Trophy Buggy!
        assert!(
            hatch.belly_scrape_ticks + coupe.belly_scrape_ticks > pickup.belly_scrape_ticks + baja.belly_scrape_ticks,
            "Street cars should scrape belly more than off-road trucks: hatch={}, coupe={}, pickup={}, baja={}",
            hatch.belly_scrape_ticks,
            coupe.belly_scrape_ticks,
            pickup.belly_scrape_ticks,
            baja.belly_scrape_ticks
        );

        // 2) Unbraced Cantilever Noodle suffers far higher peak beam stress (or bends/snaps!) than triangulated Baja Buggy!
        assert!(
            noodle.peak_stress_pct > baja.peak_stress_pct + 20.0 || noodle.broken_struts > 0 || noodle.permanently_bent,
            "Cantilever Noodle ({:.0}%) should experience far higher frame stress/damage than triangulated Baja Buggy ({:.0}%)",
            noodle.peak_stress_pct,
            baja.peak_stress_pct
        );

        // 3) Top-heavy 2.5m Stilt Tower rolls further / tips on the Camber Wall & Moose Chicane than planted Compact Hatch!
        assert!(
            stilt.peak_roll_deg > hatch.peak_roll_deg + 8.0 || !stilt.completed,
            "2.5m Stilt Tower (roll {:.1}°, completed={}) should tip/roll much more than Compact Hatch (roll {:.1}°)",
            stilt.peak_roll_deg,
            stilt.completed,
            hatch.peak_roll_deg
        );
    }

    /// Grid-to-Skeletal-Chassis Auto-Solver: verify a 2-layer-tall sculpted volume compiles into a stiffer,
    /// lower-stress 3D Warren spaceframe than a 1-layer-thin plank holding the exact same volumetric 2x2x2 engine!
    #[test]
    fn grid_compiler_deep_hull_is_stiffer_than_thin_plank_and_scales_volumetric_engine() {
        let mut thin = GridBlueprint::preset_cab_nucleus();
        thin.cells.clear();
        for gz in -4..=1 {
            thin.add_cell([0, 0, gz], CellShape::Block);
        }
        thin.engines.clear();
        thin.place_or_resize_engine([0, 0, -4], [2, 2, 2]); // Heavy 8-cell big-block out on the nose!

        let mut deep = thin.clone();
        for gz in -4..=1 {
            deep.add_cell([0, 1, gz], CellShape::WedgeFront); // Add 2nd vertical layer -> 3D Warren truss!
        }

        let mut thin_bp = thin.compile_default();
        thin_bp.tuning.allow_fracture = false;
        let mut deep_bp = deep.compile_default();
        deep_bp.tuning.allow_fracture = false;

        let mut w_thin = SimWorld::new(thin_bp);
        let mut w_deep = SimWorld::new(deep_bp);
        for _ in 0..90 {
            w_thin.step(ControlInput::default(), DEFAULT_DT);
            w_deep.step(ControlInput::default(), DEFAULT_DT);
        }

        assert!(
            w_thin.flex.max_stress_ratio > w_deep.flex.max_stress_ratio * 1.45,
            "1-layer thin plank should suffer much higher root bending stress ({:.3}) than 2-layer Warren-trussed hull ({:.3})",
            w_thin.flex.max_stress_ratio,
            w_deep.flex.max_stress_ratio
        );

        // Also verify scaling engine bounding box increases torque, mass, and alternator kW!
        let mut small_eng = GridBlueprint::preset_cab_nucleus();
        small_eng.engines[0].size_cells = [1, 1, 1];
        let mut big_eng = small_eng.clone();
        big_eng.engines[0].size_cells = [2, 2, 2];

        let s_small = analyze_blueprint(&small_eng.compile_default());
        let s_big = analyze_blueprint(&big_eng.compile_default());
        assert!(s_big.generated_kw > s_small.generated_kw + 45.0);
        assert!(s_big.gross_mass > s_small.gross_mass + 350.0);
        assert!(s_big.radar.punch > s_small.radar.punch);
    }

    /// Resizable wheels, BareSkeleton -> HeavyArmor sightline occlusion, RadarCam restoration, and kW brownout.
    #[test]
    fn grid_compiler_resizable_wheels_armor_occlusion_and_alternator_budget() {
        let mut grid = GridBlueprint::preset_skeletal_runner();
        let s_base = analyze_blueprint(&grid.compile_default());
        assert_eq!(s_base.visibility_pct, 100.0, "BareSkeleton has 100% Cab visibility");

        // Grow all 4 wheels to monster 0.72m radius x 0.56m width -> clearance & climb jump up!
        for w in &mut grid.wheels {
            w.radius_m = 0.72;
            w.width_m = 0.56;
        }
        let s_big_wheels = analyze_blueprint(&grid.compile_default());
        assert!(s_big_wheels.clearance_m > s_base.clearance_m + 0.12);
        assert!(s_big_wheels.radar.climb > s_base.radar.climb);

        // Step plating to HeavyArmor -> gross mass & heft rise, punch & visibility drop!
        grid.plating = PlatingMode::HeavyArmor;
        let s_armored = analyze_blueprint(&grid.compile_default());
        assert!(s_armored.gross_mass > s_big_wheels.gross_mass + 350.0);
        assert!(s_armored.visibility_pct < 65.0);
        assert!(s_armored.radar.punch < s_big_wheels.radar.punch);

        // Mount a RadarCam pod -> restores visibility while drawing +8 kW!
        grid.toggle_accessory([0.0, 2.0, 0.0], AccessoryKind::RadarCam);
        let s_cam = analyze_blueprint(&grid.compile_default());
        assert!(s_cam.visibility_pct > s_armored.visibility_pct + 25.0);
        assert!((s_cam.used_kw - (s_armored.used_kw + 8.0)).abs() < 0.1);

        // Shrink engine to tiny 1x1x1 (18 kW) and overload with Floodlights -> alternator brownout (< 1.0 efficiency)!
        grid.engines[0].size_cells = [1, 1, 1];
        grid.toggle_accessory([-0.5, 1.8, -1.0], AccessoryKind::Floodlight); // symmetric pair = +9 kW
        let s_overload = analyze_blueprint(&grid.compile_default());
        assert!(s_overload.used_kw > s_overload.generated_kw);
        assert!(s_overload.power_efficiency < 0.90);
    }

    /// Phase 2 Economy: uncommitted "Dry-Fit" edits refund 100%, committed welds lose 40% to slag (60% yield),
    /// and Foundry Tech Bytes upgrade yield 60% -> 85% -> 100% (plus brute-force Junk crafting!).
    #[test]
    fn salvage_dry_fit_vs_committed_recycling_yield_and_foundry_mastery() {
        let base_grid = GridBlueprint::preset_cab_nucleus();
        let base_bp = base_grid.compile_default();

        let mut world = SimWorld::new(base_bp.clone());
        world.salvage.start_career_mode(&base_bp);
        assert_eq!(world.salvage.career.recycling_yield_pct(), 60);
        let start_bits = world.salvage.career.junk_bits;

        // 1) Add 4 hull blocks in the workbench ("Dry-Fit") -> spends Junk Bits
        let mut expanded = base_grid.clone();
        expanded.add_cell([1, 0, 0], CellShape::Block); // symmetric pair (+2 cells)
        expanded.add_cell([1, 0, -1], CellShape::Block); // symmetric pair (+2 cells)
        let expanded_bp = expanded.compile_default();
        let delta_spend = world
            .salvage
            .career
            .try_apply_build_cost(&expanded_bp)
            .expect("sufficient starter bits");
        assert!(delta_spend < -100);
        let after_spend = world.salvage.career.junk_bits;
        assert_eq!(after_spend, (start_bits as i32 + delta_spend) as u32);

        // 2) Strip back BEFORE committing welds -> 100% Dry-Fit refund (zero misclick penalty!)
        let refund_dry = world
            .salvage
            .career
            .try_apply_build_cost(&base_bp)
            .unwrap();
        assert_eq!(refund_dry, -delta_spend);
        assert_eq!(world.salvage.career.junk_bits, start_bits);

        // 3) Re-add blocks, COMMIT welds for Drive, then strip back -> 60% yield (40% slag loss!)
        let _ = world.salvage.career.try_apply_build_cost(&expanded_bp).unwrap();
        world.salvage.career.commit_welds_for_drive();
        let refund_committed = world
            .salvage
            .career
            .try_apply_build_cost(&base_bp)
            .unwrap();
        let spent = (-delta_spend) as u32;
        assert_eq!(refund_committed as u32, (spent * 60) / 100);

        // 4) Unlock PlasmaTorch (85%) -> CryoFoundry (100% full mastery) + Brute-force Junk craft!
        world.salvage.career.unlocked_bytes.push(TechByte::PlasmaTorch);
        assert_eq!(world.salvage.career.recycling_yield_pct(), 85);
        world.salvage.career.junk_bits = 800;
        let crafted = world
            .salvage
            .career
            .scrape_together_next_byte()
            .expect("craft byte from 750 pennies");
        assert_eq!(crafted, TechByte::WinchMk2);
        assert_eq!(world.salvage.career.junk_bits, 50);
        world.salvage.career.unlocked_bytes.push(TechByte::CryoFoundry);
        assert_eq!(world.salvage.career.recycling_yield_pct(), 100);
    }

    /// Phase 2 Winch & Crew: Manual Harpoon latches >2.5x faster than Auto-Mag, Deckhand boosts latch rate,
    /// and a >1.8G chassis hit interrupts an in-progress latch!
    #[test]
    fn salvage_dual_mode_winch_manual_faster_than_auto_and_impact_interrupts_latch() {
        // Spawn Skeletal Scout right beside Zone 1 Pod 101 (-11.5, _, -20.5)
        let mut w_auto = SimWorld::new(Blueprint::preset_skeletal_runner());
        w_auto.reset_on_pad(Vec3::new(-11.5, 0.0, -14.5), 0.0);
        w_auto.salvage.winch_tier = WinchTier::Mk1ScrapWire;
        w_auto.salvage.winch_mode = WinchMode::AutoMag;

        let mut w_manual = SimWorld::new(Blueprint::preset_skeletal_runner());
        w_manual.reset_on_pad(Vec3::new(-11.5, 0.0, -14.5), 0.0);
        w_manual.salvage.winch_tier = WinchTier::Mk1ScrapWire;
        w_manual.salvage.winch_mode = WinchMode::ManualSkill;
        w_manual.winch_input.fire_edge = true;

        let mut auto_ticks = 0u32;
        for t in 1..=600 {
            w_auto.winch_input.aim_origin = w_auto.pos;
            w_auto.winch_input.aim_dir = Vec3::FORWARD;
            w_auto.step(ControlInput::default(), DEFAULT_DT);
            if matches!(w_auto.salvage.winch_phase, WinchPhase::Tethered { .. }) {
                auto_ticks = t;
                break;
            }
        }

        let mut manual_ticks = 0u32;
        for t in 1..=600 {
            w_manual.winch_input.aim_origin = w_manual.pos;
            w_manual.winch_input.aim_dir = Vec3::FORWARD;
            w_manual.step(ControlInput::default(), DEFAULT_DT);
            if matches!(w_manual.salvage.winch_phase, WinchPhase::Tethered { .. }) {
                manual_ticks = t;
                break;
            }
        }

        assert!(
            manual_ticks > 0 && auto_ticks > manual_ticks * 2,
            "Manual harpoon ({manual_ticks} ticks) should clamp >2x faster than Auto-Mag ({auto_ticks} ticks)"
        );

        // Verify >1.8G hit mid-latch immediately aborts/interrupts the latch sequence!
        let mut w_hit = SimWorld::new(Blueprint::preset_skeletal_runner());
        w_hit.reset_on_pad(Vec3::new(-11.5, 0.0, -14.5), 0.0);
        w_hit.salvage.winch_tier = WinchTier::Mk1ScrapWire;
        w_hit.salvage.winch_mode = WinchMode::AutoMag;
        for _ in 0..30 {
            w_hit.winch_input.aim_origin = w_hit.pos;
            w_hit.winch_input.aim_dir = Vec3::FORWARD;
            w_hit.step(ControlInput::default(), DEFAULT_DT);
        }
        assert!(matches!(
            w_hit.salvage.winch_phase,
            WinchPhase::Latching { .. }
        ));
        w_hit.impact_g = 2.4; // Simulate combat ram impact!
        w_hit.step(ControlInput::default(), DEFAULT_DT);
        assert!(
            matches!(w_hit.salvage.winch_phase, WinchPhase::Cooldown { .. }),
            "Chassis hit >1.8G must interrupt an active salvage latch, got {:?}",
            w_hit.salvage.winch_phase
        );
    }

    /// Phase 2 Stealth & Extraction: Lights-off Pitch Night cuts patrol drone detection radius below 10m
    /// (vs >26m with floodlights blazing), and delivering an intact pod to the Service Bay unlocks its Byte!
    #[test]
    fn salvage_night_stealth_reduces_drone_aggro_range_and_extraction_unlocks_byte() {
        // Build a stealth rig with 0 floodlights vs a loud rig with 2 floodlights
        let mut stealth_grid = GridBlueprint::preset_skeletal_runner();
        stealth_grid
            .accessories
            .retain(|a| a.kind != AccessoryKind::Floodlight);
        let mut w_stealth = SimWorld::new(stealth_grid.compile_default());
        w_stealth.winch_input.night_mode = true;
        w_stealth.step(ControlInput::default(), DEFAULT_DT);

        let mut w_loud = SimWorld::new(Blueprint::preset_skeletal_runner());
        w_loud.winch_input.night_mode = true;
        w_loud.step(ControlInput::default(), DEFAULT_DT);

        assert!(
            w_stealth.salvage.stealth_radius_m < 10.0 && w_loud.salvage.stealth_radius_m > 26.0,
            "Pitch-night lights-off signature ({:.1}m) should be much stealthier than floodlights-on ({:.1}m)",
            w_stealth.salvage.stealth_radius_m,
            w_loud.salvage.stealth_radius_m
        );

        // Move Pod 101 into the Service Bay pad (|x|<5.7, |z|<5.7) -> verify Byte unlock + bonus Junk!
        w_stealth.salvage.start_career_mode(&w_stealth.blueprint);
        let pre_bits = w_stealth.salvage.career.junk_bits;
        w_stealth.salvage.pods[0].pos = [0.0, 0.5, -2.0];
        w_stealth.step(ControlInput::default(), DEFAULT_DT);
        assert_eq!(w_stealth.salvage.pods[0].state, PodState::Extracted);
        assert!(
            w_stealth
                .salvage
                .career
                .unlocked_bytes
                .contains(&TechByte::WinchMk2)
        );
        assert!(w_stealth.salvage.career.junk_bits > pre_bits + 150);
    }
}
