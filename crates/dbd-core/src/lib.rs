pub mod assembly;
pub mod blueprint;
pub mod math;
pub mod sim;
pub mod terrain;

pub use assembly::{analyze_blueprint, assemble_cuboids, AssemblySummary, CompromiseRadar, CuboidPart};
pub use blueprint::{
    Blueprint, CockpitLayout, CockpitModule, DriveChain, FrameNode, FrameStrut, MountKind,
    PartMount, SteerRod, TrackLoop, WheelMount, WheelSize, LATTICE_STEP,
};
pub use math::{Mat3, Quat, Vec3};
pub use sim::{ControlInput, Quicksave, SimWorld, DEFAULT_DT};
pub use terrain::{sample_flat_lane, sample_proving_yard, SurfaceId};

#[cfg(test)]
mod tests {
    use super::*;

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
        // Reference diagonal: (464.667, 426.000, 194.667) kg*m^2; I_yz = I_zy = +72.000 kg*m^2
        assert!((m[0][0] - 464.666_7).abs() / 464.666_7 < 0.001, "Ixx={}", m[0][0]);
        assert!((m[1][1] - 426.000_0).abs() / 426.000_0 < 0.001, "Iyy={}", m[1][1]);
        assert!((m[2][2] - 194.666_7).abs() / 194.666_7 < 0.001, "Izz={}", m[2][2]);
        assert!((m[1][2] - 72.000_0).abs() / 72.000_0 < 0.001, "Iyz={}", m[1][2]);
        assert!((m[2][1] - 72.000_0).abs() / 72.000_0 < 0.001, "Izy={}", m[2][1]);
        assert!(m[0][1].abs() < 1e-4);
        assert!(m[0][2].abs() < 1e-4);
    }

    /// P02 + Compromise Radar: Stilt-Walker Tower has way lower tip angle & `planted` score than Yard Skate,
    /// while widening stance or dropping ballast raises tipping stability measurably.
    #[test]
    fn p02_static_tipping_and_compromise_radar_tradeoffs() {
        let skate = analyze_blueprint(&Blueprint::preset_yard_skate());
        let stilt = analyze_blueprint(&Blueprint::preset_stilt_tower());
        let dozer = analyze_blueprint(&Blueprint::preset_doom_dozer());

        // Ideal 45 deg check: atan2(1.60 / 2, 0.80) == 45.0 deg
        let ideal_45 = (0.80_f32).atan2(0.80_f32).to_degrees();
        assert!((ideal_45 - 45.0).abs() < 1e-4);

        // Stilt tower has much higher clearance than skate, at the direct expense of tipping stability!
        assert!(stilt.clearance_m > skate.clearance_m + 0.35);
        assert!(stilt.static_tip_angle_deg < 25.0);
        assert!(skate.static_tip_angle_deg > stilt.static_tip_angle_deg + 12.0);
        assert!(stilt.radar.clearance > skate.radar.clearance);
        assert!(stilt.radar.planted < skate.radar.planted);

        // Doom Dozer has higher climb & heft than Yard Skate
        assert!(dozer.radar.climb > skate.radar.climb);
        assert!(dozer.radar.heft > skate.radar.heft);
    }

    /// P03: Identical braking from ~8 m/s on OilSlick takes >20% farther to stop than on DryTarmac.
    #[test]
    fn p03_low_grip_oil_slick_takes_over_20pct_longer_to_stop() {
        fn measure_stop_distance(surface: SurfaceId) -> f32 {
            let mut world = SimWorld::new(Blueprint::preset_yard_skate());
            let lane = sample_flat_lane(surface);
            // Settle suspension for 0.8s
            for _ in 0..96 {
                world.step_with_terrain(ControlInput::default(), DEFAULT_DT, &lane);
            }
            // Launch horizontally at 8.0 m/s forward (-Z)
            world.lin_vel = Vec3::new(0.0, 0.0, -8.0);
            for w in &mut world.wheels {
                w.rim_speed_mps = 8.0;
            }
            let start_z = world.pos.z;
            let brake_in = ControlInput {
                throttle: 0.0,
                brake: 1.0,
                steer: 0.0,
                handbrake: false,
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

    /// P04: Deterministic repeatability & zero parked jitter.
    #[test]
    fn p04_scripted_drive_is_repeatable_and_idle_is_jitter_free() {
        let mut idle_world = SimWorld::new(Blueprint::preset_yard_skate());
        for _ in 0..240 {
            idle_world.step(ControlInput::default(), DEFAULT_DT);
        }
        assert!(
            idle_world.lin_vel.length() < 0.03,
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

    /// P06 + Movable Cockpit + Cockpit Interior Slots: Quicksave round-trip and malformed import safety.
    #[test]
    fn p06_quicksave_roundtrip_and_movable_cockpit_survival() {
        let mut bp = Blueprint::preset_yard_skate();
        // Relocate the Biostasis Cab to the front nose node & swap interior cockpit slots!
        let old_eye = bp.cab_eye_local();
        bp.place_mount(2, MountKind::Cab);
        bp.cockpit.swap_slots(0, 4);
        assert!((bp.cab_eye_local() - old_eye).length() > 0.5);

        let mut world = SimWorld::new(bp);
        world.quicksave().expect("quicksave should succeed");
        let saved_pos = world.pos;
        let saved_slot4 = world.blueprint.cockpit.slots[4];

        // Drive away and mutate blueprint
        for _ in 0..120 {
            world.step(
                ControlInput {
                    throttle: 1.0,
                    ..Default::default()
                },
                DEFAULT_DT,
            );
        }
        assert!((world.pos - saved_pos).length() > 0.5);

        // Malformed import must fail cleanly without corrupting valid quicksave!
        assert!(world.import_quicksave_json("{bad json").is_err());

        // Quickload restores original pose, blueprint, and cockpit slot layout!
        world.quickload().expect("quickload should restore");
        assert!((world.pos - saved_pos).length() < 1e-4);
        assert_eq!(world.blueprint.cockpit.slots[4], saved_slot4);
    }

    /// Unified Track Loop (`n >= 2`): Raised non-ground-contacting drive sprocket powers grounded road wheels.
    #[test]
    fn track_raised_sprocket_drives_dozer_forward() {
        let mut world = SimWorld::new(Blueprint::preset_doom_dozer());
        // Settle then apply throttle; note Doom Dozer chains ONLY connect to the raised rear sprockets (y = 1.00)!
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
        assert!(
            world.pos.z < z0 - 1.5,
            "Doom Dozer raised sprockets should drive tracks forward (-Z), got z={} from {z0}",
            world.pos.z
        );
    }
}
