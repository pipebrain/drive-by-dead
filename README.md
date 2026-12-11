# DRIVE-BY DEAD

**Play Prototype v0 Live (Desktop Browser & Meta Quest 3 WebXR):** <https://pipebrain.github.io/drive-by-dead/>  
**Local Build & Dev Server:** `./tools/build.sh && python3 ./tools/serve.py --port 8765` (add `--https` for LAN Quest 3 testing) · **License:** [MIT](LICENSE)

---

## Standalone Quest 3 vehicle-builder sandbox handoff

**Status** — Ready for prototype planning. Stages, implementation choices, and numerical gates below are proposals. No prototype build or headset results accompany this handoff.

Build an improvised vehicle around an occupied cab, drive it across a small proving ground, change one part, and feel what that change did. The prototype succeeds when a player can diagnose a problem from the driver's seat, rebuild the rig, and see the same change in the measurements.

## Decisions to carry forward

- **Platform** — VR-first, standalone Quest 3. The first playable and its acceptance run happen on the headset with local simulation and rendering. PC development tools can support iteration.
- **Perspective** — First-person from inside a sealed cab. Keep the driver in the cab during construction and driving. The proposed editor is a reachable tabletop model or panel inside a stationary service bay.
- **Art** — No authored textures. Use low-poly geometry, flat shading, solid-colored faces, and exposed mechanical shapes. Procedural hatching, Ben-Day dots, surface marks, and generated effects are compatible with the approved art rule. Use them selectively and keep the base parts readable. Carry the punk scrap silhouettes and comic color accents through geometry and materials. Deformation remains part of the visual direction and can follow the handling tests.
- **Failure and saving** — Return to the last quicksave on death in the eventual game. In this sandbox, use quickload to recover from a rollover, a stuck vehicle, or an unsuccessful build. A rollover can leave the player free to inspect the result before reloading.
- **Identity and scope** — Keep the title **DRIVE-BY DEAD**. The GTA 1/2 direction was abandoned. This prototype is a builder and free-drive sandbox with no story, enemies, combat, weapons, anomalies, exposure, economy, or progression. The earlier tow-and-return milestone gives way to the builder-first prototype. The eventual game can carry forward the sealed-cab salvage and towing premise.

Source for the decisions and their chronology. [DRIVE-BY DEAD conversation](chatgpt-conversation://6b197b3e-f738-83ea-a3ac-d220afab06df)

## Design critique

- **Give the player changes they can feel.** A freely assembled frame is only interesting if wheel placement, ballast position, and suspension change the drive. Start with a short course and a few strong comparisons. Ask the driver what they would change before showing the telemetry.
- **Allow bad builds with legible consequences.** A tall, narrow rig should be legal and easy to tip. Reserve hard errors for cases the runtime cannot represent safely or consistently. Show estimated center of mass, axle loading, wheel clearance, and steering or drive assignment where they help the player fix a problem.
- **Protect the feel of weight.** Braking pitch, traction changes, and wheel unloading should come from the model. Use cab visuals and sound for feedback and preserve live head tracking. Try a stable cab-relative view first and log comfort issues from headset sessions.
- **Set a practical definition of portability.** Two engines can read the same vehicle and still drive differently because of contact, solver, and integration choices. Preserve the source data, force and contact behavior, reference scenarios, and measurements. A clean import proves data portability. A second implementation passing the same scenarios demonstrates behavioral portability within their tolerances.
- **Earn the complex systems.** A rigid composite frame, two firm surfaces, and movable ballast already expose many handling problems. Tracks, soft-ground deformation, flexible frames, and cable physics each add new interactions. Add one at a time so a failure has an identifiable cause.

## Proposed staged scope

| Stage | Build | Exit gate |
| --- | --- | --- |
| 0 · Reference rig | Write the first schema and behavior spec. Implement one fixed four-wheel fixture and a repeatable input runner. Bring up a seated cab on standalone Quest 3 with throttle, brake, steering, recenter, and an in-headset performance readout or capture path. | The rig launches and drives on the headset. The reference mass and axle-load checks pass. Engine choice and solver assumptions are recorded. |
| 1 · First playable | In-cab assembly using a small snapped library. Include a cab, structural pieces, wheel/axle mounts, at least two axle widths, a power source, and movable ballast. Support compatible configurations with two or three axles. Add a flat pad, transverse tilt or side slope, a small bump, and high- and low-grip lanes. Include undo, drive, quicksave, and quickload. | A user can complete Build–Drive–Rebuild on the headset. Ballast, stance, surface grip, and restore checks pass. |
| 2 · Running-gear depth | Add solid and pneumatic tire variants, then a track module with left/right drive and an explicit contact model. Compare the variants on existing fixtures before adding terrain. Evaluate dirt, mud, snow, and water separately if the earlier tests warrant it. | Each added model differs measurably for the intended reasons, survives save/load, and meets the agreed Quest budget. |
| Later experiment | Try passive trailering or a controlled tow load, then powered winching if that experiment is successful. Revisit structural damage and terrain deformation in separate tests. | Agree on new scope and gates before implementing it. |

Use socket-mounted frame pieces and a simple snap grid as the first interpretation of custom frames. Allow odd proportions within the tested limits. Present any part or axle cap as a prototype budget, record its value in the build, and measure it on Quest. Use mounted ballast to prove changes in load and balance before testing articulated cargo.

## Portable data model

Use versioned, human-readable JSON and a machine-readable schema. The editor, scenario runner, and headset app should read the same reference fixtures. Keep stable IDs and define defaults explicitly. Runtime derives aggregate values from source records when a build is committed or loaded.

| Record | Required information for the first version |
| --- | --- |
| Part catalog | Stable part type and revision, role, local mass and center of mass, inertia tensor about that center or specified derivation from primitive geometry, optional physical volume and derivation, simple collider definitions, socket IDs and local poses, functional parameters, visual reference with a primitive fallback. |
| Vehicle blueprint | Schema and catalog versions, instances with stable IDs, part type references, parent/socket or frame connections, local transforms, seat datum, driven/steered/braked assignments, and supported overrides. The root frame defines all resolved transforms. |
| Running gear | Per-wheel mount, radius, width, travel, stiffness, damping, steering range, brake and drive limits. Define which pairs form display axles and which wheels actually receive torque. Tire variants add their model ID and compliance parameters. A later track module defines footprint, contact samples, drive-side assignment, and model ID. |
| Surface | Stable surface ID, grip model and calibrated grip parameters, rolling resistance, and optional model parameters for later terrain. Record how the contact point selects a surface at boundaries. |
| Scenario | Course revision, start transforms and velocities, vehicle and surface references, gravity and fixed timestep, timestamped control inputs expressed as simulation ticks, environment settings, measured channels, event definitions, and tolerances. |
| Quicksave | Save version, catalog and scenario revisions, blueprint, active vehicle and course state, pose and velocities at the save point, mode, reset policy, and any settled simulation state required for consistent restore. |

**Conventions.** Use metres, kilograms, seconds, radians, newtons, newton-metres, and cubic metres. Use a right-handed local frame with +X right, +Y up, and −Z forward. Store positions as XYZ and rotations as normalized XYZW quaternions mapping local space to parent space. Document composition order, positive steering and wheel rotation, and every engine axis conversion at the adapter. Require finite values, normalized rotations within a documented tolerance, positive mass and dimensions, unique IDs, valid references, and supported connection and actuation types. Validate disconnected parts, missing cab or seat, and physically impossible overlaps before entering Drive. Give warnings for a legal build likely to perform poorly.

**Persistence.** Write quicksaves atomically and validate a complete replacement before switching to it. Initial proposal is an explicit quicksave at a stationary, settled point in the bay or course. Restore the assembly, course, saved pose, and mode together, clear live controls, and reinitialize contacts before resuming. Preserve the last valid save across app restart and failed writes. Include a migration path when supported formats change, plus an explanatory error for unsupported saves. Earlier engine object handles and solver caches have no role in the portable save format.

## Portable physics and adapter contract

- **Assembly.** Resolve part poses and combine rigidly attached parts into one chassis with compound collision. Sum masses, compute the mass-weighted center, rotate each part tensor into the chassis axes, and apply the parallel-axis theorem about the combined center. Document which wheel masses enter the sprung and unsprung models so each mass is counted once. Physical volume is a separate property from mass and bounding-box volume. Use an explicit density and volume rule for any part whose mass is derived. Leave buoyancy for a water model.
- **Contact and suspension.** Start with a documented per-wheel contact query and spring-damper travel. Specify query origin and direction, compression sign, force application point, travel stops, damping clamp, and behavior when the wheel leaves the ground. Document load limits and collision behavior at bumps. The chassis receives forces at the prescribed points so stance and mass placement affect load transfer and roll.
- **Drivetrain and tires.** Specify how normalized inputs produce steering angle, drive torque, and braking torque. Record torque split, low-speed slip regularization, longitudinal and lateral grip and their combined limit, rolling resistance, reverse behavior, and units. In Stage 2, compare solid and pneumatic variants through explicit compliance and grip parameters. Add pressure in pascals only if the pneumatic model uses it. Clarify whether the user wants air suspension as a separate feature. Start tracks as a multi-contact module with differential steering and measure support and traction before considering individual links.
- **Stability.** Use the gravity projection and tire-contact support polygon as a static builder diagnostic. Treat the edge of that polygon as the candidate tipping fulcrum. Record wheel unloading and body roll during dynamic driving, where acceleration, terrain, and suspension affect the result.
- **Runtime boundary.** Keep authored records, scenario definitions, validation rules, and the reference interface free of engine types and assets. Let the engine handle collision queries, rigid-body integration, rendering, headset input, and device storage through an adapter. The adapter translates poses and units, receives per-tick commands, applies the specified forces and torques or maps them to a documented equivalent, and exports comparable telemetry. If built-in vehicle components are used, document parameter conversions and measured deviations. Capture timestep, substeps, solver settings, and build revision with each run. A proposed initial fixed step is 120 Hz, subject to headset profiling and a timestep-sensitivity check. Rendering and head tracking run independently of the simulation cadence.
- **Reference specification.** Keep the schema, populated fixture files, behavior equations or pseudocode, step order, parameter defaults, and expected outputs together in version control. Define the tick order for command sampling, contact queries, force evaluation, integration, and observation. Export SI values by tick with a spec and scenario revision. A reference run should be replayable from a blueprint, scenario, and input file with no VR controllers connected.

## Acceptance tests

The numbers below are suggested starting gates. Set the thresholds before tuning, and record any justified changes. Run control sequences from the same reset state and measure at identical simulation ticks or event definitions. For device tests, record the build, runtime, course, and conditions.

| ID | Test and proposed pass condition |
| --- | --- |
| P01 | **Assembly math.** Use a symmetric 600 kg base with center (0, 0.60, 0) and a 200 kg rigidly attached load at (0, 1.40, −0.60), in metres. Total is 800 kg and center is (0, 0.80, −0.15). For this math fixture, use axis-aligned uniform cuboids with XYZ dimensions (1.20, 0.60, 2.40) and (0.60, 0.40, 0.60). The assembled tensor about the combined center has diagonal (464.667, 426.000, 194.667) kg·m² and YZ = ZY = +72.000 kg·m². Other off-diagonal terms are zero. Require mass and tensor elements within 0.1% of reference with a small absolute tolerance for zero-valued elements, and center within 1 mm. |
| P02 | **Static load and tipping.** On level ground with a 3.00 m wheelbase and equally spaced front and rear axles, target 55% front and 45% rear axle load, each within 2 percentage points after settling. Check the 45° ideal static tipping reference for an 0.80 m centered center-of-mass height and a 1.60 m contact width using rigid supports. In a gradual tilt run with suspension enabled and sufficient grip to prevent sliding first, lifting begins on the uphill side. Raising ballast lowers the lift angle and widening the contact width raises it. Save the measured angles and wheel loads. |
| P03 | **Surface response.** For an identical straight-line brake input from 8 m/s on each flat, sufficiently long lane, the low-grip lane takes measurably farther to stop. Proposed minimum difference is 20%. Record slip, speed and distance from brake onset to 0.2 m/s. Surface crossing picks up the correct surface ID and changes forces without a launch or teleport. |
| P04 | **Repeatability and stability.** Repeat the same scripted drive five times per build, including bump, turn, brake, and rollover recovery. Require finite telemetry throughout, no unexplained energy spikes or persistent idle jitter, and stopping distance and lift-angle spread within 5% of the run mean. Repeat at a finer fixed step to quantify sensitivity. Record magnitudes and times for any stability failure. |
| P05 | **Builder loop.** On Quest 3, assemble from the provided parts, move ballast, run the slope, increase stance, and run it again. Confirm the changes appear in the saved blueprint and telemetry. Have the driver describe what changed before showing the readings. Add a third axle with a visible load and actuation assignment. An invalid connection produces an actionable error. Undo restores the previous valid edit. A legal but tippy build remains drivable. |
| P06 | **Save and recovery.** Quicksave a valid build at a settled point, alter the vehicle and course position, then quickload. Match part IDs, transforms, settings, course, mode, and saved spawn pose. Repeat after an app restart, then try a malformed import and confirm the valid quicksave still loads. |
| P07 | **Quest performance and comfort.** Run the representative course and densest supported build on a standalone Quest 3 for a 20-minute build/drive session. For a proposed 72 Hz app target, record app CPU/GPU frame times and missed frames, with p95 app CPU and GPU each below the roughly 13.9 ms frame interval and no sustained missed-frame periods. Record thermal state where available. Exercise steering, reaching, recentering, reload, bump, and rollover, and document observed discomfort or tracking problems. Review the headset recording and asset list for the no-authored-textures rule. |
| P08 | **Portability and later running gear.** Parse and round-trip vehicle and scenario fixtures with an engine-free validator, preserving IDs, numeric values, and meaning. A second adapter, when funded, runs P01–P04 with those same fixtures and published tolerances. In Stage 2, compare solid and pneumatic behavior over the same bump and verify that a track rig can drive straight and turn under differential input while producing readable load and traction telemetry. |

## Open questions for the owner

1. **Construction freedom.** Are snap-built rails and crossmembers enough for the first frame editor, or is variable-length geometry essential to the first playable?
2. **Driving input.** Should the first comparison include both thumbstick and physical wheel-grab steering, or should one be primary? Which cab controls need hand interaction from day one?
3. **Handling feel.** How far should handling lean toward simulation when realistic weight transfer feels harsh in the headset? Is preserving actual rollover motion in the view important, or can cab presentation soften it?
4. **Running gear.** Does “solid pneumatic air” mean solid versus pressurized tires, air suspension, or both? Should tracks follow the first accepted builder loop or define acceptance for the first playable?
5. **Sandbox surfaces and loads.** Which two surface behaviors and which onboard load make the most convincing first demonstration? Should the later towing test begin with passive trailer dynamics or a winch?
6. **Quicksave policy.** Is a stationary-only quicksave acceptable in the prototype? Is direct save/load interaction in the cab part of the desired first experience?

## Instructions for the implementing agent

1. Check the destination repository and its local instructions. Identify existing Quest build, input, and simulation code before selecting tools. If starting fresh, propose an engine after a small on-device spike that proves install, stereo cab, seated tracking, controller input, fixed-step physics, and telemetry. Log the physics backend and the cost of substituting it.
2. Implement Stage 0 first. Check in the schema, one complete reference vehicle, the proving-ground scenario, scriptable inputs, expected results, and short run instructions. Add an independent calculation for the mass and axle-load fixture. Keep engine references inside the adapter and build files.
3. Record assumptions and proposed tolerances alongside the fixtures. During Stage 1, add one meaningful construction variable at a time and rerun its reference tests. Record numerical results separately from player observations so a change in feel can be traced to a specific change in behavior.
4. Return a headset build or documented install path, the editable blueprint fixture, a small test course, the telemetry evidence, and a gap list at each gate. State which checks ran on the physical headset and which ran on a development machine.
5. Get sign-off on the first playable before adding Stage 2. Preserve the texture rule, sealed-cab perspective, quicksave behavior, and sandbox scope in future proposals. If an engine-specific shortcut enters the prototype, document how to reproduce its behavior and which acceptance tests constrain a replacement.
