# AGENTS.md — PES 2013 Procedural Football Prototype (Zero-Install macOS / C11)

## 1. Project Vision & Scope
Build a lightweight, native macOS 3D football gameplay prototype inspired by **Pro Evolution Soccer 2013 ("PES FullControl")**.
Project name: Football Simulator (football_simulator)
- **Core Scope:** Single-player 360° locomotion, ball physics, dribbling, close control, dynamic first touch, manual passing, through-balls, crosses, and manual shooting.
- **Out of Scope:** Full 11v11 AI matches, stadium crowds, menus, sound effects, or external 3D/animation asset pipelines.
- **Visual Style:** Clean, industry-standard prototyping aesthetics (crisp procedural pitch with markings, goalposts, directional sunlight + soft PCF shadows, and a procedural Mixamo Y-Bot style articulated mannequin).
- **Zero-Asset Mandate:** Every 3D mesh is generated procedurally in code (`sokol_shape.h` or dynamic vertex buffers). Every character movement is generated procedurally via Inverse Kinematics (IK) and spring-damper dynamics—**no `.fbx`, `.gltf`, or keyframe animation files**.

---

## 2. Zero-Install Tech Stack & Hard Build Constraints
Assume the host Mac **only** has Xcode Command Line Tools (`clang`, `curl`, macOS system SDKs). Do **not** require Homebrew, CMake, Ninja, Python, or `sokol-shdc`.

1. **Language:** Pure **C11** (`-std=c11 -Wall -Wextra -Werror`) for all simulation, rendering, and math code.
   - *Exception:* `src/sokol_impl.m` and `src/input_macos.m` compile with Objective-C ARC (`-fobjc-arc`) because Sokol's Metal backend and Apple's `GameController.framework` interface with Objective-C APIs. Keep all gameplay/physics/IK strictly pure C11.
2. **Single-Header Dependencies (Fetched once into `deps/` via `curl` in `build.sh`):**
   - `deps/sokol_app.h`
   - `deps/sokol_gfx.h`
   - `deps/sokol_glue.h`
   - `deps/sokol_shape.h`
   - `deps/sokol_time.h`
   - `deps/HandmadeMath.h` (v2.0+)
3. **Native Metal Shaders (No `sokol-shdc` Binary Needed):**
   - Pass native **MSL (Metal Shading Language)** source strings directly into `sg_make_shader(&(sg_shader_desc){ .vs.source = ..., .fs.source = ... })`.
   - Explicitly map uniform blocks (`vs_params_t`, `fs_params_t`) with `[[buffer(0)]]` and textures/samplers with explicit Metal binding slots (`[[texture(0)]]`, `[[sampler(0)]]`) matching `sg_shader_desc`.
4. **Build Script (`build.sh`):**
   - Must download missing headers into `deps/` if absent, then compile in one command:

```bash
#!/usr/bin/env bash
set -euo pipefail
mkdir -p deps build

# Fetch single-header dependencies if not cached
BASE_SOKOL="https://githubusercontent.com"
for h in sokol_app.h sokol_gfx.h sokol_glue.h sokol_time.h; do
  [ -f "deps/$h" ] || curl -sSfL "$BASE_SOKOL/$h" -o "deps/$h"
done
[ -f "deps/sokol_shape.h" ] || curl -sSfL "$BASE_SOKOL/util/sokol_shape.h" -o "deps/sokol_shape.h"
[ -f "deps/HandmadeMath.h" ] || curl -sSfL "https://githubusercontent.com" -o "deps/HandmadeMath.h"

clang -std=c11 -O2 -g -Wall -Wextra -Werror -fobjc-arc \
  -DSOKOL_METAL -Ideps -Isrc \
  src/*.c src/*.m \
  -framework Cocoa -framework QuartzCore -framework Metal \
  -framework MetalKit -framework GameController \
  -o build/football_simulator
```

5. **Verification Rule:** Every milestone **must** compile cleanly via `./build.sh` (zero warnings) and run visually on macOS before moving to the next milestone. Never leave stubbed or broken builds between phases.

---

## 3. Repository Architecture

```text
football_simulator/
├── AGENTS.md                  # This architectural specification
├── build.sh                   # Self-bootstrapping clang + curl build script
└── src/
    ├── main.c                 # Sokol callbacks, fixed-timestep (120Hz) loop, camera
    ├── sokol_impl.m           # SOKOL_IMPL compilation unit (compiled as Obj-C for Metal)
    ├── math_ext.h             # Safe wrappers & game math built on HandmadeMath.h
    ├── input.h                # Pure C gamepad + fallback keyboard state structs
    ├── input_macos.m          # Apple GCController polling (DualSense / Xbox / MFi)
    ├── physics_ball.c/.h      # Ball kinematics, Magnus effect, turf skid, bounce & roll
    ├── player_ctrl.c/.h       # PES 2013 FullControl state machine & biomechanics
    ├── ik_ybot.c/.h           # Articulated Y-Bot skeleton, 2-bone analytical IK, kick blending
    └── renderer.c/.h          # Native MSL shaders, shadow pass, pitch, primitive batching
```

---

## 4. `HandmadeMath.h` & Metal Guardrails (CRITICAL)
To prevent subtle C11 and Metal rendering bugs, strictly follow these rules:
1. **Metal Clip Space (`_ZO`):** Metal uses `[0, 1]` NDC depth, NOT OpenGL's `[-1, 1]`. Always use `HMM_Perspective_RH_ZO` and `HMM_Orthographic_RH_ZO`. Never use `_NO` projection functions.
2. **Radians Only:** Leave `HandmadeMath.h` in default radians mode (`HMM_AngleRad`). Never define `HANDMADE_MATH_USE_DEGREES`.
3. **C11 `_Generic` Float Suffixes:** Always append `f` to float literals (`0.5f`, `1.0f`) inside `HMM_Add`, `HMM_Sub`, `HMM_Mul`, and `HMM_Div` so C11 `_Generic` selects the `float` overload rather than failing on `double`.
4. **Vector Multiplication:** `HMM_Mul(v1, v2)` performs component-wise (Hadamard) multiplication. Always use `HMM_Dot(v1, v2)` and `HMM_Cross(v1, v2)` for dot/cross products.
5. **Zero-Length NaN Protection:** Never call `HMM_NormV3` on raw velocity or analog stick vectors. Implement and use `SafeNormV3(HMM_Vec3 v)` in `src/math_ext.h` (returning `(HMM_Vec3){0,0,0}` when `HMM_LenSqrV3(v) < 1e-8f`).
6. **Required `src/math_ext.h` Helpers:** Implement `ClampF`, `LerpF`, `SmoothDampF`, `Vec3ProjectOnPlane`, `Vec3Reflect`, `QuatFromToRotation`, and `QuatLookRotation` in `math_ext.h` before starting Milestone 2.

---

## 5. Industry-Standard Technical Specifications

### A. Custom Analytical Football Physics (`physics_ball.c`)
Simulate the ball (`radius = 0.11m`, `mass = 0.43kg`) on a fixed `120 Hz` substep (`dt = 1.0f / 120.0f`) using semi-implicit Euler integration:
1. **Gravity & Aerodynamic Drag:**
   - Gravity: `F_g = m * (0, -9.81, 0)`
   - Drag: `F_d = -0.5 * rho * C_d * A * length(v) * v` (tuned so max driven shots decelerate realistically over 30–40m).
2. **Magnus Effect (Curve, Dip & Swirl):**
   - Magnus force: `F_m = S_m * cross(omega, v)`, where `omega` is angular velocity (`rad/s`).
   - Topspin (`omega` around horizontal lateral axis) creates downward dip; sidespin (`omega` around vertical Y axis) curls crosses and finesse shots; backspin creates aerodynamic lift (float) on lofted through-balls.
3. **Turf Bounce, Skid & Spin-Transfer:**
   - When `pos.y <= R`: clamp `pos.y = R`, invert `vel.y = -vel.y * restitution` (`restitution ≈ 0.62f`).
   - Calculate contact patch velocity: `v_contact = v_horiz + cross(omega, (0, -R, 0))`.
   - Apply tangential friction impulse proportional to `v_contact` and update both linear velocity and angular spin `omega`. This ensures **backspin checks/slows down upon bouncing** (essential for through-balls) and **topspin accelerates forward** on wet/slick turf.
4. **Rolling Resistance:**
   - When grounded (`pos.y <= R + 1e-4f` and `|vel.y| < 0.05f`), apply rolling deceleration and synchronize angular velocity: `omega = cross((0, 1, 0), v_horiz) / R`.

### B. Procedural Y-Bot Rig & Analytical 2-Bone IK (`ik_ybot.c`)
Construct a hierarchical transform rig (`Total Height = 1.80m`) rendered using `sokol_shape` capsules and spheres:
- **Proportions:** Pelvis sphere (`r=0.13m`, resting `y=0.95m`), Spine/Chest capsule (`r=0.14m, h=0.42m`), Head sphere (`r=0.11m`), Thigh capsules (`L1=0.44m`), Calf capsules (`L2=0.43m`), Foot capsules (`0.24m`), Upper Arms (`0.30m`), Forearms (`0.27m`).
- **2-Bone Analytical IK Solver:**
  - Given Hip (`H`), Foot Target (`T`), and forward Knee Pole (`P`), clamp `|T - H|` to `0.995f * (L1 + L2)` to avoid hyperextension snapping.
  - Solve interior hip and knee angles via the Law of Cosines and orient the thigh/calf capsules via `QuatFromToRotation`.
- **Procedural Gait Generator:**
  - Advance `gait_phase` proportional to ground speed (`speed / stride_length`).
  - Plant each foot at a predicted future step position (`pos + vel * lookahead_time + lateral_hip_offset`). When a foot's distance from its ideal hip projection exceeds stride threshold, lift and interpolate it along a parabolic/cycloid arc (`height = step_height * sin(pi * swing_t)`) to the next predicted foothold.
  - **Dynamic Body Mechanics:** Apply centripetal pelvis/torso roll into turns, forward pitch during acceleration, vertical pelvis bobbing synced to double-support/flight phases, opposite-phase arm swing, and smooth head look-at tracking the ball.
- **Procedural Kick & Trap Blending:**
  - Maintain a `kick_weight` (`0.0f` to `1.0f`) and `active_foot` (left/right based on ball relative lateral position).
  - During a kick or trap, plant the non-kicking foot beside the ball (`~0.32m` lateral offset), tilt the torso away from the ball for biomechanical balance, wind the kicking foot back, and drive its IK target cleanly through the exact ball contact point at the moment of impulse.

### C. PES 2013 "FullControl" Mechanics (`player_ctrl.c`)
Map gamepad inputs (`Left Stick`, `Right Stick`, `R1` Sprint, `R2` Close Control, `L2` Manual Modifier, `Cross/A` Pass, `Triangle/Y` Through-Ball, `Circle/B` Cross/Loft, `Square/X` Shoot):
1. **360° Momentum-Based Locomotion:**
   - Separate acceleration, deceleration, and turn-rate curves for **Jog**, **Sprint (`R1`)**, and **Close Control (`R2`)**. Turning at full sprint requires realistic deceleration/plant steps before sharp direction changes.
2. **Discrete Foot-Tap Dribbling (Not Glued to Feet):**
   - When the ball is within control radius (`< 0.85m`), do **not** hard-parent the ball to the player.
• Instead, trigger micro-impulses ("dribble taps") synchronized with the player's stride cadence, pushing the ball ahead along the Left Stick vector so the ball rolls naturally between touches.
• Sprint Knock-On: Double-tapping R1 (or flicking Right Stick while sprinting) kicks the ball 2.5m–4.0m into open space ahead for high-speed bursts.
3. R2 Close Control & Shielding:
	• Holding R2 engages 360° strafing/close-control: player keeps hips/chest oriented toward the goal/target direction while moving omnidirectionally with rapid, short dribble touches (~0.35m ahead) and wide arm balance.
4. Dynamic First Touch & Trap:
	• When an incoming ball (speed > 3.0 m/s) enters the player's reach (< 1.1m):
		• Standard Touch: Cushions momentum slightly and pushes into the Left Stick direction.
		• R2 Dead-Stop Trap: Holding R2 at impact absorbs ~85% of kinetic energy, killing the ball dead at the player's feet.
		• First-Touch Flick/Turn: Flicking Left Stick/Right Stick away from the incoming vector redirects ball momentum past an imaginary defender in one motion.
5. Full Manual Passing, Through-Balls, Crosses & Shooting:
	• Power Gauge: Holding any kick button (0.08s to 0.75s) fills a power gauge (0.0 to 1.0) rendered smoothly beneath the player.
	• 360° Manual Aiming: Launch azimuth comes strictly from the Left Stick direction at button release (fallback to player facing direction if stick is neutral).
	• Shot/Kick Archetypes:
		• Ground Pass (A/Cross): Low trajectory (0°–3° elevation), crisp speed (10–24 m/s), slight topspin so it hugs the grass.
		• Through-Ball (Y/Triangle): Aimed into space with backspin so the ball checks/slows down after bouncing for a runner to latch onto.
		• Lofted Pass / Cross (B/Circle): High trajectory (18°–32° elevation) with lateral curl spin (Magnus curve) driven by Left Stick deflection during wind-up.
		• Manual Shot (X/Square): High velocity (16–33 m/s). Vertical elevation (2° low daisy-cutter to 22° top-corner) is controlled by Left Stick deflection along/against the shot axis and power charge; holding R2 during a shot triggers a Controlled Finesse Shot (reduced max power, high sidespin curl).

6. Phased Execution Plan (One Milestone Per Session)


Milestone 1: Zero-Install Build, Metal Renderer & Procedural Pitch

• Goal: Establish build.sh, native MSL Metal rendering with directional shadow mapping, and a 3D broadcast camera.
• Deliverables:
	• build.sh downloading sokol + HandmadeMath.h into deps/ and compiling build/football_simulator.
	• src/sokol_impl.m defining SOKOL_IMPL and SOKOL_METAL.
	• src/renderer.c/.h with inline MSL shaders supporting directional diffuse/ambient lighting and PCF shadow sampling.
	• Procedural pitch (105m x 68m green turf with alternating mowing stripes), crisp white procedural field markings (touchlines, halfway line, center circle, penalty boxes, penalty spots), and 3D goal frames with crossbars/posts.
	• Smooth damped broadcast camera (L1 resets/centers behind player).

Milestone 2: Custom Football Physics & Debug Launcher

• Goal: Implement realistic ball flight, bounce, turf skid, and Magnus spin.
• Deliverables:
	• src/math_ext.h and src/physics_ball.c/.h running at 120 Hz fixed substeps.
	• Visual debug velocity/spin vectors (toggleable via Select/Share or Tab key) and a debug key/button to fire incoming passes with configurable topspin, backspin, and sidespin toward the center spot.

Milestone 3: Gamepad Bridge & Procedural Y-Bot IK Locomotion

• Goal: Native macOS controller input driving an articulated procedural Y-Bot with realistic gait and turns.
• Deliverables:
	• src/input_macos.m polling GCController (plus WASD/Arrow/Space keyboard fallback for testing without a controller).
	• src/ik_ybot.c/.h rendering the full capsule/sphere Y-Bot hierarchy with 2-bone analytical leg/arm IK, cycloid foot trajectories, centripetal turn lean, and head look-at tracking the ball.

Milestone 4: PES 2013 Dribbling, R2 Close Control & First Touch

• Goal: Connect the player to the ball with discrete foot-tap dribbling and dynamic trapping.
• Deliverables:
	• Discrete stride-synced dribbling impulses, R1 sprint knock-ons, R2 close-control omnidirectional dribbling, and R2 dynamic first-touch trapping/redirecting incoming passes from Milestone 2's ball launcher.
	• Procedural foot-to-ball contact blending during dribble touches and traps.

Milestone 5: Full Manual Passing, Through-Balls, Crosses & Shooting

• Goal: Complete the PES FullControl offensive toolkit with procedural kick animations and on-pitch visual feedback.
• Deliverables:
	• Ground passes, backspin through-balls, curled crosses, driven manual shots, and R2 finesse shots.
	• Procedural plant-foot placement, torso counter-lean, and kicking-foot IK strike synchronization.
	• Minimalist world-space visual feedback: subtle power-gauge ring around the player's feet and a fading ground aim indicator line.

7. Code Quality & Debugging Standards

• Coordinate System: Right-handed Y-up (+X right touchline, +Y up, +Z toward near touchline; pitch lies on Y = 0 plane centered at (0, 0, 0)).
• Units: Strict SI metric units everywhere (meters, seconds, kilograms, radians).
• Debug Overlays: Include a lightweight line-batch renderer in renderer.c to visualize IK foot targets, knee pole vectors, ball trajectory arcs, and manual aim vectors when debug mode is toggled.