# Football Simulator

A zero-dependency 3D football (soccer) gameplay prototype in pure **C11** — a
Pro Evolution Soccer 2013 *"FullControl"* style feel study with discrete
foot-tap dribbling, dynamic first touch, 360° manual passing, through-balls,
curled crosses and manual shooting.

Everything you see is generated in code: the pitch, the goals, the ball and an
articulated mannequin driven by analytical inverse kinematics. There are no
`.fbx`, `.gltf`, texture or keyframe-animation files anywhere in the repository,
no engine, and no package manager. One `./build.sh` and you are playing on
macOS with nothing but Xcode Command Line Tools.

---

## Highlights

- **360° momentum-based locomotion** — separate acceleration, deceleration and
  turn-rate curves for jog, sprint (`R1`) and close control (`R2`); turning at
  full sprint costs you real deceleration and plant steps.
- **Discrete foot-tap dribbling** — the ball is never parented to the feet. It is
  nudged by stride-synced micro-impulses, so it rolls naturally between touches.
- **FullControl toolkit** — `R1` sprint knock-on, `R2` close-control shielding,
  `L2` chop, `R1+R2` super cancel, fake shot, finesse shot, chip.
- **Dynamic first touch** — standard cushion, `R2` dead-stop trap (~85% of the
  kinetic energy killed), aerial cushion, first-touch flick/turn, headers and
  volleys.
- **Custom analytical ball physics** at a fixed 120 Hz substep — speed-dependent
  drag (with a drag crisis), Magnus curve/dip/float, turf bounce with a
  contact-patch friction impulse that couples linear and angular velocity, and
  rolling resistance.
- **Procedural Y-Bot** — hierarchical capsule/sphere rig with 2-bone analytical
  leg and arm IK, cycloid swing arcs, centripetal turn lean, arm counter-swing,
  head look-at tracking the ball, and kick/trap blending with a planted foot.
- **Native Metal** — inline MSL shaders (no `sokol-shdc`), directional sunlight
  with a shadow map and PCF sampling, a 105 × 68 m procedural pitch with mowing
  stripes, crisp markings and goal frames.
- **Gamepad first** — `GCController` polling for DualSense/DualShock, Xbox and
  MFi pads, with a full keyboard fallback for testing without hardware.
- **Headless verification** — `--selftest` runs 66 scripted physics/IK/gait/
  dribble checks (currently **0 failures**); `--shots` prints the simulated
  flight table for every kick archetype.

---

## Requirements

- macOS (Apple Silicon or Intel) with **Xcode Command Line Tools**:
  ```bash
  xcode-select --install
  ```
- A gamepad is optional — the keyboard drives everything.

No Homebrew, no CMake, no Ninja, no Python, no `sokol-shdc`.

---

## Build & run

```bash
git clone https://github.com/souravugupta/football-simulator.git
cd football-simulator
./build.sh
./build/football_simulator
```

`build.sh` is self-bootstrapping:

- The six single-header dependencies live in `deps/` and are **vendored in git**,
  so a fresh clone builds offline. If any header is missing, `build.sh` fetches
  it with `curl` from a pinned revision (raw.githubusercontent.com with a
  jsDelivr mirror as fallback). `./build.sh --deps-only` just refreshes them.
- The compile is a single `clang` invocation:

  ```bash
  clang -std=c11 -O2 -g -Wall -Wextra -Werror -fobjc-arc \
      -DSOKOL_METAL -Ideps -Isrc src/*.c src/*.m \
      -framework Cocoa -framework QuartzCore -framework Metal \
      -framework MetalKit -framework GameController \
      -o build/football_simulator
  ```

  `-Werror` is enforced: the tree compiles with zero warnings.

Pinned dependency revisions:

| Dependency | Revision |
|---|---|
| [sokol](https://github.com/floooh/sokol) (`sokol_app`, `sokol_gfx`, `sokol_glue`, `sokol_shape`, `sokol_time`) | `93aa187b5d387cc24b7290b3ca3f13f61e139e7c` (2026-11-10) |
| [HandmadeMath](https://github.com/HandmadeMath/HandmadeMath) | `661fef0893bccfe30342049e848b8d54e7430234` |

---

## Command-line flags

| Flag | Effect |
|---|---|
| *(none)* | Run the interactive prototype. |
| `--selftest` | Run the headless physics / IK / gait / dribble checks, print the report and exit with the failure count. |
| `--demo` | Drive the player with a scripted run (dribble, then a charged shot, on a 6 s cycle) — no pad needed; debug overlay is on. |
| `--shots` | Print the simulated flight table for every kick archetype (speed, elevation, apex, height at 18 m, bounce point) and exit. |
| `--help`, `-h` | Print usage. |

```console
$ ./build/football_simulator --selftest
...
    66 checks, 0 failures
```

---

## Controls

### Gamepad (PlayStation naming — the HUD legend matches)

| Input | Action |
|---|---|
| Left stick | 360° movement intent (camera-relative) |
| Right stick | Manual aim / first-touch direction |
| `R1` | Sprint — **double tap** knocks the ball 2.5–4.0 m into space |
| `R2` | Close control & shielding (analog) — also the trap and finesse modifier |
| `L2` | Manual modifier: loft/chip modifier, and chop when used with a stick direction |
| `L1` | Recentre the broadcast camera behind the player |
| `Cross` (A) | Ground pass |
| `Triangle` (Y) | Through-ball (backspin, checks after the bounce) |
| `Circle` (B) | Cross / lofted pass (lateral curl) |
| `Square` (X) | Shoot |
| `Square + R2` | Controlled finesse shot (less power, high curl) |
| `Square + L2` | Chip |
| `Square + Cross` | Fake shot |
| `R1 + R2` | Super cancel (abandon the current action) |
| `Select` / `Share` | Toggle the developer overlay |

Every kick button charges a power gauge while held (0.08 s → 0.0, 0.75 s → 1.0),
drawn as a ring at the player's feet with a fading ground aim line. Launch
azimuth comes from the stick at release, falling back to the player's facing.

### Keyboard fallback

| Key | Action |
|---|---|
| `W A S D` / arrows | Move |
| `Space` | Sprint — **double tap** to knock the ball on |
| `Left Ctrl` | Close control / trap (`R2`) |
| `O` | Loft / chip modifier (`L2`) — note: this key also toggles camera auto-orbit |
| `J` | Pass |
| `K` | Through-ball |
| `L` | Cross / lofted pass |
| `I` | Shoot (`I` + `Left Ctrl` = finesse) |
| `Q` / `E` | Orbit the camera (also feeds manual aim, so prefer the right stick for aiming) |
| `Z` / `X` | Zoom out / in |
| `C` / `V` | Tilt the camera |
| `R` | Recentre the camera behind the player |
| `Tab` | Toggle the debug overlay |
| `Esc` | Quit |

**Debug ball launcher** (Milestone 2 test harness, fires a ball from 30 m out at
the centre spot): `1`–`6` select a preset (`ground pass`, `driven shot`,
`dipping shot`, `backspin lob`, `curl left`, `curl right`), `Enter` fires it,
`[` / `]` scale spin, `-` / `=` scale power, `B` resets the ball to the centre
spot.

---

## Kick archetypes

Straight from `--shots` (simulated with the real ball physics; elevation is
power-driven):

| Archetype | Speed | Elevation | Spin intent |
|---|---|---|---|
| Ground pass | 10–24 m/s | 0°–3° | +25 rad/s topspin (hugs the grass) |
| Through ball | 9–18 m/s | 2°–5° | −70 rad/s backspin (checks after the bounce) |
| Cross | 12–24 m/s | 18°–32° | +15 rad/s topspin, up to 120 rad/s curl |
| Driven shot | 18–33 m/s | 2°–12° | +20 rad/s topspin |
| Finesse shot | 12–26 m/s | 6°–15° | +10 rad/s topspin, up to 110 rad/s curl |
| Chip | 12–16 m/s | 30°–42° | −30 rad/s backspin |

Sample `--shots` rows at full power:

```text
archetype     power      speed      elev     apex   at 18 m   bounce
ground pass    1.00    24.0 m/s    3.0 deg   0.17 m   -1.00 m    4.5 m
through ball   1.00    18.0 m/s    5.0 deg   0.41 m   -1.00 m   11.9 m
cross          1.00    24.0 m/s   32.0 deg   6.02 m    6.02 m   32.0 m
driven shot    1.00    33.0 m/s   12.0 deg   1.69 m    1.56 m   27.2 m
finesse shot   1.00    26.0 m/s   15.0 deg   1.92 m    1.59 m   24.7 m
chip           1.00    16.0 m/s   42.0 deg   5.54 m    1.41 m   19.1 m
```

---

## Repository layout

```text
football_simulator/
├── AGENTS.md              # Full architectural specification & milestone plan
├── build.sh               # Self-bootstrapping clang + curl build script
├── LICENSE                # MIT
├── deps/                  # Vendored single-header dependencies (pinned)
│   ├── HandmadeMath.h
│   ├── sokol_app.h  sokol_gfx.h  sokol_glue.h  sokol_shape.h  sokol_time.h
└── src/
    ├── main.c             # Sokol callbacks, 120 Hz fixed-timestep loop, broadcast
    │                      # camera, keyboard fallback, CLI flags, HUD, goal scoring
    ├── sokol_impl.m       # SOKOL_IMPL + SOKOL_METAL compilation unit, logger wiring
    ├── log.h              # Shared logging callback for sokol_app / sokol_gfx
    ├── math_ext.h/.c      # ClampF, LerpF, SmoothDampF, SafeNormV3, Vec3ProjectOnPlane,
    │                      # Vec3Reflect, QuatFromToRotation, QuatLookRotation
    ├── input.h            # Pure C11 input state (axes, buttons, device name)
    ├── input_macos.m      # Apple GCController polling (DualSense / Xbox / MFi)
    ├── physics_ball.h/.c  # Ball kinematics: drag, Magnus, bounce, skid, roll
    ├── ik_ybot.h/.c       # Y-Bot rig, 2-bone analytical IK, gait, lean, kick blend
    ├── player_ctrl.h/.c   # PES FullControl state machine: dribble, trap, kicks
    └── renderer.h/.c      # Inline MSL shaders, shadow pass, pitch, goals, ball,
                           # HUD text and the world-space debug line batch
```

Roughly 7,000 lines of C11 (plus the two Objective-C glue units). Every gameplay,
physics, IK and math module is **pure C11 and render-free**, which is why the
headless self tests can drive them directly.

---

## How it works

### Simulation loop

`src/main.c` accumulates frame time and steps the world at a fixed **120 Hz**
(`FS_FIXED_DT = 1/120`, frame delta clamped to 0.25 s). A single update step
advances the player controller, the Y-Bot pose and the ball, then the renderer
draws one frame.

### Ball physics (`physics_ball.c`)

Ball radius 0.11 m, mass 0.43 kg, gravity 9.81 m/s², air density 1.225 kg/m³.
Semi-implicit Euler with up to four sub-steps for fast balls:

1. **Drag** — `F_d = -½ ρ C_d A |v| v`, with `C_d` dropping from 0.45 to 0.24
   across the drag crisis (14–20 m/s) so driven shots keep their pace.
2. **Magnus** — `F_m = S_m · (ω × v)`; topspin dips, sidespin curls, backspin
   floats.
3. **Turf contact** — normal restitution 0.62 plus a Coulomb friction impulse at
   the contact patch, which transfers spin into linear velocity (backspin checks
   the ball, topspin drives it on).
4. **Rolling** — rolling resistance plus the rolling constraint
   `ω = (ŷ × v_horiz) / R`, and a sleep threshold so a resting ball stops
   integrating.

### Procedural Y-Bot (`ik_ybot.c`)

A 1.80 m mannequin built from capsules and spheres (pelvis r 0.13 m, chest
capsule 0.42 m, head r 0.11 m, thighs 0.44 m, calves 0.43 m, feet 0.24 m, upper
arms 0.30 m, forearms 0.27 m). Each leg and arm is solved with an analytical
two-bone IK: the target distance is clamped to 0.995·(L1 + L2) to prevent
hyperextension snapping, the interior angles come from the Law of Cosines, and
each bone is oriented with `QuatFromToRotation`. Gait phase advances with ground
speed; a foot is lifted and swung on a cycloid arc to its predicted foothold once
it drifts past the stride threshold. Turns add centripetal pelvis/torso roll,
acceleration adds forward pitch, and the head tracks the ball.

### FullControl player (`player_ctrl.c`)

A single state machine owns the ball relationship: dribble taps, knock-ons,
close control, chops, traps, headers, volleys and the kick charge/execution
timeline. Kicks are animated procedurally — plant the non-kicking foot ~0.32 m
lateral to the ball, counter-lean the torso, wind the kicking foot back and
drive it through the contact point at the moment the impulse is applied.

### Rendering (`renderer.c`)

Native MSL vertex/fragment sources are passed straight to `sg_make_shader()`;
there is no shader compiler step. A directional light renders a shadow map
(pitch, goals, ball, mannequin) that the main pass samples with PCF. World space
is right-handed, Y-up, pitch on the `Y = 0` plane, SI units throughout, and
Metal's `[0, 1]` clip-space depth is respected everywhere
(`HMM_Perspective_RH_ZO`, `HMM_Orthographic_RH_ZO`, radians only).

The same renderer owns a lightweight world-space line batch used for gameplay
feedback (power gauge ring, aim line) and, behind the debug toggle, for IK foot
targets, knee poles, foothold markers, gaze direction, ball velocity/spin vectors
and predicted trajectories.

---

## Verification

- `./build.sh` — clean compile, zero warnings (`-Wall -Wextra -Werror`).
- `./build/football_simulator --selftest` — 66 headless checks covering ball
  physics invariants (no NaN, plausible carry, mirrored curl, backspin-check vs
  topspin-drive, monotonic energy), gait/IK behaviour, dribble touch reach, trap
  cushion, chop angle, and the kick archetype bands. Currently **66 checks,
  0 failures**.
- `./build/football_simulator --shots` — review the feel of every archetype
  numerically without launching the window.
- `./build/football_simulator --demo` — hands-free scripted run with the debug
  overlay on.

---

## Scope

**In scope:** single-player 360° locomotion, ball physics, dribbling, close
control, dynamic first touch, manual passing, through-balls, crosses and manual
shooting — all five milestones of `AGENTS.md` are implemented.

**Deliberately out of scope:** 11v11 AI matches, opponents, stadium crowds,
menus, sound, and any external 3D/animation asset pipeline.

---

## Credits & license

Built on [sokol](https://github.com/floooh/sokol) by Andre Weissflog and
[HandmadeMath](https://github.com/HandmadeMath/HandmadeMath), both vendored under
their own permissive licenses.

This project is released under the **MIT License** — see [LICENSE](LICENSE).
Copyright (c) 2026 Sourav Gupta.

