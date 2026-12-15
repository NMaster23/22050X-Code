# 22050X-Code

Code for VEX V5 team **22050X Paradox** (2026–2027 season).

This repository holds several independent robot programs, each compiled into a
different V5 program slot. Most are C++ projects built on
[PROS](https://pros.cs.purdue.edu/) 4.2.3 + [LemLib](https://lemlib.readthedocs.io/) 0.5.6;
one is a Rust experiment built on [vexide](https://vexide.dev/).

## Programs

| Folder | Slot | Language / stack | Purpose |
| --- | --- | --- | --- |
| `22050X-Driver` | 1 | C++ / PROS + LemLib | Main competition program (driver + autonomous) |
| `22050X-Driver-2` | 2 | C++ / PROS + LemLib | Experimental variant of the main program |
| `22050X-Driver-Auton-Immediate` | 3 | C++ / PROS + LemLib | Runs the autonomous routine immediately on startup |
| `22050X-Driver-Auton-Immediate-4` | 4 | C++ / PROS + LemLib | Second immediate-run variant |
| `22050X-Autonomous` | 7 | C++ / PROS + LemLib | Autonomous development + on-screen pose readout |
| `22050X-Autonomous-2` | — | C++ / PROS + LemLib | Autonomous rewrite using `field_map.hpp` + `robot_fsm.hpp` |
| `Odom` | 3* | C++ / PROS + LemLib | Odometry / port verification tool |
| `Tune` | 3* | C++ / PROS + LemLib | LemLib PID tuning sandbox |
| `Test-Robot` | — | C++ / PROS + LemLib | Separate 6-motor test robot (driver control) |
| `v5-driver` | 1* | Rust / vexide | Rust rewrite skeleton (not yet on the main robot) |

`*` Shares a slot with another program — whichever uploads last wins. Change the
slot in `project.pros` before uploading.

## Hardware map (main robot, C++ projects)

| Subsystem | Port(s) |
| --- | --- |
| Drive | 20, -10, -7, 9 (600 rpm, 4" omni, 10" track width) |
| Cascade lift | 1, -2 |
| Intake | 19 |
| End-effector pivot | 18, rotation sensor on 13 (3:1) |
| End-effector roller | 14 |
| IMU | 12 |
| Odom tracking wheels | X = 3, Y = 17 |

The `Test-Robot` project uses a different map (ports 12/17/18/19/20/11, 2.75" wheels);
`v5-driver` currently uses yet another map. Check `src/` in each project.

## Driver controls (`22050X-Driver`)

| Input | Action |
| --- | --- |
| Left stick Y / right stick X | Arcade drive (auto-slows as the cascade rises) |
| L1 / L2 | Cascade up / down |
| R1 / R2 | Intake in / out |
| X | Pickup macro (arm + cascade) |
| A | Toggle claw position |
| D-pad Right | Raise/lower arm + cascade macro |
| D-pad Up / Down | Manually jog the arm |
| B | Reverse the end-effector for 3 s |

## Building and uploading

Each C++ project is a standalone PROS project:

1. Open the project folder in VS Code with the PROS extension installed.
2. Use **PROS → Build & Upload**, or run `make` in the project folder and upload
   with the PROS CLI.

The Rust project uses `cargo-v5`:

```console
cd v5-driver
cargo v5 build
cargo v5 upload
```

## Notes

- Every C++ project vendors its own copy of LemLib, the PROS kernel, and liblvgl
  under `include/` and `firmware/`. This keeps each project self-contained but means
  library upgrades must be applied per project.
- Build outputs (`bin/`, `.d/`, `compile_commands.json`) are ignored by git.
- `*lead_secret.hpp` is gitignored and must be supplied locally; see
  `Test-Robot/include/approval_gate.hpp`.
- License: GPL-3.0 (see `LICENSE`). Bundled libraries keep their own licenses.
