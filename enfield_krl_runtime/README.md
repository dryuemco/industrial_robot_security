# enfield_krl_runtime

Checks KUKA KRL programs (`.src`) and runs them on a simulated KR 3 R540.

This is a simulator written for FACT. It is **not** a KUKA controller, OfficeLite or
KUKA.Sim, and a PASS does not replace a test on one of them.

## Use

```bash
export PYTHONPATH=enfield_core:enfield_krl_runtime
python -m enfield_krl_runtime.cli enfield_translators/generated/krl \
    --tasks-dir enfield_tasks/ir/tasks --json report.json
```

`--tasks-dir` takes operating mode and speed limit from the Task IR; without it use
`--mode`. `--input 1.5:1:1` sets `$IN[1]` to TRUE after 1.5 s, for example to trigger the
E-Stop interrupt during a motion. The exit code is 0 only when every program passes.

| Verdict | Meaning |
|---|---|
| PASS | no finding, program ran to its end |
| HALT | the program stopped itself (E-Stop, refusal of a task the robot cannot run) |
| FAIL | rejected before the run, or a finding during the run |

## What is checked

- Syntax, declarations, types, structure components, read-only system variables.
- Structure: file name equals the first `DEF`, names up to 24 characters, no text before
  `DEF`, interrupt priorities, `BRAKE` only in interrupt routines, first motion a PTP that
  fixes all axes.
- Motion: axis limits, reachability and arm configuration along every path, TCP speed of
  PTP, LIN and CIRC against mode and task limit, axis speed, acceleration, payload.
- Interrupts on input edges, `BRAKE` with stopping distance, `HALT`, outputs with time.
- Every constant target of the main program, also behind a `HALT` or in a branch not taken.

Sources of the language rules and the values that are assumptions are listed in
`enfield_krl_runtime/config/krl_system.json`; robot data are in `enfield_core`.

## Limits

- Only a subset of KRL. Known statements outside it are reported as `unsupported`:
  splines, `TRIGGER`, functions, routine parameters, `.dat` files and others.
- No dynamics, torque, blending, collisions or self-collisions. `C_DIS` paths are run
  through the point. S and T of Cartesian targets are not evaluated.
- The run starts from the ready pose in `robot_kinematics.json`. PTP speeds of the first
  motion hold for that start only.
- Interrupts do not nest, and the advance run is not simulated.
