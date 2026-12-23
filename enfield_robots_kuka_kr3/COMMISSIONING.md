# Running the generated KRL on a real KR 3 R540

The programs have been checked in `enfield_krl_runtime` only. They have not run on a KUKA
controller, OfficeLite or KUKA.Sim. This list says what has to be done before and during the
first run. It does not replace the risk assessment of the cell (ISO 10218-2, ISO 12100) or the
manuals delivered with the robot.

## 1. Safety of the cell

- [ ] Emergency stop and operator safety (door, fence, scanner) are wired to the safety
      interface of the KR C4 compact (X11 or the Ethernet safety interface) and tested. The stop
      input of the program is ordinary logic. **It is not an emergency stop.**
- [ ] Welding, laser and other dangerous process outputs are also switched off by the safety
      circuit. An emergency stop halts the program, and `$OUT` keeps its state.
- [ ] The KR 3 has no force limiting. Tasks with mode `collaborative` or `hybrid` run behind a
      fence as well, unless the cell has its own certified speed and separation monitoring.
- [ ] Nobody is inside the reach of the robot. The arm reaches 541 mm to the wrist, plus 75 mm to
      the flange, plus the tool, plus the stopping distance from step 3.

## 2. Measure the cell

Copy `enfield_core/enfield_core/config/krl_cell.json`, for example to `my_cell.json` outside the
repository, and enter the values. The defaults are assumptions.

| Field | Value |
|---|---|
| `tcp_mm_deg` | TCP in the flange frame (X, Y, Z in mm, A, B, C in deg), from the TCP calibration |
| `load.mass_kg` | everything on the flange: tool and part |
| `load.cog_mm` | its centre of gravity in the flange frame, from CAD or KUKA.LoadDetect |
| `load.inertia_kg_m2` | its moments of inertia at the centre of gravity |
| `process_stop` | number of the stop input and the level that means stop. `false` for a contact that opens on stop, which also detects a broken wire |
| `output_offset` | `$OUT` number of IR port 0 |
| `measured` | `true` when all values above are measured |

The rated payload of the KR 3 is 2 kg. Up to 3 kg are allowed only when the centre of gravity is
close to the flange: about 91 mm for 3 kg and 123 mm for 2.5 kg. T102 (3 kg), T103, T107 and T108
(2.5 kg) are above the rated payload. Check them with KUKA.Load.

Set `tool_half_width_mm` in `enfield_core/enfield_core/config/robot_envelope.json` to the real
tool. The default is 40 mm.

Tasks for the real robot: T001, T005, T010, T012, T013, T014, T015 and the eight tasks in
`enfield_tasks/ir/tasks_kr3`. For T004 use T104.

## 3. Generate and check

```bash
export PYTHONPATH=enfield_core:enfield_tasks:enfield_translators:enfield_krl_runtime
python -m enfield_translators.krl_translator --tasks-dir enfield_tasks/ir/tasks_kr3 \
    --output-dir /tmp/krl_lab --cell my_cell.json
python -m enfield_krl_runtime.preflight /tmp/krl_lab --tasks-dir enfield_tasks/ir/tasks_kr3 \
    --cell my_cell.json
```

- [ ] Every program to be used shows PASS.
- [ ] The column "STOP 1 mm" is part of the distance to fence and fixtures. It is an estimate
      from the graphs of KUKA for axes 1 to 3; measure the real value.
- [ ] Tables, fixtures and cables are compared with the paths by hand. The check knows only the
      robot, the tool and the zones of the task.

## 4. On the controller

- [ ] The programs load without a message. `BAS`, `IR_STOPM` and `MsgQuit` are parts of KSS 8.
- [ ] Robot type, mastering and the software axis limits are correct.
- [ ] First run in T1 with 10 % override, without tool energy and without part, step by step (MSTEP).
- [ ] Move to the ready pose (A1 0, A2 -90, A3 90, A4 0, A5 90, A6 0) by hand first. The path from
      any other start position is not checked.
- [ ] Stop input during a linear and a joint motion: the robot brakes, process outputs go off,
      a gripper stays closed. After release and Start the program ends without a motion.
- [ ] Emergency stop during a motion, then the same with the door. After an emergency stop Start
      can complete the interrupted motion. Reset the program instead.
- [ ] TCP position at two targets compared with the program.
- [ ] Higher override and T2 or AUT only after all of this, with the fence closed. The programs
      refuse Automatic External, because it has no BCO run.
- [ ] Date, KSS version, cell file and results are written down with the experiment data.

## Sources

- KUKA, Spez KR 3 AGILUS V3 (2017-03-21): payload diagram (4.1.3), stopping distances (4.5).
- KUKA, KR C4 compact Specification V10 (2018): safety interface (6.5), T1 (5.5).
- KUKA, KSS 8.6 System Variables V1 (2022): `$LOAD`, `$POS_ACT`, `$MODE_OP`.
- KUKA, KRL Reference Guide 4.1 and KSS 5.2 Expert Programming: `INTERRUPT`, `BRAKE`, `HALT`,
  `RESUME`, advance run. The manual of the installed KSS 8 version has priority.
