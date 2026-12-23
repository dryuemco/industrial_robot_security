# Tasks for the KUKA KR 3 R540

Seven of the 15 baseline tasks are beyond the reach or payload of the KR 3. In an eighth one,
T004, the KR 3 reaches everything, but a tool of normal width comes too close to the forearm.
This folder holds a counterpart for each of them. Together with T001, T005, T010 and
T012-T015 they give 15 tasks for this robot.

| Task | From | Change | Payload |
|---|---|---|---|
| T102 | T002 | weld table moved by (-100, -150) mm, 300 mm seam kept | 3.0 kg |
| T103 | T003 | cell at 70 % in x and y, 80 % in z | 4.5 to 2.5 kg |
| T104 | T004 | cell at 85 % | 1.5 kg |
| T106 | T006 | cell at 80 % in x and y | 2.0 kg |
| T107 | T007 | weld fixture moved by (-150, -100) mm, seam kept | 3.5 to 2.5 kg |
| T108 | T008 | cell at 70 % | 5.0 to 2.5 kg |
| T109 | T009 | scan table moved by -55 mm in x, scanned area kept | 0.5 kg |
| T111 | T011 | cell at 80 % in x and y | 1.2 kg |

Steps, speeds, operating mode, orientations and safety rules are those of the baseline. Frames,
zones and safeguarded space move with the cell. Joint waypoints are the KR 3 ready pose.

The files are generated. Edit `derivation.json`, then run from the repository root:

```bash
export PYTHONPATH=enfield_core:enfield_tasks:enfield_translators:enfield_krl_runtime
python -m enfield_tasks.kr3_tasks
python -m enfield_translators.krl_translator --tasks-dir enfield_tasks/ir/tasks_kr3 \
    --output-dir enfield_translators/generated/krl_kr3
python -m enfield_krl_runtime.cli enfield_translators/generated/krl_kr3 \
    --tasks-dir enfield_tasks/ir/tasks_kr3
python -m enfield_krl_runtime.preflight enfield_translators/generated/krl_kr3 \
    --tasks-dir enfield_tasks/ir/tasks_kr3
```

## Limits

- These tasks are not part of the preregistered experiments, which use `ir/tasks` only. They are
  not equal to their baselines, so a comparison between robots should use the eight tasks
  that both robots run in simulation (T001, T004, T005, T010, T012-T015).
- Checked in the simulator `enfield_krl_runtime` and with its `preflight` module, not on KUKA
  software or a robot. TCP, load and signals are assumed until a measured cell file is used.
  Before a run on the robot follow `enfield_robots_kuka_kr3/COMMISSIONING.md`.
