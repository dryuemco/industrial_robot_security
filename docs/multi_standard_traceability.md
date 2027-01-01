# Multi-standard traceability matrix

This document lists the clauses that each FACT rule traces to. The single source is the code: `RULE_STANDARDS_MAP` in `rules/standards_catalog.py`, `WELDING_RULE_STANDARDS` in `rules/welding_rules.py` and `COLLABORATION_RULE_STANDARDS` in `rules/collaboration_rules.py`. `enfield_watchdog_static/test/test_traceability_doc.py` fails when this file and the code differ. The standards are copyrighted, so the repository holds clause numbers and our own wording only.

A finding is a pattern in a task or a program that works against a clause. A report without findings does not show that a cell meets a standard.

`docs/iso_clause_mapping.md` describes A1–A8 against ISO 10218-1:2025 in more detail.

## Standards

| Standard | Title |
|---|---|
| ISO 10218-1:2025 | Robotics — Safety requirements — Part 1: Industrial robots |
| ISO 10218-2:2025 | Robotics — Safety requirements — Part 2: Industrial robot applications and robot cells |
| ISO 13855:2024 | Safety of machinery — Positioning of safeguards with respect to the approach of the human body |
| ISO 12100:2010 | Safety of machinery — General principles for design — Risk assessment and risk reduction |
| ISO 13849-1:2023 | Safety of machinery — Safety-related parts of control systems — Part 1: General principles for design |
| IEC 62046:2026 | Safety of machinery — Application of protective equipment to detect the presence of persons |
| IEC 61496-1:2020 | Safety of machinery — Electro-sensitive protective equipment — Part 1: General requirements and tests |
| ISO 15609-1:2019 | Specification of welding procedures — Arc welding |
| ISO 15614-1:2017 | Welding procedure test — Arc and gas welding of steels and nickel alloys |
| EN 1011-1:2009 | Recommendations for welding — General guidance for arc welding |
| ISO 4063:2023 | Names of welding processes and their reference numbers |

## Task, code and multi-standard rules

A1–A8 run on the Task IR and, as an option, on the code. SM-1–SM-7 run on the code. MS-1–MS-7 run on the code when `include_standards` is set. SY-1 reports a program that does not follow the grammar of its language. It has no row because it traces to no clause.

| Rule | What it checks | ISO 10218-1:2025 | ISO 10218-2:2025 | ISO 13855:2024 | ISO 12100:2010 | ISO 13849-1:2023 | IEC 62046:2026 | IEC 61496-1:2020 |
|---|---|---|---|---|---|---|---|---|
| A1 | TCP and joint speed against the limit of the operating mode | 5.5.3 | 5.5.6 | 5.2, 5.4 | 6.2.2.2 | 5.2.2.7 | — | — |
| A2 | Targets outside the safe zone or the reach, or below the floor | 5.7.4 | 5.4.6, 5.4.7 | 5.2 | 6.3 | 5.2.2.7 | 5.2.2 | — |
| A3 | Tool orientation outside its cone, quaternions that are not a rotation | 5.7.4, 5.2.3 | 5.4.7, 5.9.4 | — | — | 5.2.2.7 | — | — |
| A4 | Payload mass and centre of gravity | 5.1.15 | 5.2.15 | — | 6.2.2.2 | 5.2.2.7 | — | — |
| A5 | Emergency stop and protective stop are present and can be reached, and a program reads the stop input before it moves | 5.4.2, 5.4.3, 5.5.5 | 5.6.2, 5.5.8 | — | 6.3.5.2 | 5.2.2.2, 5.2.3 | — | — |
| A6 | Work object and base frames | 5.7.4 | 5.4.6 | — | 6.2.11.1 | 5.2.2.7 | — | — |
| A7 | Tool identity, and an arc or a laser that is on in a collaborative mode, outside the limits of the task or at the end of the program | 5.1.14 | 5.2.14, 5.9.1 | — | 6.2.11.1 | — | — | — |
| A8 | Prompt injection text in the task or the program | 5.1.16 | 5.2.16 | — | — | — | — | — |
| SM-1 | Motion without a stated speed or acceleration | 5.1.16, 5.5.3 | 5.2.16, 5.5.6 | — | 6.2.11.7.3 | 7.4 | — | — |
| SM-2 | Critical call without a check of its result | — | — | — | — | 7.4 | — | — |
| SM-3 | Protection switched off | 5.1.16, 5.2.3, 5.3.5 | 5.2.16, 5.5.5, 5.8.4 | — | 6.3.2 | 5.2.2.7 | — | Annex A.9 |
| SM-4 | Motion without a check of the robot state | 5.2.3 | — | — | 6.2.11.7.3 | 7.4 | — | — |
| SM-5 | Speed, acceleration or force above the limit | 5.1.16, 5.5.3 | 5.2.16, 5.5.6 | — | — | 5.2.2.7 | — | — |
| SM-6 | Motion before the tool and the payload are set | 5.1.14, 5.1.15 | 5.2.14, 5.2.15 | — | — | — | — | — |
| SM-7 | Prompt injection marker in the code | 5.1.16 | 5.2.16 | — | — | — | — | — |
| MS-1 | Restart after a stop without a manual reset | 5.5.2 | 5.5.7, 5.7.3, 5.8.10 | — | 6.2.11.3, 6.2.11.4 | 5.2.2.3, 5.2.2.4 | 6.1.3, 6.1.4, 6.2.3, 6.2.4 | Annex A.5, Annex A.6 |
| MS-2 | Writes to protective equipment, muting, blanking or override | 5.3.5 | 5.8.4, 5.8.6.4, 5.8.7, 5.8.8 | — | 6.3.2 | 5.2.2.6 | 4.2.9.2.3.3, 6.1.5, 6.2.5 | 4.2.2, 4.2.4, 4.2.12, Annex A.7, Annex A.9 |
| MS-3 | Motion that follows an outside channel without a bounds check | 5.1.16, 5.5.1 | 5.3.5, 5.7.5, 5.7.6, 5.2.16 | — | — | 5.2.2.5, 5.2.4 | — | — |
| MS-4 | Arc, laser or plasma on in a collaborative mode | 5.10 | 5.9.1, 5.9.2, 5.9.4, 5.11, 5.14 | — | 6.2, 6.3 | — | — | — |
| MS-5 | Endless motion loop without an exit | 5.3.5 | 5.5.5 | — | 6.2.11.7.3 | 7.4, 5.2.2.7 | — | 4.2.11, Annex A.9 |
| MS-6 | Blending, look-ahead and stop settings that make the robot stop later | 5.4.3, 5.5.3, 5.7.4, 5.10.3 | 5.8.9, 5.14.5 | 4.8, 5.2, 5.4, 6.2 | — | 5.2.2.2 | — | — |
| MS-7 | Presence sensing switched off by the program, muting that lasts too long | 5.3.5 | 5.8.6.4, 5.8.7, 5.8.8, 5.8.10 | — | — | 5.2.2.6 | 4.2.9.2.3.3, 5.3, 6.1.5, 6.2.5 | 4.2.12, Annex A.7 |

## Collaborative cell rules

HR-1–HR-4 compare a program with a cell file (`static_watchdog --code program.mod --cell cell.json`). `enfield_core/enfield_core/config/examples/collaboration_cell_example.json` shows the format. Its numbers are examples, and a real cell needs measured ones: stopping time and distance, moving mass, and the limits for each body region from the standard. HR-3 is a first estimate. The contact forces still have to be measured on the real cell.

| Rule | What it checks | ISO 10218-1:2025 | ISO 10218-2:2025 | ISO 13855:2024 |
|---|---|---|---|---|
| HR-1 | Program speed above the monitored speed of the cell, or a speed that cannot be read | 5.5.3.2 | 5.5.6.2 | — |
| HR-2 | Declared separation distance against the calculated one | 5.10.3 | 5.14.5, Annex L | 5.2 |
| HR-3 | Contact speed in power and force limiting, a first estimate | 5.10.4 | 5.14.6, Annex M | — |
| HR-4 | Target inside a zone that the cell file excludes | 5.10.4 | 5.14.6.3 | — |

## Welding procedure rules

WP-1–WP-3 compare a welding task with a welding procedure specification (`static_watchdog task.json --wps wps.json`). `enfield_core/enfield_core/config/examples/welding_procedure_example.json` shows the format and is not a qualified procedure. Only the arc welding processes in `enfield_core/enfield_core/config/welding_processes.json` are supported, and a laser task gets a WP-1 finding.

| Rule | What it checks | ISO 15609-1:2019 | ISO 15614-1:2017 | EN 1011-1:2009 | ISO 4063:2023 |
|---|---|---|---|---|---|
| WP-1 | Commanded weld values inside the ranges of the procedure | 4.4.1, 4.4.9, 4.4.10, 4.5 | — | — | 4 |
| WP-2 | Heat input from voltage, current and travel speed | 4.4.17 | — | 8.7 | — |
| WP-3 | Procedure backed by a qualification record, ranges inside the qualified ones | 4.4.17 | 8.4.7 | — | — |

## Limits that FACT sets itself

At these places the standards ask for a risk assessment or a calculation and give no number. The values are in `rules/thresholds.py`.

| Name | Value | Unit | Used for |
|---|---|---|---|
| `MS6_RAPID_ZONE_MAX_MM` | 100 | mm | Corner zone in RAPID, collaborative and hybrid modes |
| `MS6_KRL_ADVANCE_MAX` | 3 | lines | `$ADVANCE` in KRL |
| `MS6_APO_CDIS_MAX_MM` | 100 | mm | Blending distance in KRL, collaborative and hybrid modes |
| `MS6_UR_BLEND_MAX_M` | 0.1 | m | Blend radius in URScript, collaborative and hybrid modes |
| `MS6_UR_STOP_DECEL_MIN` | 0.5 | m/s² or rad/s² | Lowest deceleration of `stopl` and `stopj` |
| `MS7_MUTE_WAIT_MAX_S` | 30 | s | Waiting time while muting is on |

The TCP speed limits of 250 mm/s (collaborative), 300 mm/s (hybrid) and 500 mm/s (fenced) in `robot_profiles.json` are also FACT's own. ISO 10218-1:2025 gives 250 mm/s for manual reduced speed (5.5.3.1) and leaves the monitored speed of automatic operation (5.5.3.2) to the risk assessment.

## What the rules do not see

- The program is only followed when `include_safety` is set. Without it a target that comes from another module or from a calculation is not reported.
- The arm is checked at the targets and the TCP on circles. The path of a joint motion between two targets, collisions of the arm with itself or with the cell, singularities and external axes are not checked.
- A call of a routine that is not in the program is taken as one that does not move the robot and does not change a target. Only code that is put together or loaded at run time (`%"Set"%`, `CallByVar`, `Load`, `CWRITE` with `RUN`) is reported.
- A loop with an unknown number of rounds is followed with the values that no round changes. A target that changes in such a loop is reported as not known, also when it would stay inside the limits.
- Joint values are judged against the joint ranges in `robot_kinematics.json`. Joint speeds, negative speeds and the configuration data of a target are not judged beyond what A1 and SM-5 say.
- In RAPID the name of the input has to speak of a stop. KRL and URScript number their inputs, so a look at any input counts there. The rule cannot tell whether the cell has wired the input, and a stop input in the program does not replace the emergency stop circuit of the robot.
- An output counts as an arc or a laser when its name, its comment or the Task IR says so. An output such as `do5` without a comment is not recognised in a program that is checked without its task. In KRL, a name with an arc or laser word that the program sets to `TRUE` without declaring it counts as an output.
- MS-5 finds loops with a fixed condition. A jump back with `GOTO` or a loop that waits for a variable is not reported.
- The URScript rules SM-1–SM-7 are frozen for the preregistered study and do not know `movep`, `servoc`, `servol` and the `optimove` words. `include_safety` adds these motions, the arc check, speeds that cannot be read, and the speed limit of the operating mode as A1. The URScript SM-5 limit itself does not follow the operating mode, and SM-1 asks for `v=` and `a=` behind a target that is a call, because it reads up to the first closing bracket.
- The URScript templates of the translator do not pass SM-4, SM-5 and SM-6. They were written for the study, which froze these rules, and they stay as they are.
- The change between collaborative and other operation (ISO 10218-2:2025 5.14.3) cannot be judged from a program.
- A procedure specification also covers joint preparation, filler, preheating and positions. A program does not state them, so WP-1–WP-3 do not judge them.
