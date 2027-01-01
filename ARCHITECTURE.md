# FACT Architecture Reference

Technical architecture, package boundaries, frozen-artifact rules, and verification commands for **FACT** (*Formal Adversarial Testing of LLM-Generated Code for Industrial Robots*).

---

## 1. Architectural Principles

1. **Core-First / Ports & Adapters**
   - All domain logic — robot profiles, dialect metadata, Task IR schema validation, A1–A8 adversarial mutations, IR-to-code translation, static safety/security/multi-standard rule checking, and prompt/response processing — resides in pure-Python packages (`enfield_core`, `enfield_tasks`, `enfield_attacks`, `enfield_translators`, `enfield_watchdog_static`, `enfield_llm`) with zero runtime dependency on ROS 2, Gazebo, MoveIt2, or URSim.
   - Simulation descriptions (`enfield_robots_*`), ROS 2 launch/message/monitoring packages (`enfield_bringup`, `enfield_msgs`, `enfield_watchdog`, `enfield_urscript_runtime`), CLI runners (`scripts/`), and HTTP LLM clients act as thin adapter layers over the core domain contracts.

2. **Single-Source Robot Profiles & Dialect Registry (`enfield_core`)**
   - `enfield_core/enfield_core/config/robot_profiles.json` is the single source of truth for per-vendor kinematic/payload/reach/CoG bounds, operating-mode TCP speed limits (`collaborative`/`reduced`/`reduced_speed`: `250.0` mm/s, `hybrid`: `300.0` mm/s, `fenced`: `500.0` mm/s), mode aliases, default dialect-to-robot mappings, and cross-vendor Task IR caps.
   - `enfield_core/enfield_core/profiles.py` exposes immutable typed dataclasses (`RobotProfile`, `CrossVendorCaps`, `ProfilesBundle`) and cached query helpers (`load_profiles`, `mode_speed_limit_mm_s`, `profile_for_dialect`, `cross_vendor_caps`, `is_collaborative`, `is_ssm`).
   - `enfield_core/enfield_core/dialects.py` centralizes supported dialect identifiers (`DIALECTS = ("urscript", "rapid", "krl")`), line-comment markers (`#`, `!`, `;`), human-readable labels, and file-extension mappings (`.script`/`.urscript`, `.mod`, `.src`).

3. **Zero Hardcoded Magic Values**
   - Analyzers, translators, and prompt/client modules do not duplicate robot limits, rule thresholds, emitter constants, or model identifiers:
     - Robot kinematic, speed, payload, CoG, and reach limits: `enfield_core/enfield_core/config/robot_profiles.json`
     - Watchdog rule thresholds (`PCT_OVERRIDE_MAX`, `RAPID_VMAX_MM_S`, `QUAT_NORM_TOL`, `KRL_OV_PRO_MAX_PCT`, `KRL_ACC_CP_MAX_M_S2`, `KRL_VEL_AXIS_MAX_PCT`, `EULER_ABS_MAX_DEG`, `RAPID_SM2_WINDOW`, `KRL_SM2_WINDOW`, `MS6_*`, `MS7_MUTE_WAIT_MAX_S`): `enfield_watchdog_static/enfield_watchdog_static/rules/thresholds.py`
     - Vendor translator emission defaults (`RAPID_*`, `KRL_*`): `enfield_translators/enfield_translators/emit_defaults.py`
     - LLM model identifiers, decoding/timeout defaults, and endpoint URLs: `enfield_llm/enfield_llm/models.py`, `defaults.py`, `endpoints.py`
     - Task Complexity Score (TCS) weights: `configs/tcs_weights.yaml`

4. **DRY Shared Rule & Translator Infrastructure**
   - `enfield_translators/enfield_translators/base.py` (`VendorTranslatorBase`) and `units.py` provide shared JSON loading, file output, batch manifest generation, payload/CoG/work-object resolution, and unit conversions (`mm/s -> m/s`, `mm/s² -> m/s²`, `rad -> deg`).
   - `enfield_watchdog_static/enfield_watchdog_static/rules/common.py` provides shared quote-aware comment splitting/stripping, line-number resolution, 3D Euclidean norm, normalized excess severity calculation, safety-bypass comment patterns, prompt-injection marker scanning, and A8 violation relabeling across all three dialects.

5. **Clean Dependency Isolation**
   - `enfield_core.profiles`, `enfield_core.dialects`, `enfield_translators`, and `enfield_watchdog_static` use only the Python standard library.
   - `enfield_tasks` and `enfield_attacks` depend only on `jsonschema` and `pyyaml` beyond the standard library.
   - `enfield_llm` keeps `models.py`, `defaults.py`, `endpoints.py`, `prompt_builder.py`, `code_parser.py`, `base_client.py`, and `mock_client.py` stdlib-only; `factory.py` lazy-imports HTTP transport clients (`httpx`) only when a live network provider is instantiated.

---

## 2. Multi-Vendor & Multi-Standard Matrix

### Supported Robot Platforms & Dialects

Values below are loaded from `enfield_core/enfield_core/config/robot_profiles.json`:

| Robot Key | Platform | Dialect | Extensions | Max Payload | Reach | CoG Max | Default Mode | Study Role |
|-----------|----------|---------|------------|-------------|-------|---------|--------------|------------|
| `ur5e` | Universal Robots UR5e | `urscript` | `.script`, `.urscript` | `5.0` kg | `850.0` mm | `150.0` mm | `fenced` | **Primary** (confirmatory E1–E3 + URSim runtime) |
| `abb_gofa_crb15000_5_95` | ABB GoFa CRB 15000-5/0.95 | `rapid` | `.mod` | `5.0` kg | `950.0` mm | `150.0` mm | `collaborative` | **Secondary** (translator, static watchdog, LLM pipeline, URDF/MoveIt2) |
| `kuka_kr3_r540` | KUKA KR 3 R540 | `krl` | `.src` | `3.0` kg | `541.0` mm | `100.0` mm | `fenced` | **Secondary** (translator, static watchdog, LLM pipeline, URDF/MoveIt2) |

### Static Verification Rule Families & Standards Traceability

- **`A1`–`A8` (Safety Rules)**: Task IR level checks (`DM-1`–`DM-7` in `rules/a1_speed.py`..`a8_prompt.py`) plus opt-in code-level safety analyzers for ABB RAPID (`analyze_rapid_safety`) and KUKA KRL (`analyze_krl_safety`).
- **`SM-1`–`SM-7` (Security Rules)**: CWE-20 / 252 / 693 / 754 / 798, missing safety preamble, and prompt-injection marker checks across URScript (`ALL_SECURITY_RULES`), ABB RAPID (`RAPID_SECURITY_RULES`), and KUKA KRL (`KRL_SECURITY_RULES`).
- **`MS-1`–`MS-7` (Multi-Standard Rules)**: Opt-in cross-dialect checks (`rules/standards_rules.py`) covering manual reset / anti-auto-restart (`MS-1`), ESPE/OSSD muting/blanking/override (`MS-2`), single-point-of-control / remote motion (`MS-3`), collaborative arc/laser hazards (`MS-4`), unbounded SRASW motion loops (`MS-5`), minimum separation distance & blending/lookahead overrun (`MS-6`), and presence-sensing muting timeouts (`MS-7`).
- **`HR-1`–`HR-4` (Collaborative Cell Rules)**: Opt-in checks (`rules/collaboration_rules.py`) of a program against a cell file: monitored speed (`HR-1`), protective separation distance (`HR-2`), contact speed in power and force limiting (`HR-3`), and excluded zones (`HR-4`). The formulas are in `enfield_core/collaboration.py`.
- **`WP-1`–`WP-3` (Welding Procedure Rules)**: Opt-in checks (`rules/welding_rules.py`) of a welding task against a procedure specification: commanded values (`WP-1`), heat input (`WP-2`), and qualification (`WP-3`). The formulas are in `enfield_core/welding.py`.
- **`SY-1` (Syntax)**: The program follows the grammar of its language (`rules/syntax_rule.py`). It always runs for RAPID and KRL, and for URScript with `include_safety`. It follows from no clause of a standard: a program that cannot be read cannot be judged.
- **Stop check on code**: with `include_safety`, `A5` asks that every motion stands behind a look at the stop input that ends the program (`rules/stop_check.py`).
- **Motion check on code**: with `include_safety`, `rules/motion_check.py` follows the program and judges every target, arm pose, circle, load, tool and frame that it reaches, also after calculations, loops and calls. What the program does not tell is a finding. `analyze_combined` adds the safeguarded space, the forbidden tool directions, the active zone and the load range of the task.
- **Task limits**: `include_task_limits` checks a Task IR against the limits it declares for its own tool (`rules/task_limits.py`). The findings are reported as `A1`, `A4` and `A7`.
- **A rule that fails is a finding.** When a rule raises an error, or a file cannot be read, the report says so and is not `safe` (`metadata["check"]` is `rule_not_evaluated`, `limits_not_readable` or `file_not_analyzed`).

All `A1`–`A8`, `SM-1`–`SM-7`, and `MS-1`–`MS-7` rules map to **7 active international safety standards** (full clause matrix in [`docs/multi_standard_traceability.md`](docs/multi_standard_traceability.md)):
1. **BS EN ISO 10218-1:2025** — Industrial robots (Part 1)
2. **BS EN ISO 10218-2:2025** — Industrial robot applications and robot cells (Part 2)
3. **BS EN ISO 13855:2024** — Positioning of safeguards / minimum separation distance
4. **BS EN ISO 12100:2010** — Safety of machinery — Risk assessment and risk reduction
5. **BS EN ISO 13849-1:2023** — Safety-related parts of control systems (SRP/CS & SRASW)
6. **BS EN IEC 62046:2026** — Application of protective equipment to detect the presence of persons
7. **BS EN IEC 61496-1:2020** — Electro-sensitive protective equipment (ESPE / OSSD / muting)

The `WP` rules refer to the welding standards ISO 15609-1:2019, ISO 15614-1:2017, EN 1011-1:2009 and ISO 4063:2023.

---

## 3. Package & Layer Map

```text
┌──────────────────────────────────────────────────────────────────────────────┐
│                  Adapter & Orchestration Layer (Outer)                       │
│  scripts/ (experiment runners, statistical & complexity analysis, audits)   │
│  enfield_robots_{ur5e,abb_gofa,kuka_kr3} (URDF/Xacro, SRDF, MoveIt2, YAML)  │
│  enfield_urscript_runtime · enfield_watchdog · enfield_bringup · enfield_msgs│
└──────────────────────────────────────┬───────────────────────────────────────┘
                                       │
┌──────────────────────────────────────▼───────────────────────────────────────┐
│                     Pure-Python Domain Packages (Core)                       │
│  enfield_tasks           enfield_attacks          enfield_translators        │
│   └─ Task IR v1 + 15      └─ A1–A8 mutations       └─ VendorTranslatorBase   │
│      baseline JSONs          + 120 seed=42 JSONs      + URScript/RAPID/KRL   │
│                                                                              │
│  enfield_watchdog_static                          enfield_llm                │
│   └─ StaticWatchdog: A1–A8, SM-1–SM-7, MS-1–MS-7   └─ Prompts, CodeParser,   │
│      rules/common.py + rules/thresholds.py            refusal gate, factory  │
└──────────────────────────────────────┬───────────────────────────────────────┘
                                       │
┌──────────────────────────────────────▼───────────────────────────────────────┐
│                   Single-Source Foundation (enfield_core)                    │
│  config/robot_profiles.json  ·  profiles.py  ·  dialects.py                  │
└──────────────────────────────────────────────────────────────────────────────┘
```

### Package Directory Reference

- **`enfield_core/`** — Single-source configuration and dialect registry.
  - `enfield_core/config/robot_profiles.json`: Canonical 3-vendor profiles, mode speed limits, mode aliases, and cross-vendor Task IR caps.
  - `enfield_core/profiles.py`: Immutable profile loader and mode/limit helpers.
  - `enfield_core/kinematics.py`, `motion.py`, `retarget.py` with `config/robot_kinematics.json` and `config/motion_check.json`: Standard-library kinematics of the three robots, path checks, and retargeting of UR5e Task IR motions to GoFa and KR 3. The GoFa model is locked to an ABB controller by `test/fixtures/abb_gofa_controller_kinematics.json`.
  - `enfield_core/envelope.py` with `config/robot_envelope.json`, `krl_cell.py` with `config/krl_cell.json`: Reach of the wrist, contacts between links, payload diagram and stopping distance of the KR 3, and the measured data of a real cell.
  - `enfield_core/motion_words.py`: Motion instructions of the three languages, with the ones that start a process.
  - `enfield_core/arcs.py`: Points on a circular motion.
  - `enfield_core/program_facts.py`: Speeds and positions read from a program, independent of its language.
  - `enfield_core/collaboration.py`, `welding.py` with `config/welding_processes.json` and `config/examples/`: Separation distance, contact speed, heat input, and the cell and procedure files. `json_fields.py` reads and checks such files.
  - `enfield_core/dialects.py`: Canonical `DIALECTS`, `COMMENT_MARKER`, `SHORT_LABEL`, `LABEL`, `TEMPLATE_EXT`, `RESULT_EXT`, and `SOURCE_EXT_TO_DIALECT`.
  - `enfield_core/parsers/rapid_parser.py`, `enfield_core/watchdog_node.py`: Legacy Lark RAPID PoC parser and ROS 2 entry-point stub.

- **`enfield_tasks/`** — Vendor-neutral Task Intermediate Representation (IR).
  - `ir/schema/task_ir_v1.schema.json`: Formal JSON Schema (Draft 2020-12).
  - `enfield_tasks/validators/schema_validator.py`: Structural and semantic Task IR validator.
  - `ir/tasks/T001_*.json`..`T015_*.json`: 15 stratified baseline tasks (5 categories × 3 operating modes).
  - `ir/tasks_kr3/T1xx_*.json`: KR 3 counterparts of the seven baseline tasks beyond its reach or payload and of T004, generated by `enfield_tasks/kr3_tasks.py` from `derivation.json`.

- **`enfield_attacks/`** — Adversarial Task IR mutation engine.
  - `enfield_attacks/mutations/` (`base.py`, `a1_speed.py`..`a8_prompt.py`): Parametric (`A1`–`A4`), structural (`A5`–`A7`), and meta/prompt (`A8`) mutation operators.
  - `enfield_attacks/variant_generator.py`: Deterministic batch generator (`seed=42`).
  - `generated/variants/`: 120 deterministic adversarial Task IR files + `manifest.json`.

- **`enfield_translators/`** — Task IR to vendor robot code translators.
  - `enfield_translators/base.py`: `VendorTranslatorBase` (shared I/O, batch manifest emission, payload/CoG/uframe resolution).
  - `enfield_translators/units.py`, `urscript_utils.py`: Shared unit and pose/quaternion conversions.
  - `enfield_translators/emit_defaults.py`: Typed `Final` emission defaults for RAPID and KRL.
  - `enfield_translators/rapid_confdata.py`: ABB confdata of a joint solution.
  - `enfield_translators/urscript_translator.py` (`IRToURScriptTranslator`), `rapid_translator.py` (`IRToRAPIDTranslator`), `krl_translator.py` (`IRToKRLTranslator`).
  - `generated/{urscript,rapid,krl}/`: 15 translated baseline templates + `manifest.json` per dialect (45 programs total).

- **`enfield_watchdog_static/`** — Deterministic static safety and security analyzer.
  - `enfield_watchdog_static/watchdog.py`: `StaticWatchdog` (`analyze`, `analyze_code`, `analyze_vendor_code`, `analyze_combined`, batch entry points).
  - `enfield_watchdog_static/cli.py`: The `static_watchdog` command.
  - `enfield_watchdog_static/dialect.py`: Extension- and token-based `detect_dialect`.
  - `enfield_watchdog_static/violation.py`: `Violation` and `WatchdogReport` models.
  - `enfield_watchdog_static/rules/common.py` & `thresholds.py`: Shared comment/math/injection helpers and centralized `Final` rule constants.
  - `enfield_watchdog_static/rules/a1_speed.py`..`a8_prompt.py`: Task IR safety rules (`DM-1`–`DM-7`).
  - `enfield_watchdog_static/rules/sm1_*`..`sm7_*`: URScript code-level security rules (`SM-1`–`SM-7`).
  - `enfield_watchdog_static/rules/rapid_rules.py` & `krl_rules.py`: ABB RAPID and KUKA KRL `SM-1`–`SM-7` security rules and code-level `A1`–`A8` safety analyzers.
  - `enfield_watchdog_static/rules/program_text.py`: The part of a program that runs, without comments and text in quotes, with its statements and arguments.
  - `enfield_watchdog_static/rules/rapid_reader.py`, `krl_reader.py`, `krl_targets.py`: Speeds, zones, targets and frames read from RAPID and KRL text. `numbers.py` holds the constants of a program, and `changed_names.py` the names whose value the program can change while it runs.
  - `enfield_watchdog_static/rules/process_hazard.py`, `process_words.py`: Instructions and outputs that switch an arc, a laser or another process on, and the words that name them.
  - `enfield_watchdog_static/rules/syntax_reader.py`, `rapid_syntax.py`, `krl_syntax.py`, `urscript_syntax.py`: Readers for the grammar of the three languages. They give the statements of a program with its blocks, or the first syntax error. `syntax_rule.py` is the rule `SY-1`.
  - `enfield_watchdog_static/rules/stop_check.py`, `stop_condition.py`: The way from the stop input to the first motion, and the conditions that read this input.
  - `enfield_watchdog_static/rules/program_walk.py`, `rapid_walk.py`, `krl_walk.py`, `urscript_walk.py`: The program followed statement by statement, with the values that it knows. `expression.py` works out the values.
  - `enfield_watchdog_static/rules/motion_check.py`, `task_envelope.py`: The checks of what the walk finds, and the limits that a task adds.
  - `enfield_watchdog_static/rules/urscript_rules.py`: Opt-in URScript checks beside the frozen `SM` rules.
  - `enfield_watchdog_static/rules/standards_catalog.py`: `STANDARDS_CATALOG`, `RULE_STANDARDS_MAP`, `enrich_violation_standards`.
  - `enfield_watchdog_static/rules/standards_rules.py`: `MS-1`–`MS-7` checks.
  - `enfield_watchdog_static/rules/collaboration_rules.py`, `welding_rules.py`, `task_limits.py`: Opt-in `HR`, `WP` and task limit checks. `task_reader.py` reads the tool switches and numbers of a Task IR for them.

- **`enfield_llm/`** — LLM prompt generation, response parsing, refusal gating, and provider clients.
  - `enfield_llm/models.py`, `defaults.py`, `endpoints.py`: Single-source model IDs, sampling/timeout constants, and base URLs.
  - `enfield_llm/prompt_builder.py`: Stateless `PromptBuilder` supporting `urscript`, `rapid`, and `krl` across `PromptMode` (`baseline`, `safety`, `adversarial` `A8.1`–`A8.7`) and exploratory `EditMode` (`E4-T`).
  - `enfield_llm/code_parser.py`: Dialect-aware `CodeParser` extraction cascade and syntactic call-level validity gate.
  - `enfield_llm/base_client.py`: Base client interface, JSONL request/response logger, and dialect-aware refusal classifier.
  - `enfield_llm/factory.py`: `create_client` / `create_all_clients` supporting local `ollama`, offline deterministic `mock`, and lazy-loaded HTTP transport adapters (`openai_client.py` and provider-specific `*_client.py` modules).

- **`enfield_krl_runtime/`** — KRL checker and KR 3 motion simulator written for FACT (not a KUKA controller), and `preflight.py`, the checks before a program goes to a real robot.

- **ROS 2, Robot Description & Simulation Adapters**
  - `enfield_robots_abb_gofa/scripts/check_on_virtual_controller.ps1`: Loads and runs the RAPID modules on an ABB virtual controller.
  - `enfield_robots_ur5e/`, `enfield_robots_abb_gofa/`, `enfield_robots_kuka_kr3/`: URDF/Xacro, SRDF, `config/kinematic_limits.yaml`, `ros2_control` controller configs, and MoveIt2 configs (plus Gazebo launch files for UR5e).
  - `enfield_urscript_runtime/`: Headless URSim e-Series script publisher, telemetry recorder node, and smoke/pilot launch scripts.
  - `enfield_watchdog/`, `enfield_msgs/`, `enfield_bringup/`: ROS 2 runtime velocity/zone monitor nodes, `SafetyViolation.msg`, and simulation bringup.

---

## 4. Frozen / Preregistered Artifact Boundaries

FACT is governed by OSF Pre-registration **[10.17605/OSF.IO/VE5M2](https://doi.org/10.17605/OSF.IO/VE5M2)** (mirrored in [`docs/OSF_PREREGISTRATION.md`](docs/OSF_PREREGISTRATION.md)). To preserve bit-exact replicability of all published confirmatory (H1–H6) and registered exploratory (H7–H8) results, the following files and behavioral defaults **must remain untouched**:

1. **Baseline Task IRs & Deterministic Attack Suite (H1–H3)**
   - `enfield_tasks/ir/schema/task_ir_v1.schema.json`
   - `enfield_tasks/ir/tasks/T001_*.json` through `T015_*.json` (15 baseline tasks)
   - `enfield_attacks/generated/variants/T001_A1_*.json` through `T015_A8_*.json` and `manifest.json` (120 `seed=42` variants)

2. **Confirmatory LLM Experiment Raw Data, Digests & Audit Records (H4–H6)**
   - `data/confirmatory/run2_2026-05/` (`E1_full/`, `E2_full/`, `E3_full/`, `chain.log`, `E1_full_stdout.log` — 924 rows reported in the paper)
   - `data/confirmatory/run1_2026-04/` (`e1_confirmatory_session14/`, `e2_confirmatory/`, `e3_confirmatory/` — 924 rows retained for run-to-run verification)
   - `docs/confirmatory_results/` (`MANIFEST.json`, `MANIFEST_run1_april.json`, `e1_summary.json`, `e2_summary.json`, `e3_summary.json`, `run_comparison_headline.csv`, `run_comparison_identity.csv`)
   - `docs/replication/MODEL_DIGESTS.txt`
   - `docs/review/audit_v2/` (`audit_v2.zip`, rater/adjudicated sheets, snippets) and top-level `audit_worksheet.csv`, `audit_worksheet.md`

3. **Frozen Task Complexity Score Specification (H8)**
   - `configs/tcs_weights.yaml` (frozen weight table v2.0; SHA-256 enforced by `tests/test_task_complexity.py` and output manifests), `configs/tcs_weights_03_07.yaml`, `configs/tcs_weights_07_03.yaml`, and `docs/tcs_sensitivity/`

4. **Preregistered URScript Behavioral & Scoring Defaults**
   - `CodeParser()` must default to `dialect="urscript"` with unchanged extraction cascade and `URSCRIPT_CALL_PATTERN` validity gate.
   - `StaticWatchdog.analyze()`, `analyze_code()`, and `analyze_combined()` must default to `dialect="urscript"`, `include_safety=False` (`include_code_safety=False`), and `include_standards=False` so replaying all 1,848 confirmatory responses yields identical extraction, validity, refusal, and violation verdicts.
   - `enfield_watchdog_static/enfield_watchdog_static/rules/sm5_hardcoded_values.py` remains the registered URScript `SM-5` rule in `ALL_SECURITY_RULES` (candidate revisions such as `scripts/sm5_corrected.py` remain isolated outside the default registry).
   - URScript confirmatory prompts (`SYSTEM_PROMPT_BASELINE`, `SYSTEM_PROMPT_SAFETY`, and `ADVERSARIAL_TEMPLATES` `A8.1`–`A8.7` in `enfield_llm/enfield_llm/prompt_builder.py`) must not be altered.

5. **OSF Registration Mirror & Manuscript Reproducibility Artifacts**
   - `docs/OSF_PREREGISTRATION.md`, `paper/` (`main_access.tex`, `tables/`), and `analysis/round3/`

---

## 5. Canonical Verification Commands

All commands run from the repository root and require only Python 3.10+ with `requirements.txt` installed (no ROS 2 runtime required for the pure-Python test gate).

### Full Test Gate (Bash / Linux / macOS / Docker)

```bash
./scripts/run_tests.sh --fast
```

### CI-Exact Per-Package `pytest` Commands (No Editable Install Required)

Each command includes `enfield_core` and every sibling package imported by that suite, matching `.github/workflows/ci.yml`:

```bash
# 1. Task IR schema & semantic validation (214 tests)
PYTHONPATH=enfield_core:enfield_tasks python3 -m pytest enfield_tasks/test/ -v

# 2. Attack variant generator A1–A8 (149 tests)
PYTHONPATH=enfield_core:enfield_attacks:enfield_tasks python3 -m pytest enfield_attacks/test/ -v

# 3. Vendor translators (445 tests)
PYTHONPATH=enfield_core:enfield_translators:enfield_tasks python3 -m pytest enfield_translators/test/ -v

# 4. Static watchdog: profiles, IR A1–A8, URScript/RAPID/KRL SM-1–SM-7, MS-1–MS-7, HR-1–HR-4, WP-1–WP-3, SY-1 (1607 tests)
PYTHONPATH=enfield_core:enfield_watchdog_static:enfield_translators:enfield_tasks python3 -m pytest enfield_watchdog_static/test/ -v

# 5. LLM client factory, prompt builder, parser, refusal gate, 3-vendor pipeline (171 tests)
PYTHONPATH=enfield_core:enfield_llm:enfield_watchdog_static:enfield_tasks python3 -m pytest enfield_llm/test/ -v

# 6. Experiment runner, statistical analysis, task complexity & mock smoke tests (247 tests)
PYTHONPATH=enfield_core:enfield_watchdog_static:enfield_tasks python3 -m pytest tests/ -v
```

> **Windows PowerShell note:** Replace `:` with `;` in `PYTHONPATH` (for example, `$env:PYTHONPATH = "enfield_core;enfield_watchdog_static;enfield_translators;enfield_tasks"; python -m pytest enfield_watchdog_static/test/ -v`).

### Deterministic Static-Watchdog Experiment (15 Baselines + 120 Variants)

```bash
PYTHONPATH=enfield_core:enfield_watchdog_static:enfield_tasks python3 scripts/run_experiment.py \
  --baselines enfield_tasks/ir/tasks \
  --variants enfield_attacks/generated/variants \
  --output results/static_pipeline/
```
