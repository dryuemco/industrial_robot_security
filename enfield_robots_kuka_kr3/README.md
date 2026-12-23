# enfield_robots_kuka_kr3

KUKA KR 3 R540 (KR C4 compact) & KUKA KR KRL robot adapter for FACT.

- **ISO 10218-1:2025 Robot Class (Clause 5.1.17 Table 1):** Class II (`M = 26.5 kg`, `max TCP = 1600 mm/s`, requires PL d Cat 3 / SIL 2)
- **Safety capabilities:** High-speed fenced industrial robot; no built-in PFL (collaborative use requires external SSM safeguarding per ISO 10218-2:2025 Clause 5.14)
- **Kinematic & ISO limits:** `config/kinematic_limits.yaml`
- **Translator:** `enfield_translators.krl_translator.IRToKRLTranslator`. Joint waypoints out of reach (the UR5e home) become the KR 3 ready pose, marked `SUBSTITUTED`; `--joint-waypoints strict` reports them instead. Tasks beyond reach or payload stop before the first motion (see `generated/krl/manifest.json`)
- **Simulation:** `enfield_krl_runtime` (KRL checker and motion simulator, not a KUKA controller)
- **Real robot:** [`COMMISSIONING.md`](COMMISSIONING.md), with `enfield_krl_runtime.preflight` and the cell file `enfield_core/config/krl_cell.json`. Not tested on KUKA software or hardware yet
- **Static analysis:** `enfield_watchdog_static.rules.krl_rules` (A1-A8 + SM-1-SM-7)
