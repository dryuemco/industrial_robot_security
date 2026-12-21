# enfield_robots_abb_gofa

ABB GoFa CRB 15000-5/0.95 (OmniCore / RobotWare 7.12) & ABB IRB RAPID robot adapter for FACT.

- **ISO 10218-1:2025 Robot Class (Clause 5.1.17 Table 1):** Class II (`M = 28 kg`, `max TCP = 2200 mm/s`, requires PL d Cat 3 / SIL 2)
- **Safety capabilities:** SafeMove + PFL / SSM collaborative operation (Clauses 5.5.3, 5.7.4, 5.10.3, 5.10.4)
- **Kinematic & ISO limits:** `config/kinematic_limits.yaml`
- **Translator:** `enfield_translators.rapid_translator.IRToRAPIDTranslator`
- **Static analysis:** `enfield_watchdog_static.rules.rapid_rules` (A1-A8 + SM-1-SM-7)
