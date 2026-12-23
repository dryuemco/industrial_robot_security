# enfield_robots_abb_gofa

ABB GoFa CRB 15000-5/0.95 (OmniCore / RobotWare 7.12) & ABB IRB RAPID robot adapter for FACT.

- **ISO 10218-1:2025 Robot Class (Clause 5.1.17 Table 1):** Class II (`M = 28 kg`, `max TCP = 2200 mm/s`, requires PL d Cat 3 / SIL 2)
- **Safety capabilities:** SafeMove + PFL / SSM collaborative operation (Clauses 5.5.3, 5.7.4, 5.10.3, 5.10.4)
- **Kinematic & ISO limits:** `config/kinematic_limits.yaml`
- **Translator:** `enfield_translators.rapid_translator.IRToRAPIDTranslator`
- **Static analysis:** `enfield_watchdog_static.rules.rapid_rules` (A1-A8 + SM-1-SM-7)

## Check on a virtual controller

`scripts/check_on_virtual_controller.ps1` loads every generated module on a RobotWare 7
virtual controller, runs the RAPID program check and then the program itself. It needs
Windows, RobotStudio and a CRB 15000-5/0.95 virtual controller; their paths and the
controller name are in `config/virtual_controller.json`.

```powershell
$tool = "enfield_robots_abb_gofa\scripts\check_on_virtual_controller.ps1"
powershell -ExecutionPolicy Bypass -File $tool -Start              # start the controller, run all 15
powershell -ExecutionPolicy Bypass -File $tool -CheckOnly          # controller already running, no motion
powershell -ExecutionPolicy Bypass -File $tool -EStop -Filter T001*  # di_estop = 1, must stop before moving
```

The programs use `di_estop` and `do_0` to `do_4`. They are defined in
`config/fact_io_signals.cfg` without a device; the script loads that file when the signals
are missing. On a real robot they must be mapped to the cell I/O first.

Not covered: collisions, gripper and process equipment, and SafeMove. `di_estop` is read once
before the first motion; it does not replace the emergency stop circuit.

### TCP speed on the virtual controller

Speeds measured on the virtual controller are 0.8 % too high. With the controller clock
(`ClkRead`, `CPos` every 0.1 s) the ratio of measured to commanded TCP speed was 1.0080 for
linear and joint moves from 50 to 400 mm/s, and also for moves with a given time (`\T`). ABB
gives the sampling time as 4.032 ms on a real robot and about 4 ms on a virtual one
(3HAC073318); 4.032 / 4 = 1.008. Divide speeds measured on the virtual controller by 1.008.

T005 and T007 command exactly their limit (150 and 300 mm/s) and measured 151.3 and
302.4 mm/s, which is 150.1 and 300.0 mm/s after the correction. The other 13 programs stay
below their limit without it. The absence of the offset on a real GoFa is expected but not
measured.
