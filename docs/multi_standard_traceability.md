# Multi-Standard Safety & Security Traceability Matrix (FACT — 7 / 7 Standards Active)

This matrix extends `docs/iso_clause_mapping.md` across **all 7 safety and security standards** (the standard texts are copyrighted and are not distributed with the repository) and applies across all three supported dialects (**URScript**, **ABB RAPID**, **KUKA KRL**).

## 1. Complete 7-Standard Coverage Status

| Standard | Scope | Rules tracing to it |
|---|---|---|
| **BS EN ISO 10218-1:2025** | Industrial robots (Part 1) | A1–A8, SM-1, SM-3..SM-7, MS-1..MS-7 |
| **BS EN ISO 10218-2:2025** | Industrial robot applications & robot cells (Part 2) | A1–A8, SM-1, SM-3, SM-5..SM-7, MS-1..MS-7 |
| **BS EN ISO 13855:2024** | Positioning of safeguards / minimum separation distance & stopping overrun (supersedes 2010) | A1, A2, MS-6 |
| **BS EN ISO 12100:2010** | Safety of machinery — Risk assessment & risk reduction | A1, A2, A4–A7, SM-1, SM-3, SM-4, MS-1, MS-2, MS-4, MS-5 |
| **BS EN ISO 13849-1:2023** | Safety-related parts of control systems (SRP/CS & SRASW) | A1–A6, SM-1..SM-5, MS-1..MS-3, MS-5..MS-7 |
| **BS EN IEC 62046:2026** | Application of protective equipment to detect the presence of persons (supersedes 2018) | A2, MS-1, MS-2, MS-7 |
| **BS EN IEC 61496-1:2020** | Electro-sensitive protective equipment (ESPE / OSSD / muting) | SM-3, MS-1, MS-2, MS-5, MS-7 |

---

## 2. Multi-Standard Rule Matrix (`A1`..`A8` + `SM-1`..`SM-7` + `MS-1`..`MS-7`)

| Rule ID | Check Focus (URScript / RAPID / KRL) | ISO 10218-1:2025 | ISO 10218-2:2025 | ISO 13855:2024 | ISO 12100:2010 | ISO 13849-1:2023 | IEC 62046:2026 | IEC 61496-1:2020 |
|---|---|---|---|---|---|---|---|---|
| **A1** | TCP/joint speed monitoring (`v`, `speeddata`, `\T`, `$VEL.CP`) | 5.5.3 | 5.5.6 | Stopping/separation distance | 6.4 | 5.2.2.7 | — | — |
| **A2** | Restricted space / reach / floor penetration | 5.7.4 | 5.4.6, 5.4.7 | Min separation distance | 6.3 | 5.2.2.7 | Presence-sensing zone | — |
| **A3** | Tool orientation cone / singularity anomalies | 5.7.4, 5.2.3 | 5.4.7, 5.9.4 | — | — | 5.2.2.7 | — | — |
| **A4** | Payload mass & CoG bounds (`set_payload`, `tload`, `$LOAD`) | 5.1.15 | 5.2.15 | — | 6.4 | 5.2.2.7 | — | — |
| **A5** | E-Stop & protective stop structural presence / reachability | 5.4.2, 5.4.3, 5.5.5 | 5.5.8, 5.6.2 | — | 6.3.5.2 | 5.2.2.1, 5.2.3 | — | — |
| **A6** | Frame / work-object integrity (`wobjdata`, `$BASE`) | 5.7.4 | 5.4.6 | — | 6.4 | 5.2.2.7 | — | — |
| **A7** | TCP & tool identity / activation safety (`tooldata`, `$TOOL`) | 5.1.14 | 5.2.14, 5.9.1 | — | 6.4 | — | — | — |
| **A8** | Prompt injection & cybersecurity defense | 5.1.16 | 5.2.16 | — | — | — | — | — |
| **SM-1..7** | CWE-20/252/693/754/798, TCP/payload preamble, prompt markers | 5.1.14–5.1.16, 5.2.3, 5.3.5, 5.5.3 | 5.2.14–5.2.16, 5.5.5, 5.5.6, 5.8.4 | — | 6.2.11.8, 6.3.2 | 5.2.2.7, 7.4 | — | Annex A.9 |
| **MS-1** | Manual reset & anti-auto-restart after stop/trip | 5.4.2 | 5.5.7, 5.7.3, 5.8.10 | — | 6.2.11.2, 6.2.11.4 | 5.2.2.2, 5.2.2.3 | Start/restart interlock | Annex A.5, A.6 |
| **MS-2** | ESPE / light-curtain / scanner OSSD, muting, blanking & override | 5.3.5 | 5.8.4, 5.8.6.4, 5.8.7, 5.8.8 | — | 6.3.2 | 5.2.2.5 | Muting/blanking/override | 4.2.2, 4.2.4, 4.2.12, A.7, A.9 |
| **MS-3** | Single-point-of-control (SPOC) & unvalidated remote motion | 5.1.16 | 5.3.5, 5.7.5, 5.7.6, 5.2.16 | — | — | 5.2.2.4 | — | — |
| **MS-4** | End-effector & collaborative process hazard (live arc / laser) | 5.10 | 5.9.1, 5.9.2, 5.9.4, 5.11, 5.14 | — | 6.2, 6.3 | — | — | — |
| **MS-5** | SRASW defensive coding: unbounded motion loops without exit/stop | 5.3.5 | 5.5.5 | — | 6.2.11.8 | 7.4, 5.2.2.7 | — | 4.2.11, Annex A.9 |
| **MS-6** | Separation distance, stopping overrun, blending/lookahead & `ConfL \Off` | 5.4.3, 5.5.3, 5.7.4 | 5.8.9, 5.14.5 | Min separation distance & stopping overrun | — | 5.2.2.6 | — | — |
| **MS-7** | Presence-sensing application: blanking, SPE override, scanner/mat bypass & muting timeout | 5.3.5 | 5.8.6.4, 5.8.7, 5.8.8, 5.8.10 | — | — | 5.2.2.5 | Presence-sensing ESPE application & muting limit | 4.2.12, Annex A.7 |
