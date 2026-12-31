# CHEST-01: Chestnut Aero UMI → RoboLang feasibility audit

Experimental research supporting H4 evidence verification. This directory follows the
[research/egoverse](../egoverse/README.md) isolation pattern: it is not part of the `robolang`
package and changes no grammar, Task IR, runtime, backend, or benchmark set.

## Contents

- [`reports/2026-12-31-chest01-capability-report.md`](reports/2026-12-31-chest01-capability-report.md) —
  CHEST-01 dataset feasibility audit, stream/clock/calibration inventory, independent physical
  observation findings, separate annotation discrepancy analysis, A–F evidence capability matrix,
  and GO / CONDITIONAL GO / NO-GO recommendations.
- [`reports/2026-12-31-chest01-gap-ledger.md`](reports/2026-12-31-chest01-gap-ledger.md) —
  structured gap ledger by owner (`data`, `instrumentation`, `extraction`, `verification`,
  `language`), following the EgoVerse precedent.
- [`audit_mcap.py`](audit_mcap.py) — standalone, annotation-blind MCAP inventory and clock/sensor
  audit script.

## Reproducing the audit

The raw recording (`open_box.mcap`) and any extracted video frames stay **outside** this
repository because Chestnut's recording license terms are currently unspecified in the sample
folder. Run `audit_mcap.py` in an isolated virtual environment (optional dependencies `mcap`,
`mcap-protobuf-support`, `numpy`, `pillow` are not added to RoboLang's dependencies):

```bash
python research/chestnut/audit_mcap.py --mcap /path/to/open_box.mcap --out /tmp/chestnut_audit.json
```

## Licensing note

- `Chestnut-Robotics/aero-umi-data-sdk` code is Apache-2.0.
- `aero-umi-data-sdk/assets/` (URDFs/meshes) are PolyForm Internal Use License 1.0.0 (no
  redistribution).
- Sample `.mcap` recordings in the public Google Drive folder have no accompanying README or
  LICENSE file as of 2026-12-31. No raw recordings, extracted images, or verbatim third-party
  payloads are committed here.
