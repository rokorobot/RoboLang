# RL-DATA-01: EgoVerse → RoboLang pilot

Experimental research. This directory is not part of the `robolang` package and changes no grammar.

It turns EgoVerse language annotations (`annotation_v1` spans) into **candidate** RoboLang 2.8
tasks. Each statement carries its evidence. Each candidate is then checked with
`compile_source` and the symbolic simulator.

## Layout

| Path | What |
|---|---|
| `adapter/fetch_abc.py` | Read-only fetcher for the fixture (needs network, `boto3`, `psycopg`, `zstandard`; not a project dependency) |
| `fixtures/abc_pilot.json` | 60 Apache-2.0 episodes: 3 tasks × 20, metadata and annotations only |
| `extract.py` | Deterministic span → `.rob` + world extractor, with evidence classes |
| `run_pilot.py` | Compile, simulate, summarise and write `outputs/` |
| `outputs/rob/*.rob` | The 60 generated candidates |
| `outputs/gaps.md`, `outputs/gaps.json` | **What the candidates could not carry**, by owner (language, data, extractor, noise), with evidence links |
| `outputs/results.json` | Per-episode status, flags and evidence, plus a per-task summary |
| `reports/` | Findings |

## Run

```bash
PYTHONPATH=src python -m research.egoverse.run_pilot          # regenerate outputs/
PYTHONPATH=src python -m research.egoverse.run_pilot --check  # exit 1 if outputs are stale
python -m pytest -q tests/test_egoverse_pilot.py
```

Everything except the fetcher runs offline and is deterministic. No model is called.

## Evidence classes

- `observed`: stated by the span
- `inferred`: added by the extractor, with its rule recorded
- `specified`: an engineering requirement (`robot_ready`)
- `excluded`: a span that is not a task step ("mistake", the arm reset)
- `unsupported`: a span that cannot be expressed

No span is dropped silently.

## Data licence

The fixture contains data from EgoVerse episodes whose `license` field is `apache-2.0`. The
original source is XDOF/ABC-130k: the repository, revision and episode path are stored per
episode in the fixture. The fixture holds annotation text and metadata only.
