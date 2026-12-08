"""
Fetch the RL-DATA-01 pilot fixture: metadata and language annotations only (no video,
no poses) for a fixed, reproducible sample of Apache-2.0 EgoVerse episodes.

Read-only. Uses EgoVerse's documented public access path: run their
`egomimic/utils/aws/setup_secret.sh` once (it writes ~/.egoverse_env with SECRETS_ARN and
the public R2 keys), with the read-only AWS keys from their README in the default boto3
credential chain. No credential is stored in this repository.

Not a RoboLang dependency: needs `boto3`, `psycopg[binary]`, `zstandard`.

    python research/egoverse/adapter/fetch_abc.py --per-task 20 \
        --out research/egoverse/fixtures/abc_pilot.json
"""
from __future__ import annotations

import argparse
import json
import os
import re
from pathlib import Path

PILOT_TASKS = (
    "Sort LEGOs into containers by color",
    "sort the stationery into containers",
    "Put credit cards into the card holder",
)
LICENSE = "apache-2.0"


def load_env(path: Path = Path.home() / ".egoverse_env") -> None:
    if not path.exists():
        return
    for line in path.read_text(encoding="utf-8").splitlines():
        if "=" in line and not line.startswith("#"):
            key, value = line.split("=", 1)
            os.environ.setdefault(key.strip(), value.strip().strip("'\""))


def connect_db():
    import boto3
    import psycopg

    cfg = json.loads(boto3.client("secretsmanager", region_name=os.environ.get("AWS_DEFAULT_REGION", "us-east-2"))
                     .get_secret_value(SecretId=os.environ["SECRETS_ARN"])["SecretString"])
    conn = psycopg.connect(host=cfg["host"], port=cfg.get("port", 5432), dbname=cfg.get("dbname", "appdb"),
                           user=cfg.get("username") or cfg.get("user"), password=cfg["password"],
                           sslmode="require", connect_timeout=20)
    conn.read_only = True
    return conn


def r2_client():
    import boto3

    return boto3.client("s3", endpoint_url=os.environ["R2_ENDPOINT_URL"], region_name="auto",
                        aws_access_key_id=os.environ["R2_ACCESS_KEY_ID"],
                        aws_secret_access_key=os.environ["R2_SECRET_ACCESS_KEY"])


def read_annotations(s3, zarr_path: str) -> tuple[list[dict], dict]:
    """Return (annotation_v1 spans, root attributes) for one episode Zarr store."""
    import zstandard

    bucket, key = zarr_path.removeprefix("s3://").split("/", 1)
    root = json.loads(s3.get_object(Bucket=bucket, Key=f"{key}/zarr.json")["Body"].read())
    attrs = root.get("attributes", root)
    meta = json.loads(s3.get_object(Bucket=bucket, Key=f"{key}/annotations/zarr.json")["Body"].read())
    if not meta["shape"][0]:
        return [], attrs
    raw = s3.get_object(Bucket=bucket, Key=f"{key}/annotations/c/0")["Body"].read()
    data = zstandard.ZstdDecompressor().decompressobj().decompress(raw)
    spans = [json.loads(m) for m in re.findall(rb"\{[^{}]*\}", data)]
    if len(spans) != meta["shape"][0]:
        raise ValueError(f"{zarr_path}: decoded {len(spans)} spans, expected {meta['shape'][0]}")
    return spans, attrs


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--per-task", type=int, default=20)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    load_env()
    conn, s3 = connect_db(), r2_client()
    episodes = []
    for task in PILOT_TASKS:
        # Deterministic sample: lowest md5(episode_hash), annotated episodes only (checked below).
        rows = conn.execute(
            """select episode_hash, lab, license, task, task_description, num_frames, zarr_processed_path
               from app.episodes where not is_deleted and license = %s and task = %s
               and zarr_processed_path like 's3://%%' order by md5(episode_hash)""",
            (LICENSE, task)).fetchall()
        taken = 0
        for h, lab, lic, t, desc, frames, path in rows:
            spans, attrs = read_annotations(s3, path)
            if not spans:
                continue
            src = attrs.get("abc_fk", {})
            episodes.append({
                "episode_hash": h, "lab": lab, "license": lic, "task": t, "task_description": desc,
                "embodiment": attrs.get("embodiment"), "num_frames": frames, "fps": attrs.get("fps"),
                "source": {"repo": src.get("source_repo"), "revision": src.get("source_revision"),
                           "episode_path": src.get("source_episode_path")},
                "annotations": spans,
            })
            taken += 1
            if taken == args.per_task:
                break
        print(f"{task!r}: {taken} episodes")
    args.out.write_text(json.dumps({
        "source": "EgoVerse (https://egoverse.ai), app.episodes + per-episode annotation_v1 arrays",
        "license": "Apache-2.0 (per-episode `license` field); original data: XDOF/ABC-130k",
        "sample": f"per task: first {args.per_task} annotated episodes by md5(episode_hash)",
        "episodes": episodes,
    }, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
