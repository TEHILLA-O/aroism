"""SQLite catalogue of simulation runs."""

from __future__ import annotations

import json
import sqlite3
from datetime import datetime, timezone
from pathlib import Path


class Catalog:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self._connect() as connection:
            connection.execute(
                """
                CREATE TABLE IF NOT EXISTS runs (
                    id TEXT PRIMARY KEY,
                    scenario_id TEXT,
                    created_at TEXT,
                    seed INTEGER,
                    status TEXT,
                    fingerprint TEXT,
                    config_json TEXT,
                    metrics_json TEXT,
                    telemetry_path TEXT
                )
                """
            )

    def _connect(self) -> sqlite3.Connection:
        return sqlite3.connect(self.path)

    def upsert(self, run_id: str, config: dict, metrics: dict, status: str, telemetry_path: str) -> None:
        payload = (
            run_id,
            config.get("scenario_id", ""),
            datetime.now(timezone.utc).isoformat(),
            int(config.get("seed", 0)),
            status,
            config.get("config_fingerprint", ""),
            json.dumps(config),
            json.dumps(metrics),
            telemetry_path,
        )
        with self._connect() as connection:
            connection.execute(
                """
                INSERT INTO runs (id, scenario_id, created_at, seed, status, fingerprint, config_json, metrics_json, telemetry_path)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    status=excluded.status,
                    metrics_json=excluded.metrics_json,
                    telemetry_path=excluded.telemetry_path
                """,
                payload,
            )

    def list_runs(self) -> list[dict]:
        with self._connect() as connection:
            rows = connection.execute(
                "SELECT id, scenario_id, created_at, seed, status, fingerprint, metrics_json, telemetry_path FROM runs ORDER BY created_at DESC"
            ).fetchall()
        results = []
        for row in rows:
            results.append(
                {
                    "id": row[0],
                    "scenario_id": row[1],
                    "created_at": row[2],
                    "seed": row[3],
                    "status": row[4],
                    "fingerprint": row[5],
                    "metrics": json.loads(row[6] or "{}"),
                    "telemetry_path": row[7],
                }
            )
        return results

    def get(self, run_id: str) -> dict | None:
        with self._connect() as connection:
            row = connection.execute(
                "SELECT id, scenario_id, created_at, seed, status, fingerprint, config_json, metrics_json, telemetry_path FROM runs WHERE id = ?",
                (run_id,),
            ).fetchone()
        if row is None:
            return None
        return {
            "id": row[0],
            "scenario_id": row[1],
            "created_at": row[2],
            "seed": row[3],
            "status": row[4],
            "fingerprint": row[5],
            "config": json.loads(row[6] or "{}"),
            "metrics": json.loads(row[7] or "{}"),
            "telemetry_path": row[8],
        }
