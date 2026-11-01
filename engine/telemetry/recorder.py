"""Columnar telemetry for CSV and Parquet export."""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np


class TelemetryRecorder:
    def __init__(self) -> None:
        self.columns: dict[str, list[float]] = {}

    def record(self, row: dict[str, float]) -> None:
        if not self.columns:
            self.columns = {key: [] for key in row}
        for key in self.columns:
            self.columns[key].append(float(row.get(key, 0.0)))

    def __len__(self) -> int:
        if not self.columns:
            return 0
        return len(next(iter(self.columns.values())))

    def array(self, name: str) -> np.ndarray:
        return np.asarray(self.columns.get(name, []), dtype=np.float64)

    def to_csv(self, path: str | Path) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        keys = list(self.columns)
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=keys)
            writer.writeheader()
            for index in range(len(self)):
                writer.writerow({key: self.columns[key][index] for key in keys})

    def to_parquet(self, path: str | Path) -> None:
        import pyarrow as pa
        import pyarrow.parquet as pq

        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        table = pa.table({key: pa.array(values, type=pa.float64()) for key, values in self.columns.items()})
        pq.write_table(table, path)

    def preview(self, stride: int = 5) -> dict[str, list[float]]:
        keep = ("time", "x", "y", "z", "roll", "pitch", "yaw", "battery_soc", "mission_code")
        return {
            key: self.columns[key][::stride]
            for key in keep
            if key in self.columns
        }
