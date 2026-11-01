"""Command line runner for headless scenarios."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from engine.config import load_scenario
from engine.experiment.batch import run_batch
from engine.report.report import write_report
from engine.simulation.orchestrator import Simulation


def main() -> None:
    parser = argparse.ArgumentParser(description="Run AeroSim scenarios headlessly")
    sub = parser.add_subparsers(dest="command", required=True)
    run_parser = sub.add_parser("run")
    run_parser.add_argument("scenario")
    run_parser.add_argument("--output", default="data/reports/latest")
    batch_parser = sub.add_parser("batch")
    batch_parser.add_argument("scenario")
    batch_parser.add_argument("--seeds", type=int, default=4)
    args = parser.parse_args()
    if args.command == "run":
        config = load_scenario(args.scenario)
        output = Path(args.output)
        output.mkdir(parents=True, exist_ok=True)
        simulation = Simulation(config)
        try:
            result = simulation.run()
            telemetry = {key: simulation.telemetry.columns[key] for key in simulation.telemetry.columns}
            simulation.telemetry.to_parquet(output / "telemetry.parquet")
            simulation.telemetry.to_csv(output / "telemetry.csv")
            (output / "result.json").write_text(json.dumps(result, indent=2, default=str), encoding="utf-8")
            write_report(result, telemetry, output / "report.pdf")
        finally:
            simulation.close()
        print(json.dumps(result["metrics"], indent=2, default=str))
        return
    config = load_scenario(args.scenario)
    summary = run_batch(config, list(range(args.seeds)), workers=1)
    compact = {key: value for key, value in summary.items() if key != "runs"}
    print(json.dumps(compact, indent=2))


if __name__ == "__main__":
    main()
