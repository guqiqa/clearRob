"""JSON and Markdown report output for simulation matrices."""

from __future__ import annotations

import json
from pathlib import Path

from .metrics import SimulationMetrics


def write_reports(results: list[SimulationMetrics], output_dir: str | Path) -> tuple[Path, Path]:
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    json_path = output / "latest_summary.json"
    markdown_path = output / "latest_summary.md"
    payload = [result.to_dict() for result in results]
    json_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

    lines = [
        "# Navigation Simulation Summary",
        "",
        "| Template | Profile | Scenario | Result | State | Final Pos Error (m) | Max Cross Track (m) |",
        "| --- | --- | --- | --- | --- | ---: | ---: |",
    ]
    for result in results:
        lines.append(
            f"| {result.template} | {result.profile} | {result.scenario} | "
            f"{result.classification} | {result.state} | "
            f"{result.final_position_error_m:.3f} | {result.max_cross_track_error_m:.3f} |"
        )
    lines.extend(["", "## Counts", ""])
    counts: dict[str, int] = {}
    for result in results:
        counts[result.classification] = counts.get(result.classification, 0) + 1
    for name in ("PASS", "DEGRADED", "RETRY", "ABORT"):
        lines.append(f"- {name}: {counts.get(name, 0)}")
    markdown_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return json_path, markdown_path
