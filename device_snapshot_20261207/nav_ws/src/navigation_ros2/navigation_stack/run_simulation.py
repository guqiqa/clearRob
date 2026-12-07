from pathlib import Path

from navigation_stack.report import write_reports
from navigation_stack.simulation_runner import run_matrix


def main() -> None:
    root = Path(__file__).resolve().parent
    config = root / "config" / "operation_profiles.yaml"
    output = root / "reports"
    results = run_matrix(str(config))
    json_path, markdown_path = write_reports(results, output)
    print(f"wrote {json_path}")
    print(f"wrote {markdown_path}")
    for result in results:
        print(
            f"{result.template:12} {result.scenario:12} "
            f"{result.classification:9} {result.state}"
        )


if __name__ == "__main__":
    main()
