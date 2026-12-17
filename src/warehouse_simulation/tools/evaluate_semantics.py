#!/usr/bin/env python3
"""Evaluate explicit delivery instructions against an independently labelled case file."""
import argparse
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from semantic_orders import parse_instruction, propose  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--cases", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    from course_tiago.semantics import QwenParser

    cases = json.loads(args.cases.read_text())
    start = time.monotonic()
    engine = QwenParser(args.model)
    load_s = time.monotonic() - start
    rows = []
    for case in cases:
        raw = []

        def generate(text):
            output = propose(engine, text)
            raw.append(dict(clause=text, output=output))
            return output

        started = time.monotonic()
        try:
            actual, _ = parse_instruction(case["instruction"], generate)
            error = None
        except ValueError as exc:
            actual, error = None, str(exc)
        rows.append(dict(**case, actual=actual, match=actual == case["expected"],
                         model_invoked=bool(raw), raw_outputs=raw, error=error,
                         elapsed_s=time.monotonic() - started))
        print(f"{len(rows)}/{len(cases)} match={rows[-1]['match']}", flush=True)
    valid = [row for row in rows if row["expected"] is not None]
    invalid = [row for row in rows if row["expected"] is None]
    result = dict(model_path=str(args.model), device=str(engine.model.device),
                  model_load_s=load_s, valid_cases=len(valid), invalid_cases=len(invalid),
                  valid_accuracy=sum(row["match"] for row in valid) / len(valid),
                  invalid_rejection_rate=sum(row["match"] for row in invalid) / len(invalid),
                  overall_accuracy=sum(row["match"] for row in rows) / len(rows), cases=rows)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "cases"}, ensure_ascii=False))


if __name__ == "__main__":
    main()
