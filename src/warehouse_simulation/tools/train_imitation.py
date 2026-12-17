#!/usr/bin/env python3
"""Fit local speed tables using supervised samples from the rule controller."""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "scripts"))
from local_control import rule_angular, rule_linear  # noqa: E402


def fit(knots, rule, train, test):
    # Each expert label is approximated by interpolation between two learned knots.
    index = np.searchsorted(knots, train, side="right").clip(1, len(knots) - 1)
    fraction = (train - knots[index - 1]) / (knots[index] - knots[index - 1])
    design = np.zeros((len(train), len(knots)))
    design[np.arange(len(train)), index - 1] = 1 - fraction
    design[np.arange(len(train)), index] = fraction
    values = np.linalg.lstsq(design, np.array([rule(x) for x in train]), rcond=None)[0]
    labels = np.array([rule(x) for x in test])
    return values, float(np.mean(np.abs(np.interp(test, knots, values) - labels)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=PACKAGE / "config/imitation.json")
    args = parser.parse_args()
    seed = 817
    rng = np.random.default_rng(seed)
    train_count, test_count = 4000, 1500
    distance = np.unique(np.r_[np.linspace(0, 0.45, 17), np.linspace(0.45, 4, 9)])
    heading = np.unique(np.r_[np.linspace(0, 0.6, 23), np.linspace(0.6, math.pi, 11)])
    linear, linear_mae = fit(distance, rule_linear, rng.uniform(0, 4, train_count),
                             rng.uniform(0, 4, test_count))
    angular, angular_mae = fit(heading, rule_angular, rng.uniform(0, math.pi, train_count),
                               rng.uniform(0, math.pi, test_count))
    model = dict(seed=seed, training_samples_per_output=train_count,
                 heldout_samples_per_output=test_count, linear_mae_m_s=linear_mae,
                 angular_mae_rad_s=angular_mae, distance_m=distance.tolist(),
                 linear_m_s=linear.tolist(), heading_rad=heading.tolist(),
                 angular_rad_s=angular.tolist())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(model, indent=2) + "\n")
    print(f"held-out MAE {linear_mae:.6f} m/s, {angular_mae:.6f} rad/s")


if __name__ == "__main__":
    main()
