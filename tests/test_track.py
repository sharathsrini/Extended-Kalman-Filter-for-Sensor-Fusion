"""The C++ filter against a second one written differently, and against statistics."""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "examples"))
import limits  # noqa: E402

LIDAR, RANGE, ANGLE, SPEED, PUSH, DT = 0.10, 0.25, 0.026, 0.20, 2.0, 0.05


def replay(kind, seed, *options):
    text = subprocess.run(
        [ROOT / "build" / "replay", kind, str(seed), *options], check=True, capture_output=True, text=True
    ).stdout
    return np.array([[float(x) for x in line.split()] for line in text.splitlines()])


def seen(x):
    """What radar would report, with the speed worked out by moving the target a little."""
    def r(t):
        return np.hypot(x[0] + t * x[2], x[1] + t * x[3])

    return np.array([r(0), np.arctan2(x[1], x[0]), (r(1e-5) - r(-1e-5)) / 2e-5])


def difference(a, b):
    """a - b for radar readings, going the short way round for the angle."""
    d = a - b
    d[1] = np.angle(np.exp(1j * d[1]))
    return d


def second_filter(rows):
    """Adds up information (inverse covariance) and takes its slopes by differences."""
    F = np.eye(4) + DT * np.eye(4, k=2)
    G = np.vstack([np.eye(2) * DT**2 / 2, np.eye(2) * DT]) * PUSH
    x = P = None
    for row in rows:
        z = row[1:4]
        if x is None:
            x, P = np.array([z[0], z[1], 0, 0]), np.diag([LIDAR**2, LIDAR**2, 100, 100])
        else:
            x, P = F @ x, F @ P @ F.T + G @ G.T
            if row[0]:
                if np.hypot(x[0], x[1]) >= 0.5:
                    H = np.array([difference(seen(x + d), seen(x - d)) / 2e-4 for d in np.eye(4) * 1e-4]).T
                    miss = difference(z, seen(x))
                    W = np.diag([RANGE**-2, ANGLE**-2, SPEED**-2])
            else:
                H, miss, W = np.eye(2, 4), z[:2] - x[:2], np.eye(2) / LIDAR**2
            if not row[0] or np.hypot(x[0], x[1]) >= 0.5:
                P = np.linalg.inv(np.linalg.inv(P) + H.T @ W @ H)
                x = x + P @ H.T @ W @ miss
        yield x, P


@pytest.mark.parametrize("kind", ["ride", "close", "turn", "model"])
@pytest.mark.parametrize("seed", range(6))
def test_agrees_with_a_second_filter(kind, seed):
    rows = replay(kind, seed)
    for row, (x, P) in zip(rows, second_filter(rows)):
        np.testing.assert_allclose(row[8:12], x, atol=1e-3)
        np.testing.assert_allclose(row[12:28].reshape(4, 4), P, atol=1e-3)


def test_is_as_sure_as_it_should_be():
    """When the cyclist moves exactly as assumed, the scaled squared error must average 4, one per number."""
    scaled = []
    for seed in range(150):
        rows = replay("model", seed)[100::25]
        off = rows[:, 4:8] - rows[:, 8:12]
        scaled += [e @ np.linalg.solve(P.reshape(4, 4), e) for e, P in zip(off, rows[:, 12:28])]
    # The spread of this average is sqrt(8 / runs), and moments of one ride are related.
    assert abs(np.mean(scaled) - 4) < 0.35


def test_covariance_stays_a_covariance():
    for kind in ("ride", "close", "turn"):
        for row in replay(kind, 3):
            P = row[12:28].reshape(4, 4)
            np.testing.assert_allclose(P, P.T, atol=1e-12)
            assert np.linalg.eigvalsh(P).min() > 0


def crossing_seed():
    """A ride that goes round the back of the car, where 180° turns into -180°."""
    for seed in range(100):
        angle = np.arctan2(*replay("ride", seed)[:, [5, 4]].T)
        if (np.abs(np.diff(angle)) > 6).any():
            return seed


def test_angles_wrap_behind_the_car():
    seed = crossing_seed()
    rows = replay("ride", seed)
    assert np.hypot(*(rows[40:, 4:6] - rows[40:, 8:10]).T).max() < 0.5


def test_sensors_have_the_errors_they_claim():
    rows = np.concatenate([replay("ride", seed) for seed in range(30)])
    radar = rows[rows[:, 0] == 1]
    lidar = rows[rows[:, 0] == 0]
    truth = np.array([seen(r[4:8]) for r in radar])
    off = radar[:, 1:4] - truth
    off[:, 1] = np.angle(np.exp(1j * off[:, 1]))
    np.testing.assert_allclose(off.std(axis=0), [RANGE, ANGLE, SPEED], rtol=0.04)
    np.testing.assert_allclose((lidar[:, 1:3] - lidar[:, 4:6]).std(axis=0), LIDAR, rtol=0.04)


def test_readme_shows_exactly_what_the_script_prints():
    saved = json.loads(limits.SAVED.read_text())
    assert limits.block(limits.README.read_text(encoding="utf-8")) == limits.render(saved)
    assert {len(runs) for runs in saved.values()} == {200}
