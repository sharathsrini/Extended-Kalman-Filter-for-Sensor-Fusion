"""Where the filter breaks. Builds the experiments, runs them and writes the README table.

    python examples/limits.py            run, save examples/limits.json, update the README
    python examples/limits.py --check    run, and fail if anything has changed
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SAVED, README = ROOT / "examples" / "limits.json", ROOT / "README.md"
MARKS = "<!-- limits:begin -->", "<!-- limits:end -->"


def run():
    subprocess.run(["cmake", "-S", ROOT, "-B", ROOT / "build"], check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", ROOT / "build"], check=True, stdout=subprocess.DEVNULL)
    text = subprocess.run([ROOT / "build" / "experiments"], check=True, capture_output=True, text=True).stdout
    out = {}
    for line in text.splitlines():
        name, _, *numbers = line.split("\t")
        out.setdefault(name, []).append([round(float(x), 4) for x in numbers])
    return out


def at(values, share):
    """The value a given share of the way through the sorted list."""
    values = sorted(values)
    where = share * (len(values) - 1)
    low = int(where)
    high = min(low + 1, len(values) - 1)
    return values[low] + (values[high] - values[low]) * (where - low)


def spread(values, form):
    return f"{form(at(values, .5))} ({form(at(values, .1))}–{form(at(values, .9))})"


def render(data):
    def metres(v):
        return f"{v:.2f}"

    def percent(v):
        return f"{100 * v:.0f}%"

    def table(rows, first):
        lines = [f"| {first} | Typical error, m | Largest error in a ride, m | Truth inside the 95% region |", "|---|--:|--:|--:|"]
        for label, name in rows:
            runs = data[name]
            cells = [spread([r[0] for r in runs], metres), spread([r[1] for r in runs], metres), spread([r[2] for r in runs], percent)]
            lines.append(f"| {label} | " + " | ".join(cells) + " |")
        return lines

    lost = sum(r[1] > 1 for r in data["no wrap"])
    fine = sum(r[1] > 1 for r in data["both"])
    wrong, right = [r[3] for r in data["wrong"]], [r[3] for r in data["both"]]
    lines = [
        "Each row is 200 made-up rides past the car, seeds 0 to 199, 20 seconds each. "
        "Numbers are the median, with the 10th to 90th percentile in brackets. The first two seconds are left out.",
        "",
        "**The bend.** Radar alone, with a blurrier and blurrier angle:",
        "",
        *table([("1.5°", "radar"), ("5°", "radar 5"), ("10°", "radar 10"), ("20°", "radar 20")], "Angle error"),
        "",
        "*Why it fails:* a blurry angle spreads the target along an arc, and the filter replaces the arc by a straight line. "
        f"At 20° it still claims to be 95% sure of its region, and the truth is there {percent(at([r[2] for r in data['radar 20']], .5))} of the time. "
        "A larger error is honest. Being sure of it is the real failure.",
        "",
        "**Ordinary trouble:**",
        "",
        *table([
            ("Lidar and radar", "both"), ("Lidar only", "lidar"), ("Radar only", "radar"),
            ("Passing within 0.5 m, both sensors", "close"), ("Passing within 0.5 m, radar only", "close radar"),
            ("A 90° turn in half a second", "turn"),
        ], "Case"),
        "",
        "*Why the turn hurts:* the filter expects the cyclist to keep going, and needs several readings to believe otherwise.",
        "",
        f"**A wrong start.** Told with great confidence that the cyclist rides backwards, the filter strays by more than half a metre in "
        f"{sum(w > 0 for w in wrong)} of 200 rides, and the slowest needs {max(wrong):.1f} s to come back. With an honest “speed unknown” it strays in {sum(r > 0 for r in right)}.",
        "",
        f"**The classic bug.** An angle of 179° and one of −179° are 2° apart, not 358°. Without that rule the error passed 1 m in {lost} of 200 rides, "
        f"against {fine} with it, and the worst reached {max(r[1] for r in data['no wrap']):.1f} m. "
        f"The median ride looks the same ({metres(at([r[0] for r in data['no wrap']], .5))} m against {metres(at([r[0] for r in data['both']], .5))} m), which is why this bug survives testing.",
        "",
        "**What I did not expect.** I thought passing right beside the radar would be the worst case, because its slopes grow without limit there. "
        f"With radar only, the typical error is {metres(at([r[0] for r in data['close radar']], .5))} m for close passes and {metres(at([r[0] for r in data['radar']], .5))} m for ordinary ones. "
        "Up close, even a poor angle pins the target down. The filter skips radar within 0.5 m, and switching that guard off left the median at "
        f"{metres(at([r[0] for r in data['close radar unguarded']], .5))} m. "
        "It stays, because at exactly 0 m the slope divides by zero.",
    ]
    return "\n".join(lines)


def block(page):
    return page.split(MARKS[0])[1].split(MARKS[1])[0].strip()


if __name__ == "__main__":
    data = run()
    if "--check" in sys.argv:
        saved = json.loads(SAVED.read_text())
        worst = max(abs(a - b) / max(1, abs(b)) for n in saved for x, y in zip(data[n], saved[n]) for a, b in zip(x, y))
        assert data.keys() == saved.keys() and worst < 0.01, worst
        assert block(README.read_text(encoding="utf-8")) == render(data), "the README is out of date"
        print("The README matches.")
    else:
        SAVED.write_text(json.dumps(data) + "\n")
        page = README.read_text(encoding="utf-8")
        if MARKS[0] in page:
            page = page.replace(page.split(MARKS[0])[1].split(MARKS[1])[0], "\n" + render(data) + "\n")
            README.write_text(page, encoding="utf-8")
        print(render(data))
