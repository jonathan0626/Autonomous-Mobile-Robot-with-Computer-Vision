"""Render the README figure directly from the offline telemetry samples."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
data = (ROOT / "monitor/traces.js").read_text(encoding="utf-8")
rows = json.loads(data.split("=", 1)[1].strip().rstrip(";"))["navigation"]
rows = [row for row in rows if row[0] >= 8500]


def x(ms):
    return 80 + 1056 * (ms - rows[0][0]) / (rows[-1][0] - rows[0][0])


def y(value):
    return 234 - 80 * value


def path(channel):
    previous = rows[0][channel]
    line = f"M80 {y(previous):g}"
    for row in rows[1:]:
        if row[channel] != previous:
            previous = row[channel]
            line += f"H{x(row[0]):g}V{y(previous):g}"
    return line + "H1136"


def marker(state, title):
    ms, _, value, *_ = next(row for row in rows if row[1] == state)
    color = "#ffc477" if state == "SENSOR_FAULT" else "#cbd8e8"
    return f"""<g transform="translate({x(ms):g} 0)">
      <text y="111" fill="{color}" font-weight="600">{title}</text>
      <text y="133" font-size="16">{ms/1000:.1f} s</text>
      <path stroke="#51647a" stroke-dasharray="4 5" d="M0 145V281"/>
      <circle cy="{y(value):g}" r="5" fill="{color}" stroke="#0b1524" stroke-width="2"/>
    </g>"""


events = [("LIGHT_HOLD", "Light hold"), ("BACK", "Bumper"), ("BEACON_SEARCH", "Search"),
          ("BEACON_APPROACH", "IR lock"), ("SENSOR_FAULT", "Sensor timeout")]
svg = f"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 345" width="1200" height="345" role="img" aria-labelledby="title desc">
  <title id="title">Navigation controller replay</title>
  <desc id="desc">Synthetic sensor inputs cause a light hold, reverse, beacon search and approach. A sensor timeout brings both commands to zero.</desc>
  <rect width="1200" height="345" rx="22" fill="#0b1524"/>
  <g font-family="Segoe UI,DejaVu Sans,sans-serif" font-size="19" fill="#a8bad0">
    <text x="48" y="55" font-size="26" font-weight="bold" fill="#eef6ff">Navigation replay</text>
    <text x="350" y="54" font-size="18">Synthetic inputs</text>
    <path stroke="#68e4c4" stroke-width="5" d="M866 47h32"/>
    <text x="911" y="54">Linear</text>
    <path stroke="#92b2ff" stroke-width="5" d="M1014 47h32"/>
    <text x="1059" y="54">Turn</text>
    <path stroke="#25374c" d="M48 78H1152M80 154H1136M80 194H1136M80 274H1136"/>
    <path stroke="#50647c" d="M80 234H1136"/>
    <g font-family="Consolas,DejaVu Sans Mono,monospace" font-size="16" text-anchor="end">
      <text x="61" y="160">+1</text><text x="61" y="240">0</text><text x="61" y="280">−.5</text>
    </g>
    <g stroke-width="4" stroke-linejoin="round" fill="none">
      <path stroke="#68e4c4" d="{path(2)}"/>
      <path stroke="#92b2ff" d="{path(3)}"/>
    </g>
    <g text-anchor="middle">
      {''.join(marker(*event) for event in events)}
    </g>
    <text x="80" y="318" font-size="16">8.5 s</text>
    <text x="608" y="318" font-size="16" text-anchor="middle">Elapsed time  /  normalized commands</text>
    <text x="1136" y="318" font-size="16" text-anchor="end">20.5 s</text>
  </g>
</svg>
"""
(ROOT / "docs/images/navigation.svg").write_text(svg, encoding="utf-8")
