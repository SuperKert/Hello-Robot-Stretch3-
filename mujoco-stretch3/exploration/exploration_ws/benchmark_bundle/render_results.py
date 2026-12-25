from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any


def _world_to_svg(x: float, y: float, bounds: tuple[float, float, float, float], scale: float, pad: float) -> tuple[float, float]:
    min_x, min_y, max_x, max_y = bounds
    return pad + (x - min_x) * scale, pad + (max_y - y) * scale


def render_trajectory_map(result_dir: Path, output: Path) -> None:
    with open(result_dir / "final_map.json", encoding="utf-8") as f:
        grid = json.load(f)
    with open(result_dir / "trajectory.csv", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if rows and not {"map_x_m", "map_y_m"}.issubset(rows[0]):
        raise ValueError("trajectory.csv lacks map_x_m/map_y_m; refusing to overlay odom-frame coordinates on map")

    w, h = int(grid["width"]), int(grid["height"])
    res = float(grid["resolution_m"])
    ox, oy, yaw = float(grid["origin_x_m"]), float(grid["origin_y_m"]), float(grid.get("origin_yaw_rad", 0.0))
    occ = grid["occupancy"]
    if len(occ) != w * h:
        raise ValueError("final_map occupancy length does not match width * height")
    c, s = math.cos(yaw), math.sin(yaw)
    def cell_world(x: int, y: int) -> tuple[float, float]:
        lx, ly = x * res, y * res
        return ox + c * lx - s * ly, oy + s * lx + c * ly

    corners = [cell_world(0, 0), cell_world(w, 0), cell_world(0, h), cell_world(w, h)]
    min_x, max_x = min(p[0] for p in corners), max(p[0] for p in corners)
    min_y, max_y = min(p[1] for p in corners), max(p[1] for p in corners)
    bounds = (min_x, min_y, max_x, max_y)
    px_per_m, pad = 80.0, 52.0
    width, height = (max_x - min_x) * px_per_m + 2 * pad, (max_y - min_y) * px_per_m + 2 * pad
    pieces = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0f}" height="{height:.0f}" viewBox="0 0 {width:.0f} {height:.0f}">',
              '<rect width="100%" height="100%" fill="#f5f6f7"/>',
              '<g stroke="none">']
    for gy in range(h):
        for gx in range(w):
            value = int(occ[gy * w + gx])
            if value < 0:
                fill = "#b8c0c8"
            elif value >= 65:
                fill = "#20252b"
            else:
                shade = max(0, min(255, round(255 - value * 1.4)))
                fill = f"rgb({shade},{shade},{shade})"
            pts = [cell_world(gx, gy), cell_world(gx + 1, gy), cell_world(gx + 1, gy + 1), cell_world(gx, gy + 1)]
            screen = [_world_to_svg(x, y, bounds, px_per_m, pad) for x, y in pts]
            point_str = " ".join(f"{x:.2f},{y:.2f}" for x, y in screen)
            pieces.append(f'<polygon points="{point_str}" fill="{fill}"/>')
    pieces.append('</g>')
    path: list[tuple[float, float]] = []
    for row in rows:
        x, y = row.get("map_x_m", ""), row.get("map_y_m", "")
        if x and y:
            path.append(_world_to_svg(float(x), float(y), bounds, px_per_m, pad))
    if path:
        points = " ".join(f"{x:.2f},{y:.2f}" for x, y in path)
        pieces.append(f'<polyline points="{points}" fill="none" stroke="#e53935" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"/>')
        for label, (x, y), color in (("Start", path[0], "#16833b"), ("End", path[-1], "#1769d2")):
            pieces.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="6" fill="{color}" stroke="white" stroke-width="2"/><text x="{x + 9:.2f}" y="{y - 8:.2f}" font-family="sans-serif" font-size="14" fill="{color}">{label}</text>')
    pieces.append(f'<text x="{pad:.0f}" y="24" font-family="sans-serif" font-size="16">{result_dir.name}: occupancy map + robot trajectory (map frame)</text>')
    pieces.append('<g font-family="sans-serif" font-size="12"><rect x="52" y="34" width="14" height="14" fill="#b8c0c8"/><text x="71" y="46">Unknown</text><rect x="140" y="34" width="14" height="14" fill="#20252b"/><text x="159" y="46">Occupied</text><line x1="235" y1="41" x2="255" y2="41" stroke="#e53935" stroke-width="3"/><text x="260" y="46">Path</text></g>')
    pieces.append('</svg>')
    output.write_text("\n".join(pieces), encoding="utf-8")


def render_coverage(result_dir: Path, output: Path) -> None:
    with open(result_dir / "map_timeseries.csv", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError("map_timeseries.csv has no samples")
    has_coverage = "coverage_percent" in rows[0] and rows[0]["coverage_percent"] != ""
    ykey = "coverage_percent" if has_coverage else "known_area_m2"
    ylabel = "Traversable-area coverage (%)" if has_coverage else "Known mapped area (m²; not percent coverage)"
    xs = [float(r["elapsed_measure_s"]) for r in rows]
    ys = [float(r[ykey]) for r in rows]
    W, H, L, R, T, B = 900, 520, 90, 30, 45, 70
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(0.0, min(ys)), max(ys)
    if ymax <= ymin:
        ymax = ymin + 1.0
    def xy(x: float, y: float) -> tuple[float, float]:
        return L + (x - xmin) * (W - L - R) / max(xmax - xmin, 1e-9), T + (ymax - y) * (H - T - B) / (ymax - ymin)
    pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in (xy(a, b) for a, b in zip(xs, ys)))
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">', '<rect width="100%" height="100%" fill="white"/>',
           f'<text x="{L}" y="25" font-family="sans-serif" font-size="17">{result_dir.name}: mapping progress</text>',
           f'<line x1="{L}" y1="{H-B}" x2="{W-R}" y2="{H-B}" stroke="#444"/>', f'<line x1="{L}" y1="{T}" x2="{L}" y2="{H-B}" stroke="#444"/>',
           f'<polyline points="{pts}" fill="none" stroke="#1769d2" stroke-width="3"/>',
           f'<text x="{(L+W-R)/2:.0f}" y="{H-20}" text-anchor="middle" font-family="sans-serif" font-size="14">Elapsed measurement time (s)</text>',
           f'<text transform="translate(22 {H/2:.0f}) rotate(-90)" text-anchor="middle" font-family="sans-serif" font-size="14">{ylabel}</text>',
           f'<text x="{L-8}" y="{H-B+5}" text-anchor="end" font-family="sans-serif" font-size="12">{ymin:.1f}</text>',
           f'<text x="{L-8}" y="{T+5}" text-anchor="end" font-family="sans-serif" font-size="12">{ymax:.1f}</text>', '</svg>']
    output.write_text("\n".join(svg), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_dir", type=Path)
    args = parser.parse_args()
    render_trajectory_map(args.result_dir, args.result_dir / "trajectory_map.svg")
    render_coverage(args.result_dir, args.result_dir / "coverage_over_time.svg")
    print(f"Rendered plots in {args.result_dir}")


if __name__ == "__main__":
    main()
