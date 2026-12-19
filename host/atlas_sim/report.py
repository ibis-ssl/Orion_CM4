"""Atlasの比較試験の集計と、同一の外乱系列での軌跡・速度をHTMLに出力する。"""

import csv
import math
from statistics import median


def draw(curves, path):
    width, height = 560, 300
    x, y = zip(*(point for _, points in curves for point in points))
    left, right = min(x), max(x)
    bottom, top = min(0, min(y)), max(y)
    sx, sy = (
        (width - 70) / max(0.1, right - left),
        (height - 60) / max(0.1, top - bottom),
    )
    if path:
        sx = sy = min(sx, sy)

    def px(a):
        return width / 2 + 10 + (a - (left + right) / 2) * sx

    def py(b):
        return height / 2 - 5 - (b - (top + bottom) / 2) * sy

    svg = [f'<svg viewBox="0 0 {width} {height}" xmlns="http://www.w3.org/2000/svg">']
    for n in range(math.ceil(left * 2), math.floor(right * 2) + 1):
        a = px(n / 2)
        svg.append(f'<path d="M{a},12V270"/><text x="{a}" y="288">{n / 2:g}</text>')
    for n in range(math.ceil(bottom * 2), math.floor(top * 2) + 1):
        b = py(n / 2)
        svg.append(f'<path d="M40,{b}H550"/><text x="20" y="{b + 4}">{n / 2:g}</text>')
    for i, (color, points) in enumerate(curves):
        coords = " ".join(f"{px(a):.1f},{py(b):.1f}" for a, b in points)
        dash = 'stroke-dasharray="5 4"' if i == 1 else ""
        svg.append(
            f'<polyline points="{coords}" stroke="{color}" {dash} stroke-width="2" fill="none"/>'
        )
        if i == 0 and path:
            for a, b in points[1:]:
                svg.append(f'<circle cx="{px(a)}" cy="{py(b)}" r="3" fill="{color}"/>')
    return "".join(svg) + "</svg>"


def report(folder, config, results):
    seed = config["seeds"][0]
    pages = [
        f"""<!DOCTYPE html><html lang="ja"><meta charset="UTF-8"><title>Atlas 走行評価</title>
<style>body{{font:15px system-ui;color:#193349;background:#f5f7fa;margin:3% auto;max-width:1180px}}
section{{background:white;margin:24px 0;padding:20px;overflow:auto}}svg{{width:100%}}path{{stroke:#e4eaf0}}
text{{font-size:12px;fill:#456;text-anchor:middle}}table{{font-size:12px;width:100%;border-collapse:collapse}}
td,th{{text-align:right;padding:7px;border-bottom:1px solid #dce2ea}}figure{{width:48%;margin:0;display:inline-block}}
span{{margin-right:18px;font-weight:700}}</style>
<h1>Atlas 走行評価</h1><p>オフライン推定値です。図には乱数シード {seed} の軌跡を、表には
{len(config["seeds"])} 回の中央値と達成回数を示します。時間は区間の開始から測定されます。</p>
<p>到着は半径8 cm以内で判定し、停止区間では0.1 m/s以下を100 ms維持するまで待ちます。
速度は指令方向に90%以上かつ横成分20%以下、または速度ベクトル誤差5%以内を100 ms維持した最初の時刻です。
方向差は指令と移動速度がともに0.1 m/s以上のときの角度差の絶対値です。経路誤差は予定の線分・円弧からの最短距離です。未達は中央値から除外されます。電流の二乗積分は4輪の合計です。支持余裕は荷重中心から支持辺までの最短距離です。負になると支持辺まわりの浮き上がりが計算されます。重心が支持辺を越えると試行が終了します。摩擦・電流の時間は1輪以上が上限に達した累計です。</p>"""
    ]
    if config.get("corner_speed") is not None:
        pages.append(
            f"<p>迎撃点の通過速度設定は {config['corner_speed']} m/s です。</p>"
        )
    colors = ["#036c78", "#bc750b", "#8047ba", "#db3854", "#2563bc"]
    for name, stages in config["courses"].items():
        title = {
            "fast_arc": "高速円弧と離脱",
            "arc_exit": "低速円弧と離脱",
            "slalom": "スラローム",
            "intercept": "迎撃と切り返し",
        }[name]
        pages.append(
            f'<section><h2>{title}</h2><span style="color:#8795a5">通過点</span>'
        )
        paths = [("#8795a5", [(0, 0)] + [p for points, _, _ in stages for p in points])]
        speeds = []
        table = []
        for j, g in enumerate([None, *config["agility"]]):
            color = colors[j] if j < len(colors) else f"hsl({(j * 137) % 360},65%,38%)"
            label = "m3" if g is None else f"m5-{g}"
            pages.append(f'<span style="color:{color}">{label}</span>')
            with (folder / f"{name}-{label}-{seed}.csv").open(encoding="utf8") as f:
                trace = list(csv.DictReader(f))
            paths.append((color, [(float(r["x"]), float(r["y"])) for r in trace]))
            speeds.append(
                (
                    color,
                    [
                        (float(r["s"]), math.hypot(float(r["vx"]), float(r["vy"])))
                        for r in trace
                    ],
                )
            )
            for stage, (_, goal, stop) in enumerate(stages, 1):
                rows = [
                    r
                    for r in results
                    if r["course"] == name and r["agility"] == g and r["stage"] == stage
                ]
                cells = [
                    label,
                    sum(r["support_exceeded"] for r in rows),
                    sum(r["tipped"] for r in rows),
                    f"{stage} {'停止' if stop else '通過'}",
                    goal,
                ]
                for k in (
                    "arrival_s",
                    "direction_mae_deg",
                    "direction_p95_deg",
                    "path_rms_mm",
                    "path_p95_mm",
                    "path_max_mm",
                    "vector_rms_mps",
                    "speed90_s",
                    "speed5pct_s",
                    "current2_A2s",
                    "steer_rad",
                    "min_margin_mm",
                    "peak_tilt_deg",
                    "min_load_N",
                    "friction_limit_ms",
                    "current_limit_ms",
                    "slip_loss_J",
                ):
                    values = [r[k] for r in rows if r[k] is not None]
                    value = f"{median(values):.3f}" if values else "—"
                    cells.append(
                        value
                        + (f" ({len(values)}/{len(rows)})" if k.endswith("_s") else "")
                    )
                table.append("<tr>" + "".join(f"<td>{v}</td>" for v in cells) + "</tr>")
        pages.append(
            "<div><figure><h3>平面軌跡（m）</h3>" + draw(paths, True) + "</figure>"
            "<figure><h3>経過時間（s）と速さ（m/s）</h3>"
            + draw(speeds, False)
            + "</figure></div>"
        )
        pages.append(
            "<table><tr>"
            + "".join(
                f"<th>{s}</th>"
                for s in (
                    "設定",
                    "支持限界超過 回",
                    "転倒 回",
                    "区間",
                    "目標 m/s",
                    "到着 s",
                    "平均方向差 °",
                    "方向差 P95 °",
                    "経路 RMS mm",
                    "経路 P95 mm",
                    "経路最大 mm",
                    "速度差 RMS m/s",
                    "90% s",
                    "誤差5% s",
                    "電流² A²s",
                    "総操舵 rad",
                    "支持余裕 mm",
                    "最大傾き °",
                    "最小荷重 N",
                    "摩擦 ms",
                    "電流 ms",
                    "滑り損失 J",
                )
            )
            + "</tr>"
        )
        pages.extend(table)
        pages.append("</table></section>")
    (folder / "report.html").write_text("".join(pages) + "</html>", encoding="utf8")
