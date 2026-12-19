"""同じコースと外乱で実行した走行評価を、機動性と迎撃点の速度設定別に集計する。"""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
from statistics import median

from host.lib.atlas_motion import PROFILES


def compare(folders):
    groups = defaultdict(dict)
    reference = {}
    for folder in folders:
        cfg = json.loads((folder / "settings.json").read_text(encoding="utf8"))
        with (folder / "summary.csv").open(encoding="utf8") as f:
            trials = defaultdict(list)
            for row in csv.DictReader(f):
                trials[row["course"], row["agility"], row["seed"]].append(row)
        for (course, g, seed), rows in trials.items():
            stages = cfg["courses"][course]
            conditions = (
                stages,
                cfg.get("acceleration", 5),
                cfg["params"],
                cfg["noise"],
                sorted(cfg["seeds"]),
            )
            if reference.setdefault(course, conditions) != conditions:
                raise ValueError(f"条件が異なります {course} {folder}")
            corner = cfg.get("corner_speed") if course == "intercept" else None
            key = (
                course,
                (g if g in PROFILES or g == "route" else float(g)) if g else None,
                corner,
            )
            if seed in groups[key]:
                if rows != groups[key][seed]:
                    raise ValueError(f"同じ設定で異なる結果があります {folder} {key}")
                continue
            groups[key][seed] = rows
    results = []
    for (course, g, corner), trials in groups.items():
        stage = 2 if course == "intercept" else 1
        complete = [
            rows
            for rows in trials.values()
            if len(rows) == len(reference[course][0])
            and all(r["arrival_s"] for r in rows)
        ]
        selected = [rows[stage - 1] for rows in complete]
        record = {
            "course": course,
            "mode": 5 if g is not None else 3,
            "agility": g,
            "corner_speed": corner,
            "trials": len(trials),
            "complete": len(complete),
            "stage": stage,
            "course_s": median(
                sum(float(r["arrival_s"]) for r in rows) for rows in complete
            )
            if complete
            else None,
        }
        for k in (
            "arrival_s",
            "direction_mae_deg",
            "direction_p95_deg",
            "direction_coverage",
            "path_rms_mm",
            "path_p95_mm",
            "path_max_mm",
            "vector_rms_mps",
        ):
            values = [float(r[k]) for r in selected if r[k]]
            record[k] = median(values) if values else None
        record["speed90_count"] = sum(bool(r["speed90_s"]) for r in selected)
        for key in ("lift_ms", "support_exceeded_ms"):
            record[key + "_count"] = sum(
                any(float(r[key]) > 0 for r in rows) for rows in trials.values()
            )
        results.append(record)
    return results


def scatter(rows, key, title):
    valid = [r for r in rows if r[key] is not None]
    if not valid:
        return ""
    left = min(r["course_s"] for r in valid)
    span = max(0.01, max(r["course_s"] for r in valid) - left)
    top = max(0.01, max(r[key] for r in valid))
    svg = [f'<svg viewBox="0 0 570 290"><text x="55" y="20">{title}</text>']
    for i in range(5):
        x, y = 55 + 120 * i, 240 - 50 * i
        svg.append(
            f'<path d="M{x},40V240 M55,{y}H535" stroke="#dce4ea"/>'
            f'<text x="{x}" y="260" text-anchor="middle">{left + span * i / 4:.2f}</text>'
            f'<text x="48" y="{y + 4}" text-anchor="end">{top * i / 4:.1f}</text>'
        )
    for r in valid:
        x = 55 + 480 * (r["course_s"] - left) / span
        y = 240 - 200 * r[key] / top
        color = (
            "#b94a13"
            if r["support_exceeded_ms_count"] or r["complete"] < r["trials"]
            else (
                "#be8d10"
                if r["lift_ms_count"]
                else "#007d80"
                if r["mode"] == 5
                else "#596caa"
            )
        )
        label = "Mode 3" if r["mode"] == 3 else f"Mode 5　機動性 {r['agility']}"
        if r["corner_speed"] is not None:
            label += f"　通過設定 {r['corner_speed']} m/s"
        svg.append(
            f'<a href="#{r["id"]}"><circle cx="{x:.2f}" cy="{y:.2f}" r="5" fill="{color}" stroke="white">'
            f"<title>{label}　{r['course_s']:.3f} s　{title} {r[key]:.2f}</title></circle></a>"
        )
    return (
        "".join(svg)
        + '<text x="295" y="285" text-anchor="middle">全体時間（秒）</text></svg>'
    )


def write(folder, results):
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / "comparison.csv").open("w", encoding="utf8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
    html = [
        """<!doctype html><html lang="ja"><meta charset="utf-8"><title>Atlas 走行時間と精度</title>
<style>body{max-width:1300px;margin:3% auto;font:15px system-ui;color:#152d41;background:#f4f7fa}
section{background:white;padding:18px;margin:20px 0;overflow:auto}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
th,td{padding:8px;text-align:right;border-bottom:1px solid #dce4ea}th{cursor:pointer;color:#176069}
svg{width:49%;font:12px system-ui}circle:hover{stroke:#000;stroke-width:3}tr:target{background:#fceaba}tbody tr:hover{background:#e1f7f3}tr.warn{color:#a74217}small{color:#586879}</style>
<h1>Atlas　走行時間と精度</h1>
<p>各列の見出しを押すと並べ替えられます。全体時間はコース全体、方向差と経路誤差は見出しの区間で比較します。
数値は完走した試行の中央値です。通過設定は迎撃点での目標速度で、空欄は事前減速なしを示します。</p>
<p>方向差は指令速度と推定速度がともに0.1 m/s以上のときの平均絶対角度差です。
経路は固定した予定線からの最短距離です。P95は各試行の95パーセンタイルです。
荷重ゼロと支持超過はコース全体の発生試行数です。支持超過または未完走がある行を茶色で示します。</p>"""
    ]
    for name, title in (
        ("slalom", "スラローム全体"),
        ("arc_exit", "270°の円弧区間"),
        ("fast_arc", "高速円弧区間"),
        ("intercept", "迎撃点通過後の切り返し"),
    ):
        rows = [r for r in results if r["course"] == name]
        if not rows:
            continue
        rows = [dict(r, id=f"{name}-{i}") for i, r in enumerate(rows)]
        keys = {"mode": "Mode", "agility": "機動性"}
        if name == "intercept":
            keys["corner_speed"] = "通過設定 m/s"
        keys.update(
            {
                "course_s": "全体 s",
                "arrival_s": "区間 s",
                "direction_mae_deg": "方向差 °",
                "direction_p95_deg": "方向 P95 °",
                "path_rms_mm": "経路 RMS mm",
                "path_p95_mm": "経路 P95 mm",
                "path_max_mm": "経路最大 mm",
                "vector_rms_mps": "速度差 RMS m/s",
                "speed90_count": "速度90% 回",
                "lift_ms_count": "荷重ゼロ 回",
                "support_exceeded_ms_count": "支持超過 回",
                "complete": "完走 回",
                "trials": "試行 回",
            }
        )
        html.append(
            f"<section><h2>{title}</h2><p>左下ほど速く、誤差が小さい設定です。点を選ぶと該当行へ移動します。青はMode 3、緑はMode 5、黄は荷重ゼロあり、茶は支持超過または未完走ありです。</p>"
            + scatter(rows, "path_rms_mm", "経路 RMS（mm）")
            + scatter(rows, "direction_mae_deg", "平均方向差（度）")
            + "<table><thead><tr>"
            + "".join(f"<th>{s}</th>" for s in keys)
            + "</tr></thead><tbody>"
        )
        for r in sorted(
            rows,
            key=lambda r: (
                r["corner_speed"] or 0,
                str(r["agility"] or ""),
            ),
        ):
            warn = r["support_exceeded_ms_count"] or r["complete"] < r["trials"]
            html.append(f'<tr id="{r["id"]}" class="{"warn" if warn else ""}">')
            for k in keys:
                v = r[k]
                s = (
                    ""
                    if v is None
                    else str(round(v, 3))
                    if isinstance(v, float)
                    else str(v)
                )
                html.append(f"<td>{s}</td>")
            html.append("</tr>")
        html.append("</tbody></table></section>")
    html.append("""<script>for(const table of document.querySelectorAll('table')){
let last=-1,sign=1;const body=table.tBodies[0];
for(const h of table.querySelectorAll('th'))h.onclick=()=>{
const i=h.cellIndex;sign=last===i?-sign:1;last=i;
const val=r=>Number(r.cells[i].textContent||-1);
body.append(...Array.from(body.rows).sort((a,b)=>sign*(val(a)-val(b))))}}
</script></html>""")
    (folder / "comparison.html").write_text("".join(html), encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    write(args.out, compare(args.folders))
