"""auto_zero.py의 시험 로그(data/auto_zero/*.json)에서 두 가지 표와 그래프를 만든다. 장치와 추가 패키지는 필요 없다.

1. 스토퍼 위치 재현성: 관절별 가장 최근 시험의 표준편차 (enc_ref, 정밀 접촉 위치), 눌림, 시험 횟수.
2. 가동 범위: --span 시험이 있는 관절마다 실제 폭, MJCF 모델 폭, 메쉬 기구 폭을 막대 그래프(SVG)로 비교.

    python ASMR_Actuator_Test/BasicTest/auto_zero_report.py                       # data/auto_zero/ 전체
    python ASMR_Actuator_Test/BasicTest/auto_zero_report.py --log_dir DIR --out DIR/range_report.svg

출력: range_report.svg (브라우저로 열기), range_report.csv, repeatability.csv. 표는 화면에도 나온다.
폭이 같아도 스토퍼의 절대 위치가 모델과 같다는 증명은 아니다 (폭이 맞으면 같다고 볼 근거가 생기는 정도).
메쉬 폭은 수업 모델 v1 메쉬 충돌 검사 값이고 실측이 아니다. 자료가 없는 관절은 막대를 그리지 않는다.
"""

import argparse
import csv
import json
import sys
from html import escape
from pathlib import Path

LOG_DIR = Path(__file__).resolve().parent / "data" / "auto_zero"
TOL_DEG = 3.0                                    # auto_zero.py의 SPAN_TOL_DEG와 같은 값
STD_GOOD_DEG, STD_BAD_DEG = 0.3, 0.5             # enc_ref 표준편차: 좋음 / 저장 거부
REAL_COLOR, MJCF_COLOR, MESH_COLOR = "#2f6fdb", "#d9822b", "#7b4fb8"
TEXT, GRID, OK_COLOR, BAD_COLOR = "#1f2933", "#e3e8ee", "#1b7f4b", "#c0392b"


def summary_by_joint(path, need=None):
    """확정본(summary.json)에서 관절별 항목. --save로 저장한 것만 들어 있다."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return {j: (f"summary.json[{j}] {d.get('saved_at', '')} <- {d.get('source_log', '')}", d)
            for j, d in data.items() if "std_deg" in d and (need is None or need in d)}


def latest_by_joint(log_dir, need=None):
    """관절별 가장 최근 JSON (파일 이름이 시각 순). need가 있으면 그 키가 들어 있는 것만."""
    found = {}
    for path in sorted(Path(log_dir).glob("*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if "joint" in data and "std_deg" in data and (need is None or need in data):
            found[data["joint"]] = (path.name, data)
    return found


def range_rows(found):
    rows = []
    for joint in sorted(found):
        name, d = found[joint]
        real, mjcf, mesh = d["span_deg"], d["model_span_deg"], d.get("mesh_span_deg")
        ok_mjcf = abs(real - mjcf) <= TOL_DEG
        ok_mesh = mesh is not None and abs(real - mesh) <= TOL_DEG
        rows.append({"joint": joint, "real_deg": real, "mjcf_deg": mjcf, "mesh_deg": mesh,
                     "far_is_interference": bool(d.get("far_is_interference")), "span_source": d.get("span_source", "motor"),
                     "real_minus_mjcf_deg": real - mjcf,
                     "real_minus_mesh_deg": None if mesh is None else real - mesh,
                     "ok": ok_mjcf or ok_mesh, "trials": d.get("n_trials", len(d.get("trials", []))), "file": name})
    return rows


def repeat_rows(found):
    rows = []
    for joint in sorted(found):
        name, d = found[joint]
        std = d["std_deg"]
        rows.append({"joint": joint, "trials": d.get("n_trials", len(d.get("trials", []))), "enc_ref_std_deg": std,
                     "contact_std_deg": d.get("fine_std_deg"), "mean_press_deg": d.get("mean_press_deg"),
                     "enc_ref": d.get("enc_ref"), "diff_to_saved_deg": d.get("diff_to_saved_deg"),
                     "verdict": "좋음" if std <= STD_GOOD_DEG else ("보통" if std <= STD_BAD_DEG else "나쁨(저장 거부)"),
                     "file": name})
    return rows


def svg_chart(rows):
    left, right, top, bottom = 70, 20, 62, 120
    group_w = 128
    width = left + right + group_w * max(len(rows), 1)
    height = 440
    plot_h = height - top - bottom
    vals = [v for r in rows for v in (r["real_deg"], r["mjcf_deg"], r["mesh_deg"]) if v is not None]
    vmax = max([*vals, 1.0])
    step = 10 if vmax <= 100 else 20
    top_v = (int(vmax / step) + 1) * step

    def y(v):
        return top + plot_h * (1 - v / top_v)

    out = [(f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}" '
            f'font-family="Segoe UI, Malgun Gothic, sans-serif" font-size="12">'),
           f'<rect width="{width}" height="{height}" fill="#ffffff"/>',
           f'<text x="{left}" y="22" font-size="15" font-weight="600" fill="{TEXT}">가동 폭: 실제 vs 모델(MJCF) vs 메쉬 기구 (관절 도)</text>']
    for k, (color, label) in enumerate(((REAL_COLOR, "실제 (스토퍼 사이)"), (MJCF_COLOR, "모델 (MJCF 한계)"),
                                        (MESH_COLOR, "메쉬 기구 (충돌 검사)"))):
        x = left + k * 170
        out += [f'<rect x="{x}" y="32" width="12" height="12" fill="{color}"/>',
                f'<text x="{x + 18}" y="43" fill="{TEXT}">{label}</text>']
    v = 0
    while v <= top_v:
        out += [f'<line x1="{left}" y1="{y(v):.1f}" x2="{width - right}" y2="{y(v):.1f}" stroke="{GRID}"/>',
                f'<text x="{left - 8}" y="{y(v) + 4:.1f}" text-anchor="end" fill="{TEXT}">{v}</text>']
        v += step
    bw = 28
    for i, r in enumerate(rows):
        gx = left + group_w * i + 8
        for k, (val, color) in enumerate(((r["real_deg"], REAL_COLOR), (r["mjcf_deg"], MJCF_COLOR), (r["mesh_deg"], MESH_COLOR))):
            x = gx + k * (bw + 2)
            if val is None:
                out.append(f'<text x="{x + bw / 2}" y="{y(0) - 6:.1f}" text-anchor="middle" fill="{TEXT}" font-size="10">자료</text>')
                out.append(f'<text x="{x + bw / 2}" y="{y(0) + 6:.1f}" text-anchor="middle" fill="{TEXT}" font-size="10">없음</text>')
                continue
            out.append(f'<rect x="{x}" y="{y(val):.1f}" width="{bw}" height="{y(0) - y(val):.1f}" fill="{color}" rx="3">'
                       f'<title>{escape(r["joint"])}: {val:.2f}°</title></rect>')
            out.append(f'<text x="{x + bw / 2}" y="{y(val) - 4:.1f}" text-anchor="middle" fill="{TEXT}" font-size="11">{val:.1f}</text>')
        cx = gx + 1.5 * bw + 2
        color = OK_COLOR if r["ok"] else BAD_COLOR
        verdict = "OK" if r["ok"] else ("부품 간섭" if r["far_is_interference"] else "확인 필요")
        mesh_txt = "메쉬 -" if r["real_minus_mesh_deg"] is None else f'메쉬 {r["real_minus_mesh_deg"]:+.1f}°'
        out += [f'<text x="{cx}" y="{height - 86}" text-anchor="middle" fill="{TEXT}">{escape(r["joint"].replace("_", " "))}</text>',
                f'<text x="{cx}" y="{height - 68}" text-anchor="middle" fill="{TEXT}" font-size="11">MJCF {r["real_minus_mjcf_deg"]:+.1f}°</text>',
                f'<text x="{cx}" y="{height - 54}" text-anchor="middle" fill="{TEXT}" font-size="11">{mesh_txt}</text>',
                (f'<text x="{cx}" y="{height - 36}" text-anchor="middle" fill="{color}" font-weight="600">'
                 f'{verdict}</text>')]
    out.append(f'<text x="{left}" y="{height - 12}" fill="{TEXT}" font-size="11">차이 = 실제 − 모델. 둘 중 하나와 ±{TOL_DEG:g}° 안이면 OK. '
               f'폭이 맞아도 스토퍼의 절대 위치가 같다는 증명은 아닙니다.</text>')
    out.append("</svg>")
    return "\n".join(out)


def write_csv(path, rows):
    with Path(path).open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def fmt(v, spec=".3f"):
    return "-" if v is None else format(v, spec)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log_dir", default=str(LOG_DIR))
    ap.add_argument("--summary", default=None, help="확정본 summary.json (기본 <log_dir>/summary.json, 있으면 이것만 읽는다)")
    ap.add_argument("--from_logs", action="store_true", help="확정본 대신 log_dir의 시각 로그 중 관절별 가장 최근 것을 읽는다")
    ap.add_argument("--out", default=None, help="SVG 경로 (기본: <log_dir>/range_report.svg)")
    args = ap.parse_args()
    out = Path(args.out) if args.out else Path(args.log_dir) / "range_report.svg"
    out.parent.mkdir(parents=True, exist_ok=True)

    summary = Path(args.summary) if args.summary else Path(args.log_dir) / "summary.json"
    use_summary = summary.exists() and not args.from_logs
    if use_summary:
        load = lambda need=None: summary_by_joint(summary, need)
        print(f"읽는 곳: 확정본 {summary} (--save로 저장한 관절만)\n")
    else:
        load = lambda need=None: latest_by_joint(args.log_dir, need)
        print(f"읽는 곳: 시각 로그 {args.log_dir} (관절별 가장 최근, 확정본 없음 또는 --from_logs)\n")
    every = load()
    if not every:
        sys.exit("읽을 시험 결과가 없습니다. auto_zero.py로 --save까지 먼저 재세요." if use_summary else f"{args.log_dir}에 시험 로그(JSON)가 없습니다. auto_zero.py로 먼저 재세요.")
    rep = repeat_rows(every)
    print("== 스토퍼 위치 재현성 (관절별 가장 최근 시험) ==")
    print(f"{'관절':<20} {'횟수':>4} {'enc_ref 표준편차[deg]':>22} {'접촉위치 표준편차[deg]':>22} {'평균 눌림[deg]':>14}  판정")
    for r in rep:
        print(f"{r['joint']:<20} {r['trials']:>4} {r['enc_ref_std_deg']:>22.3f} {fmt(r['contact_std_deg']):>22} "
              f"{fmt(r['mean_press_deg']):>14}  {r['verdict']}")
    write_csv(out.with_name("repeatability.csv"), rep)
    print(f"표: {out.with_name('repeatability.csv')}\n")

    spans = load("span_deg")
    if not spans:
        print("가동 폭(--span) 시험이 있는 관절이 없습니다. 그래프는 만들지 않았습니다.")
        return
    rows = range_rows(spans)
    out.write_text(svg_chart(rows), encoding="utf-8")
    write_csv(out.with_suffix(".csv"), rows)
    print("== 가동 폭 (실제 vs MJCF vs 메쉬) ==")
    print(f"{'관절':<20} {'실제[deg]':>10} {'MJCF[deg]':>10} {'메쉬[deg]':>10} {'실제-MJCF':>10} {'실제-메쉬':>10}  판정")
    for r in rows:
        print(f"{r['joint']:<20} {r['real_deg']:>10.2f} {r['mjcf_deg']:>10.2f} {fmt(r['mesh_deg'], '.2f'):>10} "
              f"{r['real_minus_mjcf_deg']:>+10.2f} {fmt(r['real_minus_mesh_deg'], '+.2f'):>10}  {'OK' if r['ok'] else ('간섭' if r['far_is_interference'] else '확인 필요')}")
    print(f"\n그래프: {out}\n표: {out.with_suffix('.csv')}")


if __name__ == "__main__":
    main()
