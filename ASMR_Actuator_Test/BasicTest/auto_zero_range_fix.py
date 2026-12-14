"""가동 범위의 실측-모델 차이의 절반만큼 영점 스토퍼 각도를 바깥으로 옮겨서 영점 기준(enc_ref)을 다시 계산한다 (장치 없이 파일만 다룬다).

생각: 실물의 가동 폭 W가 모델 폭 M보다 넓으면 그 차이 W-M가 양쪽 끝에 절반씩 있다고 본다. 그러면 영점 스토퍼의 실제 각도는
모델의 한계에서 (W-M)/2만큼 바깥이다 (hi 스토퍼는 +, lo 스토퍼는 -). auto_zero.py는 스토퍼를 모델 한계 각도로 가정하고 enc_ref를
계산했으므로, 그 차이만큼 enc_ref를 고친다:

    스토퍼 실제 각도 q' = 모델의 영점 쪽 한계 + (+1: hi, -1: lo) x (W - M) / 2
    enc_ref' = enc_ref(측정 때 쓴 스토퍼 각도) - 부호 x (q' - 측정 때 쓴 스토퍼 각도) x (1 turn / 24°)

  python ASMR_Actuator_Test/BasicTest/auto_zero_range_fix.py                # 계산만 하고 표로 보여 준다 (파일은 안 바뀐다)
  python ASMR_Actuator_Test/BasicTest/auto_zero_range_fix.py --write        # calibration.json과 summary.json에 반영
  python ASMR_Actuator_Test/BasicTest/auto_zero_range_fix.py --write --skip right_hip_roll right_ankle_roll   # 이 관절들은 그대로
  python ASMR_Actuator_Test/BasicTest/auto_zero_range_fix.py --write --undo # 측정 그대로의 enc_ref로 되돌린다

여러 번 실행해도 결과는 같다: 측정 그대로의 enc_ref는 summary.json에 enc_ref_raw로 남겨 두고 항상 그 값에서 계산한다.
가동 폭이 없는 관절(summary.json에 span_deg가 없는 것)은 건드리지 않는다. 반대쪽이 스토퍼가 아니라 부품 간섭인 관절
(far_is_interference)은 표에 간섭 표시를 하니 --skip으로 뺄지 판단한다.
auto_zero.py --save로 어떤 관절을 다시 재면 그 관절의 summary.json 항목은 새로 쓰이므로 이 스크립트를 다시 실행한다.
"""
import argparse
import datetime
import json
import math
import shutil
import sys
from pathlib import Path

import auto_zero as az

SUMMARY = az.LOG_DIR / "summary.json"
CORRECTION_KEYS = ("enc_ref_raw", "stop_deg_corrected", "range_half_diff_deg", "stop_shift_deg", "range_fixed_at")


def corrected(key, entry):
    """summary.json 항목 하나에서 보정된 영점 값들을 계산한다 (측정 그대로의 enc_ref는 enc_ref_raw에 있으면 그것을 쓴다)."""
    sign, lo, hi, _ = az.DRIVE[key]
    side = entry["stop_side"]
    model_near = hi if side == "hi" else lo
    half = (entry["span_deg"] - entry["model_span_deg"]) / 2.0
    target = model_near + (half if side == "hi" else -half)       # 스토퍼의 실제 각도
    used = entry["stop_deg_used"]                                 # enc_ref를 계산할 때 쓴 스토퍼 각도
    raw = entry.get("enc_ref_raw", entry["enc_ref"])
    shift = target - used
    new = (raw - sign * math.radians(shift) * az.TPR) % 1.0
    return {"raw": raw, "new": new, "half": half, "target": target, "used": used, "shift": shift, "side": side,
            "far": target - entry["span_deg"] if side == "hi" else target + entry["span_deg"]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--summary", default=str(SUMMARY), help="summary.json 경로")
    ap.add_argument("--calib", default=str(az.CALIB), help="calibration.json 경로 (기본 legs/calibration.json)")
    ap.add_argument("--skip", nargs="*", default=[], help="보정하지 않을 관절 이름들 (예: right_hip_roll)")
    ap.add_argument("--write", action="store_true", help="결과를 calibration.json과 summary.json에 쓴다 (없으면 계산만)")
    ap.add_argument("--undo", action="store_true", help="enc_ref_raw로 되돌린다")
    args = ap.parse_args()

    summary_path, calib_path = Path(args.summary), Path(args.calib)
    if not summary_path.exists():
        sys.exit(f"{summary_path}가 없습니다.")
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    calib = json.loads(calib_path.read_text()) if calib_path.exists() else {}
    unknown = [k for k in args.skip if k not in summary]
    if unknown:
        sys.exit(f"summary.json에 없는 관절: {unknown}")

    print(f"{'관절':<18}{'쪽':>3}{'폭 W':>8}{'모델 M':>8}{'(W-M)/2':>9}{'스토퍼 각도':>16}{'enc_ref 변화':>14}{'enc_ref':>20}  비고")
    todo = {}
    for key, e in summary.items():
        note = []
        if key in args.skip:
            print(f"{key:<18}  건너뜀 (--skip)")
            continue
        if args.undo:
            if "enc_ref_raw" in e:
                todo[key] = {"new": e["enc_ref_raw"]}
                print(f"{key:<18}  되돌림: enc_ref {e['enc_ref']:.6f} -> {e['enc_ref_raw']:.6f}")
            continue
        if e.get("span_deg") is None or e.get("model_span_deg") is None or e.get("enc_ref") is None or key not in az.DRIVE:
            print(f"{key:<18}  가동 폭이 없어서 그대로 둠")
            continue
        c = corrected(key, e)
        if e.get("far_is_interference"):
            note.append("반대쪽 간섭")
        if e.get("span_source") == "manual" or e.get("manual"):
            note.append("손으로 잰 폭")
        old_cal = calib.get(key, {}).get("enc_ref")
        if old_cal is None:
            note.append("calibration.json에 없음")
        elif min(abs(az.wrap_turn(old_cal - c["raw"])), abs(az.wrap_turn(old_cal - e["enc_ref"]))) * az.TURN_DEG > 0.05:
            note.append(f"calibration.json 값이 측정과 다름 ({old_cal:.6f})")
        todo[key] = c
        print(f"{key:<18}{c['side']:>3}{e['span_deg']:>8.2f}{e['model_span_deg']:>8.2f}{c['half']:>+9.2f}"
              f"{c['used']:>+8.2f}->{c['target']:>+7.2f}{c['shift']:>+13.2f}°  {c['raw']:.6f}->{c['new']:.6f}  {', '.join(note)}")

    if not args.write:
        print("\n계산만 했습니다. 반영하려면 --write를 붙이세요.")
        return
    if not todo:
        print("반영할 관절이 없습니다.")
        return
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    for p in (calib_path, summary_path):
        if p.exists():
            shutil.copy(p, p.with_name(f"{p.stem}_before_range_fix_{stamp}{p.suffix}"))
    for key, c in todo.items():
        e = summary[key]
        if args.undo:
            e["enc_ref"] = e.pop("enc_ref_raw")
            for k in CORRECTION_KEYS:
                e.pop(k, None)
            e["near_limit_deg"] = e["stop_deg_used"]
            e["far_limit_deg"] = e["stop_deg_used"] - e["span_deg"] if e["stop_side"] == "hi" else e["stop_deg_used"] + e["span_deg"]
        else:
            e.setdefault("enc_ref_raw", c["raw"])
            e.update({"enc_ref": round(c["new"], 7), "stop_deg_corrected": round(c["target"], 4), "range_half_diff_deg": round(c["half"], 4),
                      "stop_shift_deg": round(c["shift"], 4), "near_limit_deg": round(c["target"], 4), "far_limit_deg": round(c["far"], 4),
                      "range_fixed_at": datetime.datetime.now().astimezone().isoformat(timespec="seconds")})
        calib[key] = {"enc_ref": round(float(e["enc_ref"]), 6), "ref_pose": 0.0}
    summary_path.write_text(json.dumps(summary, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    calib_path.write_text(json.dumps(calib, indent=1) + "\n")
    print(f"\n반영했습니다: {calib_path}, {summary_path} (원래 파일은 *_before_range_fix_{stamp}.json으로 복사해 두었습니다)")


if __name__ == "__main__":
    main()
