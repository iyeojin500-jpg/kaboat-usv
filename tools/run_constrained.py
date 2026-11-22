"""[기말 최종] 현실적 제약조건 CASE1·CASE2 비교 실험.

  python tools/run_constrained.py                 # G1~G4 전부 (약 10분)
  python tools/run_constrained.py --only G1       # 한 시나리오만

이상적 환경 결과(results/)는 건드리지 않고, 비교 기준으로 읽기만 한다.
결과: results_constrained/G1_info_error, G2_amr_fault, G3_realtime, G4_combined, comparison.csv, summary.md
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))

from amr_sim import params as P  # noqa: E402
from amr_sim.cases import make_sim  # noqa: E402
from amr_sim.constraints import URGENT_DEADLINE, ConstraintPlan, RealisticConstraints  # noqa: E402
from amr_sim.jobs import generate_orders  # noqa: E402
from amr_sim.metrics import (save_amr_summary, save_collisions, save_events, save_order_log,  # noqa: E402
                             save_system_summary, sec)
from kpi_from_csv import case_kpis  # noqa: E402

SCENARIOS = [
    ("G1", "G1_info_error", "① 정보·데이터 오류", dict(info=True)),
    ("G2", "G2_amr_fault", "② AMR 운행 장애", dict(amr=True)),
    ("G3", "G3_realtime", "③ 실시간 운영 변동", dict(realtime=True)),
    ("G4", "G4_combined", "④ 복합 (①+②+③)", dict(info=True, amr=True, realtime=True)),
]
OUT = os.path.join(ROOT, "results_constrained")

# (KPI, 방향 -1 낮을수록 좋음 / +1 높을수록 좋음, 목표 하한, 목표 상한)
KPI = [
    ("완료율(%)", +1, None, None),
    ("작업 처리시간(평균, s)", -1, 20, 30),
    ("설비 가동률 — 실작업(%)", +1, 15, None),
    ("재고 일치율 최종(%)", +1, None, None),
    ("인력 의존도 — 충돌 해결 개입시간(s)", -1, 10, 15),
    ("주문 대응시간(평균, s)", -1, 25, None),
]


def improvement(b, a, d):
    if b in (None, 0):
        return None
    return (a - b) / b * 100 if d > 0 else (b - a) / b * 100


def degradation(ideal, v, d):
    """이상적 환경 대비 성능 저하(%) — 양수 = 나빠짐."""
    if ideal in (None, 0):
        return None
    return (ideal - v) / ideal * 100 if d > 0 else (v - ideal) / ideal * 100


def judge(name, imp, after, low, high):
    if name.startswith("재고"):
        return "달성" if after >= 98 else "미달"
    if name.startswith("완료율") or imp is None:
        return "-"
    if imp < low:
        return "미달"
    if high is not None and imp > high:
        return "초과 달성"
    return "달성"


def save_rows(path, rows):
    if not rows:
        rows = [{"없음": ""}]
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys and not k.startswith("_")]
    with open(path, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def case_metrics(res, cons, total_orders) -> dict:
    orders = res.orders
    done = [o for o in orders if o.complete > 0 and o.status != "취소"]
    rep = cons.report()
    urgent = [o for o in orders if o.urgent]
    ontime = [o for o in urgent if o.complete > 0 and sec(o.complete - o.release) <= URGENT_DEADLINE]
    k = res.kpis()
    return {
        "완료율(%)": 100.0 * len(done) / total_orders,
        "완료 주문": len(done), "취소 주문": sum(o.status == "취소" for o in orders), "전체 주문": total_orders,
        "작업 처리시간(평균, s)": k["작업 처리시간(평균, s)"],
        "설비 가동률 — 실작업(%)": k["설비 가동률 — 실작업(%)"],
        "재고 일치율 최저(%)": rep["재고 일치율 최저(%)"],
        "재고 일치율 최종(%)": rep["재고 일치율 최종(%)"],
        "오류 복구율(%)": rep["오류 복구율(%)"],
        "인력 의존도 — 충돌 해결 개입시간(s)": res.human_intervention_time,
        "충돌 건수": res.collision_count,
        "장애 대응 작업자 개입 횟수": rep["장애 대응 작업자 개입 횟수"],
        "장애 대응 작업자 시간(s)": rep["장애 대응 작업자 시간(s)"],
        "작업자 개입시간 합계(충돌+장애, s)": res.human_intervention_time + rep["장애 대응 작업자 시간(s)"],
        "주문 대응시간(평균, s)": k["주문 대응시간(평균, s)"],
        "완료시간(makespan, s)": res.makespan,
        "총 대기시간(s)": sec(sum(a.wait for a in res.amrs)),
        "장애 정지시간(s)": sec(sum(a.down for a in res.amrs)),
        "총 이동거리(m)": sum(a.distance for a in res.amrs),
        "우회 추가 거리(m)": rep["우회 추가 거리(m)"],
        "재배정(장애 대응)": rep["장애 대응 재배정"],
        "보류(장애 대응)": rep["장애 대응 보류"],
        "긴급 주문 납기(15분) 준수율(%)": 100.0 * len(ontime) / len(urgent) if urgent else None,
        "긴급 주문 평균 처리시간(s)": (sum(sec(o.complete - o.release) for o in urgent if o.complete > 0)
                                / max(1, sum(o.complete > 0 for o in urgent))) if urgent else None,
    }


def ideal_metrics():
    res = os.path.join(ROOT, "results")
    out = {}
    with open(os.path.join(res, "system_summary.csv"), encoding="utf-8-sig") as fh:
        sysrows = {r["CASE"]: r for r in csv.DictReader(fh)}
    for c in ("CASE1", "CASE2"):
        k = case_kpis(res, c)
        out[c] = {
            "완료율(%)": 100.0,
            "작업 처리시간(평균, s)": k["작업 처리시간(평균, s)"],
            "설비 가동률 — 실작업(%)": k["설비 가동률 — 실작업(%)"],
            "재고 일치율 최종(%)": float(sysrows[c].get("종료 시점 재고 정확도(%)") or 100.0),
            "인력 의존도 — 충돌 해결 개입시간(s)": k["인력 의존도 — 충돌 해결 개입시간(s)"],
            "주문 대응시간(평균, s)": k["주문 대응시간(평균, s)"],
            "완료시간(makespan, s)": k["_makespan"],
        }
    return out


def fmt(v):
    if v is None:
        return "-"
    return f"{v:,.1f}" if isinstance(v, float) else f"{v:,}" if isinstance(v, int) else str(v)


def md_table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    return "\n".join(out + ["| " + " | ".join(str(c) for c in r) + " |" for r in rows])


def run_scenario(code, folder, title, flags, orders, plan):
    d = os.path.join(OUT, folder)
    os.makedirs(d, exist_ok=True)
    total = len(orders) + (len(plan.urgent) if flags.get("realtime") else 0)
    results, metrics = [], {}
    for case in ("CASE1", "CASE2"):
        cons = RealisticConstraints(plan, **flags)
        t0 = time.time()
        sim = make_sim(case, orders, disturbances=[cons])
        res = sim.run()
        for o in res.orders:
            o.status = o.status or ("완료" if o.complete > 0 else "미완료")
        print(f"  {code} {case}: {time.time() - t0:.0f}s, 완료 {sim.done}/{total}, 취소 {sim.canceled}", flush=True)
        c = case.lower()
        save_order_log(res, os.path.join(d, f"{c}_orders.csv"))
        save_amr_summary(res, os.path.join(d, f"{c}_amr.csv"))
        save_events(res, os.path.join(d, f"{c}_events.csv"))
        save_collisions(res, os.path.join(d, f"{c}_collisions.csv"))
        save_rows(os.path.join(d, f"{c}_disturbances.csv"), cons.events)
        save_rows(os.path.join(d, f"{c}_inventory_timeline.csv"),
                  [{"시각(s)": t, "재고 일치율(%)": round(v, 3)} for t, v in cons.timeline])
        results.append(res)
        metrics[case] = case_metrics(res, cons, total)
    save_system_summary(results, os.path.join(d, "system_summary.csv"))
    return metrics


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", nargs="*", help="G1 G2 G3 G4 중 일부만")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    orders = generate_orders(P.SEED)
    plan = ConstraintPlan(orders, P.SEED)
    ideal = ideal_metrics()
    rows, table = [], []
    for code, folder, title, flags in SCENARIOS:
        if a.only and code not in a.only:
            continue
        print(f"{code} {title}", flush=True)
        m = run_scenario(code, folder, title, flags, orders, plan)
        row = {"시나리오": f"{code} {title}"}
        for name, dirn, low, high in KPI:
            b, c2 = m["CASE1"][name], m["CASE2"][name]
            imp = improvement(b, c2, dirn)
            row[f"{name} CASE1"] = b
            row[f"{name} CASE2"] = c2
            row[f"{name} 개선율(%)"] = imp
            row[f"{name} CASE1 성능저하(%)"] = degradation(ideal["CASE1"][name], b, dirn)
            row[f"{name} CASE2 성능저하(%)"] = degradation(ideal["CASE2"][name], c2, dirn)
            row[f"{name} 판정(CASE2)"] = judge(name, imp, c2, low, high)
        for extra in ("재고 일치율 최저(%)", "오류 복구율(%)", "충돌 건수", "장애 대응 작업자 개입 횟수",
                      "장애 대응 작업자 시간(s)", "작업자 개입시간 합계(충돌+장애, s)", "완료시간(makespan, s)",
                      "총 대기시간(s)", "장애 정지시간(s)", "총 이동거리(m)", "우회 추가 거리(m)", "재배정(장애 대응)",
                      "보류(장애 대응)", "취소 주문", "긴급 주문 납기(15분) 준수율(%)", "긴급 주문 평균 처리시간(s)"):
            row[f"{extra} CASE1"] = m["CASE1"][extra]
            row[f"{extra} CASE2"] = m["CASE2"][extra]
        rows.append(row)
    for c in ("CASE1", "CASE2"):     # 이상적 환경 기준 행
        r = {"시나리오": f"이상적 환경 {c} (참고)"}
        for name, *_ in KPI:
            r[f"{name} {c}"] = ideal[c][name]
        rows.append(r)
    save_rows(os.path.join(OUT, "comparison.csv"), rows)

    # summary.md
    head = ["시나리오", "KPI", "CASE1", "CASE2", "개선율", "판정(CASE2)", "CASE1 저하", "CASE2 저하"]
    body = []
    for r in rows:
        if r["시나리오"].startswith("이상적"):
            continue
        for name, *_ in KPI:
            body.append([r["시나리오"], name, fmt(r[f"{name} CASE1"]), fmt(r[f"{name} CASE2"]),
                         "-" if r[f"{name} 개선율(%)"] is None else f"{r[f'{name} 개선율(%)']:+.1f}%",
                         r[f"{name} 판정(CASE2)"],
                         "-" if r[f"{name} CASE1 성능저하(%)"] is None else f"{r[f'{name} CASE1 성능저하(%)']:+.1f}%",
                         "-" if r[f"{name} CASE2 성능저하(%)"] is None else f"{r[f'{name} CASE2 성능저하(%)']:+.1f}%"])
    ideal_rows = [[c] + [fmt(ideal[c][n]) for n, *_ in KPI] for c in ("CASE1", "CASE2")]
    text = "\n".join(["# 현실적 제약조건 CASE1·CASE2 비교 (seed 42)", "",
                      "개선율 = CASE1 → CASE2 (양수 = CASE2 가 좋음). 성능 저하 = 이상적 환경 같은 CASE 대비 (양수 = 나빠짐).",
                      "판정은 CASE2 기준 기업 목표 (처리시간 20~30%, 가동률 15%, 재고 98% 이상, 인력 10~15%, 대응 25%).", "",
                      md_table(head, body), "", "## 이상적 환경 (기준)", "",
                      md_table(["CASE"] + [n for n, *_ in KPI], ideal_rows), ""])
    open(os.path.join(OUT, "summary.md"), "w", encoding="utf-8").write(text)
    print(text)


if __name__ == "__main__":
    main()
