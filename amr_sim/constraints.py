"""현실적 제약조건 (기말 최종 실험) — 방해요소 플러그인.

세 그룹을 같은 계획(seed 고정)으로 CASE1·CASE2 에 똑같이 넣는다. 차이는 '복구의 지능'뿐이다.
  sim.smart == False (CASE1): 단순 대기 · 스킵 · 기본 재할당
  sim.smart == True  (CASE2): 보류 + 즉시 다른 작업 · OR-Tools 동적 재배차 · Cooperative A* 재경로 · 미착수 작업 재배정
감지·안전정지·기록 동기화는 두 CASE 동일.

① 정보·데이터 오류 (info)
  RFID 잘못된 태그 : 입고 작업 3% — RFID 판독 ID ≠ 입고예정 ID → 작업자 확인 5~15초로 정정
      CASE1: AMR 가 RFID 구역에서 확인이 끝날 때까지 대기 (RFID 구역 점유)
      CASE2: 토트를 RFID 보류 버퍼에 내려놓고(3초) 즉시 다른 작업 → 정정 후 입고 작업 재배정
  재고 불일치     : 출고 작업 3% — 실물 확인 시 WMS 수량 ≠ 실제 (그중 30% 는 실제 0 = 결품)
      → 작업자 실사 20~60초로 WMS 정정 → 수량>0 이면 재개, 0 이면 주문 취소
      CASE1: AMR 가 랙 앞에서 실사 끝까지 대기 후 재개/스킵
      CASE2: 작업 보류 + AMR 즉시 다른 작업 → 정정 후 재배정(또는 취소)
      WMS 오류는 주문 접수 시점부터 정정될 때까지 존재 (재고 일치율에 반영)
② AMR 운행 장애 (amr)
  위치 인식 오류 3회 : 주행 중 오차 0.5m 초과 → 안전정지 → 재위치 10~30초 → 재개
      CASE1: 같은 경로로 재개 / CASE2: Cooperative A* 재계획, 20초 이상이면 미착수 작업 재배정
  통로 장애물 3회   : 길목 차단, 지속 60·180·300초 중 랜덤 (AMR 는 지속시간을 모름)
      감지 즉시 A* 우회(두 CASE) → 우회로 없으면 ~60초 정지 대기,
      60~180초: CASE2 는 그 작업 보류 + 접근 가능한 작업 먼저 / CASE1 계속 대기,
      180초~: CASE2 는 미착수 작업을 다른 AMR 에 재배정 / CASE1 계속 대기
③ 실시간 운영 변동 (realtime)
  긴급 출고 10건 : 시작 30분 시점 추가, 접수 후 15분 내 완료 필요
      CASE1: 대기열 맨 앞 삽입 / CASE2: 미착수 작업과 함께 OR-Tools 재최적화 (긴급 가중치)
  AMR–WMS 통신 두절 4회 : 작업 중, 상태신호 3초 무응답 → 안전정지 + 신규 배정 제외 (지속 30~120초, 가정값)
      CASE1: 복구 후 재개 / CASE2: 30초 이상이면 미착수 작업 다른 AMR 재배정
"""
from __future__ import annotations

import random

from . import params as P
from .disturbances import Disturbance
from .jobs import ITEMS, Order, Task
from .layout import RACKS
from .metrics import OrderRecord

T = P.ticks

# ---- 가정값 (실제 운영 데이터가 생기면 교체)
WRONG_TAG_RATE = 0.03
WRONG_TAG_FIX = (5.0, 15.0)
QTY_MISMATCH_RATE = 0.03
STOCKOUT_SHARE = 0.30            # 재고 불일치 중 실제 수량 0(결품) 비율
COUNT_TIME = (20.0, 60.0)
HOLD_DROP = 3.0                  # CASE2 RFID 보류 버퍼에 토트 내려놓기
LOC_TIMES = (2400.0, 6000.0, 9600.0)
LOC_RELOC = (10.0, 30.0)
LOC_REASSIGN_AFTER = 20.0
OBSTACLES = [   # (발생 시각 s, 이름, 막는 칸)
    (3000.0, "C-D 사이 세로통로", ((17, 13), (18, 13))),
    (7200.0, "좁은 통로(출고 길목)", ((15, 2),)),
    (10800.0, "H랙 앞 통로", ((13, 9), (14, 9), (15, 9), (16, 9))),
]
OBSTACLE_DURATIONS = (60.0, 180.0, 300.0)
URGENT_TIME, URGENT_COUNT, URGENT_DEADLINE = 1800.0, 10, 900.0
COMM_TIMES = (4200.0, 8400.0, 12000.0, 15600.0)
COMM_DETECT = 3.0
COMM_DURATION = (30.0, 120.0)
COMM_REASSIGN_AFTER = 30.0
SNAPSHOT_EVERY = 60.0


class ConstraintPlan:
    """두 CASE 에 똑같이 쓰는 방해요소 계획 (seed 고정)."""

    def __init__(self, orders, seed: int = P.SEED):
        rng = random.Random(seed + 10)
        self.wrong_tag = {}      # job_id → 작업자 확인 tick
        self.qty_mismatch = {}   # job_id → (실사 tick, 결품 여부)
        for o in orders:
            if rng.random() < WRONG_TAG_RATE:
                self.wrong_tag[o.job_id] = T(rng.uniform(*WRONG_TAG_FIX))
        for o in orders:
            if rng.random() < QTY_MISMATCH_RATE:
                self.qty_mismatch[o.job_id] = (T(rng.uniform(*COUNT_TIME)), rng.random() < STOCKOUT_SHARE)
        self.loc = [(T(t), i % P.AMR_COUNT, T(rng.uniform(*LOC_RELOC))) for i, t in enumerate(LOC_TIMES)]
        self.obstacles = [(T(t), name, cells, T(rng.choice(OBSTACLE_DURATIONS))) for t, name, cells in OBSTACLES]
        self.comm = [(T(t), (i + 1) % P.AMR_COUNT, T(rng.uniform(*COMM_DURATION))) for i, t in enumerate(COMM_TIMES)]
        racks = list(RACKS)
        self.urgent = []
        for k in range(URGENT_COUNT):
            r = rng.choice(racks)
            self.urgent.append(Order(9001 + k, r, rng.choice(ITEMS[r]), URGENT_TIME, False, 0.0, 0.0, 0.0,
                                     round(P.jitter(rng, P.AMR_PICK), 1), round(P.jitter(rng, P.AMR_UNLOAD), 1),
                                     "OK", urgent=True))


class RealisticConstraints(Disturbance):
    name = "현실적 제약"

    def __init__(self, plan: ConstraintPlan, info=False, amr=False, realtime=False):
        self.plan, self.info, self.amr_on, self.realtime = plan, info, amr, realtime
        self.events: list[dict] = []          # 장애 1건 = 1행 (STEP 2 관찰)
        self.stops: dict[int, dict] = {}      # AMR idx → 진행 중 안전정지
        self.pending: list = []               # (tick, 함수) 작업자 정정 완료 예약
        self.handled: set = set()
        self.active_qty = set()               # 아직 정정되지 않은 재고 수량 오류 (job_id)
        self.tag_pending = 0                  # 정정 대기 중인 잘못된 입고 등록
        self.injected = self.recovered = 0    # ① 데이터 오류 발생·복구 수
        self.timeline: list = []
        self.loc_todo = list(plan.loc) if amr else []
        self.obs_todo = list(plan.obstacles) if amr else []
        self.comm_todo = list(plan.comm) if realtime else []
        self.obs_active: dict = {}
        self.urgent_done = not realtime

    # ------------------------------------------------------------ 공통
    def ev(self, kind, **kw):
        e = {"id": len(self.events) + 1, "유형": kind, "발생(s)": round(self.sim.now * P.TICK, 1), "AMR": "", "주문": "",
             "대응": "", "복구(s)": "", "복구 소요(s)": "", "작업자 개입": 0, "작업자 시간(s)": 0.0,
             "재배정": 0, "보류": 0, "결과": "", "비고": ""}
        e.update(kw)
        self.events.append(e)
        return e

    def done(self, e, result, **kw):
        e["복구(s)"] = round(self.sim.now * P.TICK, 1)
        e["복구 소요(s)"] = round(e["복구(s)"] - e["발생(s)"], 1)
        e["결과"] = result
        e.update(kw)

    def worker(self, e, ticks):
        e["작업자 개입"] += 1
        e["작업자 시간(s)"] = round(e["작업자 시간(s)"] + ticks * P.TICK, 1)
        self.sim.worker_ticks["장애 대응"] = self.sim.worker_ticks.get("장애 대응", 0) + ticks

    def amr_available(self, sim, a) -> bool:
        st = self.stops.get(a.idx)
        return st is None or sim.now >= st["until"] or sim.now < st["from"]

    def amr_can_move(self, sim, a) -> bool:
        return self.amr_available(sim, a)

    def stop_amr(self, a, frm, until, e, reassign_after):
        self.stops[a.idx] = {"from": frm, "until": until, "ev": e, "after": reassign_after, "released": False}

    # ------------------------------------------------------------ 매 tick
    def on_tick(self, sim):
        now = sim.now
        for item in [p for p in self.pending if p[0] <= now]:
            self.pending.remove(item)
            item[1]()
        if not self.urgent_done and now >= T(URGENT_TIME):
            self.urgent_done = True
            self.add_urgent(sim)
        for item in [x for x in self.loc_todo if now >= x[0]]:
            t0, idx, dur = item
            a = sim.amrs[idx]
            if a.next_cell is None or not self.amr_available(sim, a):    # 주행 중일 때 발생
                continue
            self.loc_todo.remove(item)
            e = self.ev("② 위치 인식 오류", AMR=a.name, 주문=a.job.order_id if a.job else "",
                        대응="안전정지 → 재위치" + (" → Cooperative A* 재계획" if sim.smart else " → 같은 경로 재개"),
                        비고=f"재위치 {dur * P.TICK:.1f}초")
            sim.fault_start(a)
            self.stop_amr(a, now, now + dur, e, T(LOC_REASSIGN_AFTER))
        for item in [x for x in self.comm_todo if now >= x[0]]:
            t0, idx, dur = item
            a = sim.amrs[idx]
            if a.job is None or not self.amr_available(sim, a):           # 작업 중일 때 발생
                continue
            self.comm_todo.remove(item)
            d = T(COMM_DETECT)
            e = self.ev("③ 통신 두절", AMR=a.name, 주문=a.job.order_id,
                        대응="3초 무응답 감지 → 안전정지·신규배정 제외" + (" → 길어지면 미착수 작업 재배정" if sim.smart else " → 복구 후 재개"),
                        비고=f"두절 {dur * P.TICK:.1f}초")
            self.stop_amr(a, now + d, now + d + dur, e, T(COMM_REASSIGN_AFTER))
        for idx, st in list(self.stops.items()):
            a = sim.amrs[idx]
            if now == st["from"] and st["ev"]["유형"].startswith("③"):
                sim.fault_start(a)
            if st["from"] <= now < st["until"]:
                if (sim.smart and not st["released"] and now - st["from"] >= st["after"] and sim.is_unstarted(a)):
                    st["released"] = True
                    sim.release_task(a, "정지 장기화")
                    st["ev"]["재배정"] += 1
                    st["ev"]["대응"] += " (재배정 실행)"
            elif now >= st["until"]:
                del self.stops[idx]
                a.retry_at = now
                sim.dirty = True
                self.done(st["ev"], "재개")
        for item in [x for x in self.obs_todo if now >= x[0]]:
            t0, name, cells, dur = item
            if any(c in sim.occupied for c in cells):
                continue
            self.obs_todo.remove(item)
            extra, detoured = sim.place_obstacle(cells, name)
            e = self.ev("② 통로 장애물", 대응="감지 즉시 A* 우회 시도", 비고=f"{name}, 지속 {dur * P.TICK:.0f}초",
                        우회_AMR=" ".join(detoured), 우회_추가거리_m=extra, 최고단계="① 우회 또는 60초 이내 대기", _stage=1)
            self.obs_active[name] = {"cells": cells, "until": now + dur, "ev": e, "start": now, "stage": 0}
        for name, ob in list(self.obs_active.items()):
            if now >= ob["until"]:
                sim.remove_obstacle(ob["cells"], name)
                self.worker(ob["ev"], 0)
                self.done(ob["ev"], "장애물 제거·경로 재확보")
                del self.obs_active[name]
        if self.obs_active:
            self.obstacle_staging(sim)
        if now % T(SNAPSHOT_EVERY) == 0:
            self.timeline.append((round(now * P.TICK, 1), self.accuracy(sim)))

    def obstacle_staging(self, sim):
        """우회로가 없을 때 경과 시간에 따른 단계적 대응."""
        e = next(iter(self.obs_active.values()))["ev"]
        for a in sim.amrs:
            if a.unreach_since is None or a.job is None:
                continue
            waited = sim.now - a.unreach_since
            if waited >= T(180):
                lvl, stage = 3, "③ 장시간: " + ("미착수 작업 다른 AMR 재배정" if sim.smart else "계속 대기")
            elif waited >= T(60):
                lvl, stage = 2, "② 장기화: " + ("작업 보류 + 접근 가능한 작업 먼저" if sim.smart else "계속 대기")
            else:
                continue
            if e["_stage"] < lvl:
                e["_stage"], e["최고단계"] = lvl, stage
            if sim.smart and waited >= T(60) and sim.is_unstarted(a):
                sim.release_task(a, "장애물로 접근 불가")
                a.unreach_since = None
                e["보류"] += 1
                e["재배정"] += 1

    # ------------------------------------------------------------ ③ 긴급 주문
    def add_urgent(self, sim):
        e = self.ev("③ 긴급 출고", 주문=f"{self.plan.urgent[0].order_id}~{self.plan.urgent[-1].order_id}",
                    대응="대기열 맨 앞 삽입" if not sim.smart else "미착수 작업과 함께 OR-Tools 재최적화(긴급 가중치)",
                    비고=f"{URGENT_COUNT}건, 접수 후 {URGENT_DEADLINE / 60:.0f}분 내 완료 필요")
        self.urgent_ev = e
        for o in self.plan.urgent:
            rec = OrderRecord(o.job_id, o.order_id, o.rack, sim.now)
            rec.urgent = True
            sim.records[o.job_id] = rec
            sim.extra_orders += 1
            sim.add_task(Task(o, "OUT", sim.now))

    # ------------------------------------------------------------ ① RFID 잘못된 태그
    def on_rfid(self, sim, a, task) -> bool:
        o = task.order
        if not self.info or o.job_id not in self.plan.wrong_tag or o.job_id in self.handled:
            return False
        self.handled.add(o.job_id)
        fix = self.plan.wrong_tag[o.job_id]
        self.injected += 1
        self.tag_pending += 1
        sim.rfid[o.rfid] += 1
        base = [("RFID", T(P.RFID_READ))]
        if o.rfid == "FAIL":
            sim.rfid_interventions += 1
            sim.worker_ticks["RFID 오류"] += T(P.WORKER_INTERVENTION)
            base.append(("HELP", T(P.WORKER_INTERVENTION)))
        e = self.ev("① RFID 잘못된 태그", AMR=a.name, 주문=o.order_id)
        self.worker(e, fix)
        if not sim.smart:
            e["대응"] = "RFID 구역에서 작업자 확인까지 대기 후 진행"

            def after(a_):
                self.tag_pending -= 1
                self.recovered += 1
                self.done(e, "정정 후 진행")
                sim.after_rfid(a_)
            sim.run_tasks(a, "AT_RFID", base + [("TAGFIX", fix)], after)
        else:
            e["대응"] = "보류 버퍼에 내려놓고 즉시 다른 작업 → 정정 후 재배정"
            e["보류"] = 1

            def after(a_):
                t = a_.job
                t.resume = "RFID_HELD"
                t.held += 1
                if a_.rec is not None:
                    a_.rec.held += 1
                sim.release_task(a_, "RFID 불일치 보류", hold_until=sim.now + fix)
                e["재배정"] += 1

                def fixed():
                    self.tag_pending -= 1
                    self.recovered += 1
                    self.done(e, "정정 → 재배정 가능")
                self.pending.append((sim.now + fix, fixed))
            sim.run_tasks(a, "AT_RFID", base + [("DROP", T(HOLD_DROP))], after)
        return True

    # ------------------------------------------------------------ ① 재고 불일치
    def on_pick(self, sim, a, task) -> bool:
        o = task.order
        if not self.info or o.job_id not in self.plan.qty_mismatch or o.job_id in self.handled:
            return False
        self.handled.add(o.job_id)
        count, stockout = self.plan.qty_mismatch[o.job_id]
        self.injected += 1
        e = self.ev("① 재고 불일치", AMR=a.name, 주문=o.order_id, 비고="결품(실제 0)" if stockout else "수량 차이(>0)")
        self.worker(e, count)

        def correct():
            self.active_qty.discard(o.job_id)
            self.recovered += 1

        if not sim.smart:
            e["대응"] = "랙 앞에서 실사 끝까지 대기 → " + ("스킵(주문 취소)" if stockout else "재개")

            def after(a_):
                correct()
                if stockout:
                    sim.inventory.lose(o.rack, a_.slots[1])
                    a_.rec.status = "취소"
                    sim.cancel_order(task, "결품")
                    self.done(e, "결품 → 주문 취소")
                    sim.finish_task(a_)
                else:
                    self.done(e, "정정 후 재개")
                    sim.run_tasks(a_, "AT_PICK", [("PICK", T(o.t_pick)), ("WMS", T(P.RFID_WMS))], sim.after_pick)
            sim.run_tasks(a, "AT_PICK", [("COUNT", count)], after)
        else:
            e["대응"] = "작업 보류 + AMR 즉시 다른 작업 → 실사 정정 후 " + ("주문 취소" if stockout else "재배정")
            e["보류"] = 1
            task.held += 1
            if a.rec is not None:
                a.rec.held += 1
            sim.release_task(a, "재고 불일치 보류", hold_until=sim.now + count)
            e["재배정"] = 0 if stockout else 1

            def fixed():
                correct()
                if stockout:
                    if task in sim.queue:
                        sim.queue.remove(task)
                    sim.inventory.lose(o.rack, None)
                    sim.cancel_order(task, "결품")
                    self.done(e, "결품 → 주문 취소")
                else:
                    self.done(e, "정정 → 재배정")
            self.pending.append((sim.now + count, fixed))
        return True

    # ------------------------------------------------------------ 재고 일치율
    def accuracy(self, sim) -> float:
        """재고 일치율 = WMS 와 실제가 일치하는 항목 / 전체 항목 × 100.
        항목 = 보관 슬롯(실물·WMS 어느 쪽이든 기록된 것) + 정정 대기 중인 잘못된 입고 등록.
        불일치 = 슬롯 기록 불일치 + 접수됐지만 아직 정정 안 된 재고 수량 오류 + 잘못된 입고 등록."""
        if self.info:
            for jid in self.plan.qty_mismatch:      # 접수된 주문의 WMS 수량 오류는 정정 전까지 존재
                if jid in sim.records and jid not in self.handled:
                    self.active_qty.add(jid)
        items, match = sim.inventory.snapshot_counts()
        total = items + self.tag_pending
        good = max(0, match - len(self.active_qty))
        return 100.0 * good / total if total else 100.0

    def report(self) -> dict:
        tl = [v for _, v in self.timeline] or [100.0]
        final = self.accuracy(self.sim)
        return {
            "재고 일치율 최저(%)": min(tl + [final]),
            "재고 일치율 최종(%)": final,
            "데이터 오류 발생": self.injected,
            "데이터 오류 복구": self.recovered,
            "오류 복구율(%)": 100.0 * self.recovered / self.injected if self.injected else 100.0,
            "장애 이벤트 수": len(self.events),
            "장애 대응 재배정": sum(e["재배정"] for e in self.events),
            "장애 대응 보류": sum(e["보류"] for e in self.events),
            "장애 대응 작업자 개입 횟수": sum(e["작업자 개입"] for e in self.events),
            "장애 대응 작업자 시간(s)": sum(e["작업자 시간(s)"] for e in self.events),
            "우회 추가 거리(m)": sum(e.get("우회_추가거리_m", 0) for e in self.events),
        }
