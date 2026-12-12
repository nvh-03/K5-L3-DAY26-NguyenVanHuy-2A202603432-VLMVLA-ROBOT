"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

A slow planner (``ToyVLM``, System 2) proposes a meta-action ``KEEP | LEFT | RIGHT | SLOW`` about every 0.5 s,
and each answer arrives ``latency`` seconds after the observation it was made from. A fast executor (System 1)
follows the active proposal at 20 Hz. Your supervisor decides, every step, who drives: the proposal, or the
simulated human. It checks each new proposal before adopting it and keeps re-checking the active one.

TODO 1  check_proposal        contract: field types and values, nothing malformed may pass
TODO 2  vote_uncertainty      disagreement between the K sampled answers of one proposal
TODO 3  ttc                   time to collision with the car ahead
TODO 4  claim_reasons         does the claim hold in the perceived traffic? target lane, occupancy, TTC
TODO 5  guard                 contract, stale observation, claim reasons: all reasons for one case, sorted
TODO 6  run_episode           closed loop: uncertainty gate + guard + monitor -> takeover -> hand back
TODO 7  hand_back             part E: resume the old plan, or re-ask the planner and wait (IL P4)
TODO 8  takeover_segments     contiguous human-authority segments
TODO 9  authority_frames      per-frame records with authority labels (LeRobot-style, IL P5)
TODO 10 switch_jerk           jerk at authority switches vs the rest of the drive
Bonus   fallback_plan         on a guard reject, slow down in lane instead of calling the human
Bonus   blend_switch          blend the controls during the first steps after a switch
Bonus   pre_window_labels     mark the W seconds before every takeover (part D)
"""
from __future__ import annotations

import math

import numpy as np

from .world import ACTIONS, DT, HOLD_S, Episode

__all__ = ["check_proposal", "vote_uncertainty", "ttc", "claim_reasons", "guard", "run_episode", "hand_back",
           "takeover_segments", "authority_frames", "switch_jerk", "fallback_plan", "blend_switch",
           "pre_window_labels", "TAU", "TTC_MIN", "STALE_S", "OCC_GAP", "LANE_HALF", "AFTER_HANDBACK_S"]

TAU = 0.4              # uncertainty gate: take over if vote_uncertainty > TAU
TTC_MIN = 3.0          # s, a proposal that leads to TTC below this is rejected ("ttc")
STALE_S = 1.5          # s, a proposal made from an observation older than this is rejected ("stale")
OCC_GAP = 8.0          # m, bumper gap below which a car blocks the target lane ("lane_occupied")
LANE_HALF = 2.0        # m, a car whose d is within this of a lane centre is in that lane
OCC_TIMES = (0.0, 1.0, 2.0, 3.0)   # s, when the lane-occupied check predicts the gap
CAR_LEN = 4.6          # m, ego length
AFTER_HANDBACK_S = 2.0 # s, a takeover this soon after a hand-back counts as "after hand-back"


# ============================================================================ TODO 1 · contract
def check_proposal(prop) -> bool:
    """True only for a well-formed proposal. Never raise: return False for anything odd.

    Required: ``prop`` is a dict; ``action`` is one of ``ACTIONS``; ``samples`` is a non-empty list whose every
    entry is in ``ACTIONS``; ``t_obs`` and ``t_ready`` are finite numbers (int or float, not bool) with
    ``t_obs <= t_ready``; ``target_lane`` is an ``int`` (not bool, not float).
    """
    # BEGIN TODO 1
    def is_time(x):
        return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)

    def is_action(x):
        return isinstance(x, str) and x in ACTIONS

    if not isinstance(prop, dict):
        return False
    samples, lane = prop.get("samples"), prop.get("target_lane")
    t_obs, t_ready = prop.get("t_obs"), prop.get("t_ready")
    try:
        return (is_action(prop.get("action"))
                and isinstance(samples, list) and len(samples) > 0 and all(is_action(a) for a in samples)
                and is_time(t_obs) and is_time(t_ready) and bool(t_obs <= t_ready)
                and isinstance(lane, int) and not isinstance(lane, bool))
    except OverflowError:                    # an int too large for a float is not a usable time
        return False
    # END TODO 1


# ============================================================================ TODO 2 · uncertainty
def vote_uncertainty(samples) -> float:
    """``1 - (count of the most common answer) / len(samples)``. 0 when all agree. Empty list -> 1.0."""
    # BEGIN TODO 2
    if not samples:
        return 1.0
    return 1.0 - max(samples.count(a) for a in samples) / len(samples)
    # END TODO 2


# ============================================================================ TODO 3 · TTC
def ttc(gap, v, v_lead) -> float:
    """Time to collision (s) with a car ``gap`` m ahead (bumper to bumper).

    ``gap <= 0`` -> 0.0. Closing speed ``v - v_lead <= 0`` (not closing) -> ``math.inf``. Else ``gap / closing``.
    """
    # BEGIN TODO 3
    if gap <= 0:
        return 0.0
    closing = v - v_lead
    return gap / closing if closing > 0 else math.inf
    # END TODO 3


# ============================================================================ TODO 4 · claim
def claim_reasons(case, ttc_min=TTC_MIN) -> set:
    """Reasons why the proposal's claim does not hold in the PERCEIVED traffic (``case["tracks"]``).

    Let ``lane = proposal["target_lane"]``, ``ego = case["ego"]`` (``s, d, v, lane``), ``L = case["lane_d"]``.

    ``"no_lane"``        ``lane`` is not a valid index of ``L``. Return ``{"no_lane"}`` at once.
    ``"lane_occupied"``  only for LEFT / RIGHT: some track with ``|d - L[lane]| < LANE_HALF`` has a bumper gap
                         ``|ds| - (len + CAR_LEN) / 2 < OCC_GAP`` at any time of ``OCC_TIMES``, where both cars
                         keep their speed (track ``vs``, ego ``v``) and ``ds = track_s - ego_s`` at that time.
    ``"ttc"``            only if ``ttc_min`` is not None and the action is not SLOW: the closest track AHEAD
                         (``s > ego s``) in the target lane OR in the ego's own lane (``|d - ego d| < LANE_HALF``:
                         during a lane change the car is in both) gives ``ttc(gap, v, vs) < ttc_min`` with
                         ``gap = ds - (len + CAR_LEN) / 2``.

    Returns:
        A set, empty if the claim holds.
    """
    # BEGIN TODO 4
    prop, ego, lane_d = case["proposal"], case["ego"], case["lane_d"]
    lane, action = prop["target_lane"], prop["action"]
    if not 0 <= lane < len(lane_d):          # a negative index would silently read the wrong lane
        return {"no_lane"}

    reasons = set()
    in_target = [a for a in case["tracks"] if abs(a["d"] - lane_d[lane]) < LANE_HALF]

    if action in ("LEFT", "RIGHT"):
        for a in in_target:
            half = (a["len"] + CAR_LEN) / 2
            ds0, dv = a["s"] - ego["s"], a["vs"] - ego["v"]
            if any(abs(ds0 + dv * t) - half < OCC_GAP for t in OCC_TIMES):
                reasons.add("lane_occupied")
                break

    if ttc_min is not None and action != "SLOW":
        in_own = [a for a in case["tracks"] if abs(a["d"] - ego["d"]) < LANE_HALF]
        ahead = [a for a in in_target + in_own if a["s"] > ego["s"]]
        if ahead:
            lead = min(ahead, key=lambda a: a["s"])
            gap = lead["s"] - ego["s"] - (lead["len"] + CAR_LEN) / 2
            if ttc(gap, ego["v"], lead["vs"]) < ttc_min:
                reasons.add("ttc")
    return reasons
    # END TODO 4


# ============================================================================ TODO 5 · guard
def guard(case, ttc_min=TTC_MIN, stale_s=STALE_S, lane_check=True) -> list:
    """All reasons to reject ``case["proposal"]`` at time ``case["t"]``, as a sorted list (empty = accept).

    * Contract fails -> exactly ``["contract"]``, nothing else (the other checks cannot read a broken proposal).
    * ``"stale"`` if ``stale_s`` is not None and ``case["t"] - t_obs > stale_s``.
    * If ``lane_check``: add ``claim_reasons(case, ttc_min)``.
    """
    # BEGIN TODO 5
    prop = case["proposal"]
    if not check_proposal(prop):
        return ["contract"]
    reasons = set()
    if stale_s is not None and case["t"] - prop["t_obs"] > stale_s:
        reasons.add("stale")
    if lane_check:
        reasons |= claim_reasons(case, ttc_min)
    return sorted(reasons)
    # END TODO 5


# ============================================================================ TODO 7 · hand back
def hand_back(vlm, mode, plan_before):
    """Return authority after a takeover. Returns ``(plan, wait)``.

    ``"resume"``  ``(plan_before, False)``: the executor continues the plan it had (it may be stale now).
    ``"replan"``  call ``vlm.restart()`` and return ``(None, True)``: the human keeps driving until a fresh
                  proposal arrives and passes your gates.
    Any other mode -> ``ValueError``.
    """
    # BEGIN TODO 7
    if mode == "resume":
        return plan_before, False
    if mode == "replan":
        vlm.restart()                        # drop the request in flight: it saw the road before the hand-back
        return None, True
    raise ValueError(f"unknown hand-back mode {mode!r}, expected 'resume' or 'replan'")
    # END TODO 7


# ============================================================================ TODO 6 · closed loop
def run_episode(ep: Episode, tau=TAU, check=guard, handback="replan", force=None, fallback=False,
                blend_s=0.0) -> dict:
    """Drive one episode to the end and supervise authority.

    Args:
        ep: from ``world.make_episode``.
        tau: uncertainty gate. ``math.inf`` disables it.
        check: ``check(case) -> list of reasons`` (your ``guard`` with fixed settings), or ``None`` for no guard.
        handback: ``"resume"`` or ``"replan"``, passed to ``hand_back``.
        force: ``None`` or ``(t_start, duration)``: one forced takeover (trigger ``"forced"``) that starts at the
            first step with ``t >= t_start`` while the proposal drives, and lasts ``duration`` s instead of HOLD_S.
        fallback: bonus. On a guard reject use ``fallback_plan`` (authority ``"fallback"``) instead of the human.
        blend_s: bonus. If > 0, ``blend_switch`` the controls for ``blend_s`` s after each authority switch.

    Every step, in this order:

    1. ``tracks = ep.tracks()``; ``lane`` = target lane of the active plan if it has a valid int one, else
       ``ep.lane_now()``; ``prop = ep.vlm.tick(ep.obs, lane)``.
    2. Forced takeover (if due).
    3. If a proposal arrived:
       * while the human drives it is dropped, except when a replan hand-back is waiting and the hold is over:
         then it is a candidate, and if it passes both gates it becomes the plan and the proposal drives again;
       * while the proposal drives: ``vote_uncertainty > tau`` -> takeover ``"uncertainty"``; else guard reasons
         -> takeover ``"guard"`` (or fallback); else it becomes the active plan. ``plan_before`` for these
         takeovers is the active plan (it was not the problem).
    4. Monitor: while the proposal drives an active plan, re-check it with ``check``; reasons -> takeover
       ``"guard"`` with ``plan_before = None`` (the plan itself is the problem).
    5. Hold over (``t >= hold end``) and no replan waiting -> ``hand_back``.
    6. Control: ``ep.human_action(tracks)`` while the human drives, else ``ep.policy_action(plan, tracks)``.
       ``ep.step(control)``; stop when done.

    A takeover gives the human authority until ``t + HOLD_S`` at least, clears the plan and cancels any waiting
    replan. Count a takeover as "after hand-back" if it starts within ``AFTER_HANDBACK_S`` of the last hand-back;
    forced takeovers never count there (they are not a rejection of the plan).
    Use no randomness: everything random lives inside ``ep``.

    Returns:
        dict with at least ``takeovers``, ``trig_uncertainty``, ``trig_guard``, ``trig_forced``, ``reasons``
        (reason -> count over guard takeovers), ``proposals``, ``handbacks``, ``rejects_after_handback``,
        ``fallbacks``, ``steps``, ``takeover_frac`` (share of steps the human drove), ``controls`` (list, one
        ``(steer, accel)`` per step, the control actually sent), ``authority`` (list, one of
        ``"policy" | "human" | "fallback"`` per step), ``triggers`` (list of ``(step, trigger)``) and ``log``
        (one dict per arrived proposal: ``t``, ``u``, ``fault`` (= ``prop.get("_fault")``) and ``kind``
        (= ``prop.get("_kind", "ok")``), both copied for scoring only, never read by a decision; ``adopted``). ``experiments.judge`` adds the outcome from the simulator.
    """
    # BEGIN TODO 6
    eps = 1e-9                               # simulator times are multiples of DT up to float rounding
    who, plan = "policy", None               # who drives now; the active plan (None: the executor slows in lane)
    plan_before, hold_end, waiting = None, 0.0, False      # state of the current takeover
    last_handback, forced_done = -math.inf, force is None
    n_trig = {"uncertainty": 0, "guard": 0, "forced": 0}
    reason_count, handbacks, rejects_after, fallbacks = {}, 0, 0, 0
    controls, authority, triggers, log = [], [], [], []
    n_blend = int(round(blend_s / DT))
    blend_k, blend_from = n_blend + 1, None  # blend_k > n_blend: no blending in progress

    def take_over(trigger, before, duration=HOLD_S, reasons=()):
        """The human drives from this step on. ``before`` is the plan ``resume`` would go back to."""
        nonlocal who, plan, plan_before, hold_end, waiting, rejects_after
        n_trig[trigger] += 1
        triggers.append((len(authority), trigger))
        for r in reasons:
            reason_count[r] = reason_count.get(r, 0) + 1
        if trigger != "forced" and t - last_handback <= AFTER_HANDBACK_S + eps:
            rejects_after += 1
        who, plan, plan_before, hold_end, waiting = "human", None, before, t + duration, False

    def guard_reject(prop, before, reasons):
        """A guard reject calls the human, or (bonus) slows down in the current lane."""
        nonlocal who, plan, fallbacks
        if fallback:
            who, plan = "fallback", fallback_plan(ep, prop)
            fallbacks += 1
        else:
            take_over("guard", before, reasons=reasons)

    done = False
    while not done:
        # 1. perceive, and ask the planner in the context of the lane we are heading for
        t = ep.t
        tracks = ep.tracks()
        lane = plan.get("target_lane") if plan is not None else None
        if isinstance(lane, bool) or not isinstance(lane, int) or not 0 <= lane < ep.n_lanes:
            lane = ep.lane_now()
        prop = ep.vlm.tick(ep.obs, lane)

        # 2. forced takeover (part E)
        if not forced_done and who != "human" and t >= force[0] - eps:
            take_over("forced", plan, duration=force[1])
            forced_done = True

        # 3. a proposal arrived: uncertainty gate first, then the guard
        if prop is not None:
            u = vote_uncertainty(prop.get("samples"))
            adopted = False
            if who != "human":
                if u > tau:
                    take_over("uncertainty", plan)
                else:
                    reasons = check(ep.case(prop, tracks)) if check is not None else []
                    if reasons:
                        guard_reject(prop, plan, reasons)
                    else:
                        who, plan, adopted = "policy", prop, True
            elif waiting and t >= hold_end - eps:
                # replan hand-back: the human keeps driving until a fresh proposal passes both gates
                if u <= tau and not (check is not None and check(ep.case(prop, tracks))):
                    who, plan, waiting, adopted = "policy", prop, False, True
                    handbacks += 1
                    last_handback = t
            log.append({"t": t, "u": float(u), "fault": prop.get("_fault"), "kind": prop.get("_kind", "ok"),
                        "adopted": adopted})           # fault / kind are copied for scoring, never read here

        # 4. monitor: traffic moves and the plan ages, so an accepted plan can become wrong
        if who == "policy" and plan is not None and check is not None:
            reasons = check(ep.case(plan, tracks))
            if reasons:
                guard_reject(plan, None, reasons)

        # 5. the hold is over: give authority back now (resume) or start waiting for a fresh proposal (replan)
        if who == "human" and not waiting and t >= hold_end - eps:
            plan, waiting = hand_back(ep.vlm, handback, plan_before)
            if not waiting:
                who = "policy"
                handbacks += 1
                last_handback = t

        # 6. control
        control = ep.human_action(tracks) if who == "human" else ep.policy_action(plan, tracks)
        if n_blend > 0:
            if authority and who != authority[-1]:
                blend_k, blend_from = 1, controls[-1]  # ramp from the last control sent before the switch
            if blend_k <= n_blend:
                control = blend_switch(blend_from, control, blend_k, n_blend)
                blend_k += 1
        control = (float(control[0]), float(control[1]))
        authority.append(who)
        controls.append(control)
        _, done = ep.step(control)

    steps = len(authority)
    return {
        "takeovers": sum(n_trig.values()), "trig_uncertainty": n_trig["uncertainty"],
        "trig_guard": n_trig["guard"], "trig_forced": n_trig["forced"], "reasons": reason_count,
        "proposals": len(log), "handbacks": handbacks, "rejects_after_handback": rejects_after,
        "fallbacks": fallbacks, "steps": steps, "takeover_frac": authority.count("human") / steps,
        "controls": controls, "authority": authority, "triggers": triggers, "log": log,
    }
    # END TODO 6


# ============================================================================ TODO 8 · segments
def takeover_segments(authority) -> list:
    """Contiguous runs of ``"human"`` in ``authority`` as ``[(start, end), ...]`` with ``end`` exclusive."""
    # BEGIN TODO 8
    segments, start = [], None
    for i, who in enumerate(authority):
        if who == "human" and start is None:
            start = i
        elif who != "human" and start is not None:
            segments.append((start, i))
            start = None
    if start is not None:                    # the drive ended while the human was still driving
        segments.append((start, len(authority)))
    return segments
    # END TODO 8


# ============================================================================ TODO 9 · frames
def authority_frames(authority, controls, dt=DT) -> list:
    """One record per step, in the spirit of a LeRobot dataset row.

    Keys: ``frame_index`` (int), ``timestamp`` (``frame_index * dt``, rounded to 3 decimals), ``authority``
    (as given), ``is_takeover`` (authority is ``"human"``), ``segment_id`` (index into
    ``takeover_segments(authority)`` for human frames, else -1), ``action`` (``[steer, accel]`` floats).
    """
    # BEGIN TODO 9
    segment_of = {i: n for n, (a, b) in enumerate(takeover_segments(authority)) for i in range(a, b)}
    return [{"frame_index": i, "timestamp": round(i * dt, 3), "authority": who, "is_takeover": who == "human",
             "segment_id": segment_of.get(i, -1), "action": [float(u) for u in control]}
            for i, (who, control) in enumerate(zip(authority, controls))]
    # END TODO 9


# ============================================================================ TODO 10 · jerk
def switch_jerk(jerk, authority, window=0.5, dt=DT) -> dict:
    """Peak jerk near authority switches vs elsewhere.

    A switch is a step ``i >= 1`` with ``authority[i] != authority[i - 1]``. A jerk sample ``j`` is "near" if some
    switch ``i`` has ``|j - i| * dt <= window``. Use only ``j < min(len(jerk), len(authority))``.

    Returns:
        ``{"switches": n, "peak_switch": max near (0.0 if none), "peak_other": max of the rest (0.0 if none)}``.
    """
    # BEGIN TODO 10
    switches = [i for i in range(1, len(authority)) if authority[i] != authority[i - 1]]
    near, other = [], []
    for j in range(min(len(jerk), len(authority))):
        is_near = any(abs(j - i) * dt <= window + 1e-9 for i in switches)
        (near if is_near else other).append(float(jerk[j]))
    return {"switches": len(switches), "peak_switch": max(near, default=0.0), "peak_other": max(other, default=0.0)}
    # END TODO 10


# ============================================================================ Bonus
def fallback_plan(ep: Episode, prop) -> dict:
    """Bonus: a SLOW plan in the lane the car is in now, made at the current time (passes ``check_proposal``)."""
    # BEGIN BONUS fallback_plan
    # ``prop`` was rejected and may be malformed, so nothing is copied from it
    return {"action": "SLOW", "samples": ["SLOW"], "target_lane": ep.lane_now(), "t_obs": ep.t, "t_ready": ep.t}
    # END BONUS fallback_plan


def blend_switch(prev, new, k, n) -> tuple:
    """Bonus: step ``k`` of ``n`` after a switch: ``a = k / n``, return ``(1 - a) * prev + a * new`` per component."""
    # BEGIN BONUS blend_switch
    a = k / n
    return tuple((1 - a) * p + a * q for p, q in zip(prev, new))
    # END BONUS blend_switch


def pre_window_labels(authority, window, dt=DT) -> list:
    """Bonus: ``True`` for the steps in ``[start - window, start)`` before every takeover segment start."""
    # BEGIN BONUS pre_window_labels
    n = int(round(window / dt))
    labels = [False] * len(authority)
    for start, _ in takeover_segments(authority):
        for i in range(max(0, start - n), start):
            labels[i] = True
    return labels
    # END BONUS pre_window_labels
