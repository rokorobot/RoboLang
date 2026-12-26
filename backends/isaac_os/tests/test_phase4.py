"""Phase 4's own helpers (no stand-in): the trigger while carrying, and the bar."""
from robolang_isaac import phase4


def sample(t, x, attached=None):
    return {"sim_time": t, "pelvis": {"pos": [x, 0.0, 0.73]}, "attached": attached or {}}


class Tail:
    now = sample(0.0, 0.0)

    def latest(self):
        return self.now


class Session:
    tail = Tail()


def test_the_kill_comes_once_1_5_s_after_0_3_m_of_carrying():
    state, acted = {}, []
    s = Session()
    watch = phase4._when_carrying(state, s, lambda proc: acted.append(s.tail.now["sim_time"]))
    for t in range(0, 100):  # 0.1 m/s; nothing held for the first 2 m of walking, then the box
        s.tail.now = sample(t / 10, 0.1 * t / 10 if t < 20 else 0.2 + 0.1 * (t - 20) / 10,
                            {"box": {}} if t >= 30 else None)
        watch(None)
    assert state["object"] == "box" and abs(state["start"][0] - 0.3) < 1e-9  # where it first held it (t = 3.0 s)
    assert 6.0 <= state["t"] <= 6.1  # 0.3 m later
    assert len(acted) == 1 and 1.5 <= acted[0] - state["t"] <= 1.6  # once, 1.5 s after that


def test_a_development_run_never_passes_the_bar():
    run = {"name": "e_pick_place_1", "counts": True, "succeeded": True, "atoms": [], "false_success": False}
    cases = {c: {"pass": True, "succeeded": False} for c in phase4.scenes.CASES}
    checks = {name: {"pass": True} for name, _ in phase4.CHECKS}
    result = {"tasks": {"e_pick_place": [run]}, "cases": cases, "checks": checks}
    assert phase4.bar(result, ["e_pick_place"], 1, set())["pass"] is False  # (no atoms: agreement 0)
    run["atoms"] = [{"verdict": "true", "truth": True}]
    assert phase4.bar(result, ["e_pick_place"], 1, set())["pass"] is True
    assert phase4.bar(result, ["e_pick_place"], 1, {"e_pick_place"})["pass"] is False
    result["checks"]["stop_v8"]["pass"] = False
    assert phase4.bar(result, ["e_pick_place"], 1, set())["pass"] is False
