"""The acceptance run's own helpers (no stand-in): how far the robot moved, and the trigger 1.5 s into a walk."""
from robolang_isaac import phase3


def sample(t, x, y=0.0):
    return {"sim_time": t, "pelvis": {"pos": [x, y, 0.73]}}


def test_moved_over_the_last_seconds():
    samples = [sample(t / 10, 0.1 * t / 10) for t in range(0, 101)]  # 0.1 m/s for 10 s
    assert abs(phase3._moved(samples, 2.0) - 0.2) < 1e-9


class Tail:
    def __init__(self):
        self.now = sample(0.0, 0.0)

    def latest(self):
        return self.now


class Session:
    tail = Tail()


def test_the_act_comes_once_1_5_s_after_0_3_m_of_walk():
    state, acted = {}, []
    s = Session()
    watch = phase3._when_walking(state, s, lambda proc: acted.append(s.tail.now["sim_time"]))
    for t in range(0, 100):
        s.tail.now = sample(t / 10, max(0.0, (t / 10 - 2.0) * 0.4))  # standing 2 s, then 0.4 m/s
        watch(None)
    assert state["t"] == 2.8  # 0.32 m from the start
    assert acted == [4.4]  # the first sample more than 1.5 s later; only once
