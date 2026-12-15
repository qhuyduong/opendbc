import pytest

from opendbc.car.hyundai.forte_long import ForteLongGuard, ACCEL_MIN

DT = 0.02
KPH = 1 / 3.6


def run(guard, n, **kw):
  args = {"long_active": True, "stopping": False, "v_ego": 40 * KPH, "ecm_acc_active": True, "ecm_tps": 10., "raw": -1.0, "value": -1.0, "dt": DT}
  args.update(kw)
  out = None
  for _ in range(n):
    out = guard.update(**args)
  return out


class TestForteLongGuard:
  def test_passthrough_normal_driving(self):
    g = ForteLongGuard()
    assert run(g, 10, raw=-1.0, value=-0.8) == (-1.0, -0.8)
    assert run(g, 10, raw=0.5, value=0.5) == (0.5, 0.5)

  def test_inactive_passthrough(self):
    g = ForteLongGuard()
    assert run(g, 5, long_active=False, v_ego=5 * KPH, ecm_tps=80.) == (-1.0, -1.0)

  def test_low_speed_scale(self):
    g = ForteLongGuard()
    assert run(g, 5, v_ego=10 * KPH, ecm_acc_active=False) == pytest.approx((-0.5, -0.5))
    assert run(g, 5, v_ego=10 * KPH, ecm_acc_active=False, stopping=True) == (-1.0, -1.0)
    assert run(g, 5, v_ego=10 * KPH, ecm_acc_active=False, raw=0.3, value=0.3) == (0.3, 0.3)

  def test_engine_push_extra_braking(self):
    g = ForteLongGuard()
    raw, value = run(g, 50, v_ego=25 * KPH, ecm_tps=80., raw=-1.15, value=-1.15)
    assert raw == pytest.approx(-1.15 - 0.35 * 1.15)
    # capped
    raw, _ = run(g, 50, v_ego=25 * KPH, ecm_tps=80., raw=-2.0, value=-2.0)
    assert raw == pytest.approx(-2.5)
    # faded in with throttle opening
    raw, _ = run(ForteLongGuard(), 50, v_ego=25 * KPH, ecm_tps=62.5, raw=-1.0, value=-1.0)
    assert raw == pytest.approx(-1.0 - 0.35 * 0.5)
    # never past the limit, never on accel requests
    assert run(g, 50, v_ego=25 * KPH, ecm_tps=80., raw=-3.4, value=-3.4)[0] >= ACCEL_MIN
    assert run(ForteLongGuard(), 50, v_ego=25 * KPH, ecm_tps=80., raw=0.0, value=0.0) == (0.0, 0.0)

  def test_engine_push_rise_rate(self):
    g = ForteLongGuard()
    run(g, 50, v_ego=25 * KPH, ecm_tps=80., raw=-1.0, value=-1.0)
    raw, _ = run(g, 1, v_ego=25 * KPH, ecm_tps=80., raw=0.5, value=0.5)
    assert raw == pytest.approx(-1.35 + 1.0 * DT)

  def test_acc_exit_softens_then_recovers(self):
    g = ForteLongGuard()
    run(g, 50, v_ego=20 * KPH, ecm_tps=80., raw=-1.0, value=-1.0)
    raw, _ = run(g, 1, v_ego=20 * KPH, ecm_acc_active=False, ecm_tps=10., raw=-1.0, value=-1.0)
    assert raw == pytest.approx(-0.25)
    raw, _ = run(g, int(1.0 / DT) + 1, v_ego=20 * KPH, ecm_acc_active=False, ecm_tps=10., raw=-1.0, value=-1.0)
    assert raw == pytest.approx(-1.0)

  def test_acc_exit_keeps_emergency_braking(self):
    g = ForteLongGuard()
    run(g, 50, v_ego=20 * KPH, raw=-2.5, value=-2.5)
    assert run(g, 1, v_ego=20 * KPH, ecm_acc_active=False, raw=-2.5, value=-2.5) == (-2.5, -2.5)
