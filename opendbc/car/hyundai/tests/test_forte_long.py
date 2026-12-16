import pytest

from opendbc.car.hyundai.forte_long import ForteLongGuard, ACCEL_MIN
from opendbc.car.hyundai.hyundaican import forte_comfort_band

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

  def test_push_after_braking_holds_speed_up(self):
    g = ForteLongGuard()
    run(g, 50, v_ego=28 * KPH, ecm_tps=10., raw=-1.0, value=-1.0)  # braking, throttle closed
    run(g, 5, v_ego=25 * KPH, ecm_tps=80., raw=-1.0, value=-1.0)   # throttle opens while braking
    # speed-up requested while the throttle is still open: rises to 0 at the rise rate, never above
    assert run(g, 200, v_ego=25 * KPH, ecm_tps=80., raw=0.5, value=0.5) == (0.0, 0.0)
    # throttle closes: released (rise rate only applies while pushing)
    assert run(g, 1, v_ego=25 * KPH, ecm_tps=10., raw=0.5, value=0.5) == (0.5, 0.5)

  def test_throttle_opening_while_speeding_up_not_held(self):
    g = ForteLongGuard()
    run(g, 50, v_ego=30 * KPH, ecm_tps=10., raw=0.4, value=0.4)
    assert run(g, 50, v_ego=30 * KPH, ecm_tps=80., raw=0.4, value=0.4) == (0.4, 0.4)

  def test_push_hold_resets_on_disengage(self):
    g = ForteLongGuard()
    run(g, 5, v_ego=25 * KPH, ecm_tps=80., raw=-1.0, value=-1.0)
    run(g, 1, long_active=False, ecm_tps=10., raw=0.4, value=0.4)
    assert run(g, 5, v_ego=30 * KPH, ecm_tps=80., raw=0.4, value=0.4) == (0.4, 0.4)

  def test_torque_target_triggers_extra_braking_early(self):
    # throttle still closed, engine torque target already rising while braking
    raw, _ = run(ForteLongGuard(), 5, v_ego=28 * KPH, ecm_tps=10., ecm_tq_target=45., raw=-1.0, value=-1.0)
    assert raw == pytest.approx(-1.35)
    raw, _ = run(ForteLongGuard(), 5, v_ego=28 * KPH, ecm_tps=10., ecm_tq_target=35., raw=-1.0, value=-1.0)
    assert raw == pytest.approx(-1.0 - 0.35 * 0.5)
    # mild braking with a normal torque target: unchanged
    assert run(ForteLongGuard(), 5, v_ego=28 * KPH, ecm_tps=10., ecm_tq_target=20., raw=-0.4, value=-0.4) == (-0.4, -0.4)

  def test_torque_target_ignored_when_speeding_up(self):
    g = ForteLongGuard()
    run(g, 50, v_ego=30 * KPH, ecm_tps=30., ecm_tq_target=55., raw=0.5, value=0.5)
    assert run(g, 5, v_ego=30 * KPH, ecm_tps=30., ecm_tq_target=55., raw=0.6, value=0.6) == (0.6, 0.6)

  def test_torque_target_hold_after_braking(self):
    g = ForteLongGuard()
    run(g, 50, v_ego=28 * KPH, ecm_tps=10., ecm_tq_target=50., raw=-1.0, value=-1.0)
    assert run(g, 200, v_ego=25 * KPH, ecm_tps=10., ecm_tq_target=50., raw=0.5, value=0.5) == (0.0, 0.0)
    assert run(g, 1, v_ego=25 * KPH, ecm_tps=10., ecm_tq_target=15., raw=0.5, value=0.5) == (0.5, 0.5)

  def test_push_hold_released_after_max_time(self):
    g = ForteLongGuard()
    run(g, 5, v_ego=25 * KPH, ecm_tps=80., raw=-1.0, value=-1.0)
    raw, _ = run(g, int(10.5 / DT), v_ego=25 * KPH, ecm_tps=80., raw=0.5, value=0.5)
    assert raw > 0.


class TestForteComfortBand:
  def test_speed_up_follows_stock(self):
    assert forte_comfort_band(0.3) == pytest.approx((0.9325, 0.8585))
    assert forte_comfort_band(1.0) == pytest.approx((1.055, 0.995))
    assert forte_comfort_band(3.0) == pytest.approx((1.10, 1.04))
    assert forte_comfort_band(0.16) == pytest.approx((0.908, 0.84), abs=1e-3)

  def test_hold_and_braking_unchanged(self):
    assert forte_comfort_band(0.1) == (0.85, 0.85)
    assert forte_comfort_band(-0.5) == (0.85, 0.85)
    assert forte_comfort_band(-1.5) == pytest.approx((0.625, 0.625))
    assert forte_comfort_band(-3.0) == (0.4, 0.4)
