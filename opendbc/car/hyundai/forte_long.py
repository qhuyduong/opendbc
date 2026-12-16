"""
Kia Forte alpha longitudinal: adjust the SCC12 acceleration request for how this car's ESC and engine ECU react.

Found in logs (stock SCC behaves the same way):
- While braking with the engine ECU's cruise active (EMS12.ACC_ACT = 1) around 30 km/h and below, the engine ECU opens
  the throttle to ~80 % (EMS12.TPS) and the ESC brakes against that engine torque.
- When the engine ECU leaves cruise (ACC_ACT 1 -> 0, at ~15 km/h) the engine torque disappears but the brakes stay
  applied, so the car suddenly stops hard (-2.9 m/s^2 for a -0.5 request).
- While the throttle is held open the car under-brakes: -1.15 requested gave -0.67..-1.06 (drive 5281039b2c, 214 s).
- Cutting the request after ACC_ACT drops is too late: the ESC keeps the brake pressure it built up against the engine
  (-0.25 sent, -2.9 m/s^2 achieved, drive b8e7059b7e 81 s). Easing braking off before the drop was tried and removed:
  it halved braking while closing on a nearly stopped bike at 16 km/h (drive e3697e8c9d 216 s).
- When the request goes from braking to speeding up while the throttle is held open, the car surges (+1.5 m/s^2).
  The throttle opens after braking requests of about -0.9 or harder at 25-33 km/h and can stay open for 7+ s
  (RPM ~2900, drive 3cb6602dab 171 s), so after braking the request is held at or below 0 until it closes.
- The throttle opening is the late end of it: the engine torque target (EMS16.TQI_TARGET) rises with braking strength
  from about -0.5 m/s^2, ~2 s before the throttle passes 50 %. Braking with the target above 20 % already achieved only
  55-60 % of the request (84-87 % below 20 %), so the guard also triggers on the torque target while braking.
- Below ~15 km/h the ESC brakes about 2x harder than requested.
"""
import numpy as np

# below ~15 km/h the ESC brakes about 2x harder than requested
LOW_SPEED_BRAKE_BP = [10. / 3.6, 18. / 3.6]  # m/s
LOW_SPEED_BRAKE_V = [0.5, 1.0]

# engine ECU leaving cruise while braking: ease the braking request back in over this time
ACC_EXIT_TIME = 1.0  # s
ACC_EXIT_START_SCALE = 0.25
ACC_EXIT_KEEP_BELOW = -2.0  # m/s^2, harder requests (real emergencies) are never softened

# engine ECU holding the throttle open: limit how fast the request may rise
ENGINE_PUSH_TPS = 50.  # %, ~80 while pushing against the brakes, < 20 in normal cruising
ENGINE_PUSH_RISE_RATE = 1.0  # m/s^3

# engine ECU holding the throttle open: brake harder to make up for the engine torque.
# Extra braking is a fraction of the request, capped, and faded in as the throttle opens (TPS 50 -> 75 %).
ENGINE_PUSH_BRAKE_GAIN = 0.35
ENGINE_PUSH_BRAKE_MAX = 0.5  # m/s^2
ENGINE_PUSH_FADE_TPS = [ENGINE_PUSH_TPS, 75.]
# earlier sign of the same push while braking: the engine torque target (%, ~15-20 in mild braking or normal cruising)
ENGINE_PUSH_TQ_TARGET = 25.
ENGINE_PUSH_FADE_TQ_TARGET = [ENGINE_PUSH_TQ_TARGET, 45.]
ACCEL_MIN = -3.5  # m/s^2, CarControllerParams.ACCEL_MIN / panda limit

# engine ECU opened the throttle while braking: no speed-up request until it closes again. A throttle that opens while
# speeding up (real acceleration) is not held. Released after PUSH_HOLD_MAX at the latest.
PUSH_HOLD_MAX = 10.  # s


def push_brake(accel: float, fade: float) -> float:
  if accel >= 0.:
    return accel
  return max(accel - min(-accel * ENGINE_PUSH_BRAKE_GAIN, ENGINE_PUSH_BRAKE_MAX) * fade, ACCEL_MIN)


def scale_braking(accel: float, scale: float) -> float:
  return accel * scale if accel < 0. else accel


class ForteLongGuard:
  def __init__(self):
    self.last_raw = 0.
    self.last_value = 0.
    self.prev_acc_act = False
    self.acc_exit_timer = ACC_EXIT_TIME
    self.push_hold = False
    self.push_hold_timer = 0.

  def update(self, long_active: bool, stopping: bool, v_ego: float, ecm_acc_active: bool, ecm_tps: float,
             raw: float, value: float, dt: float, ecm_tq_target: float = 0.) -> tuple[float, float]:
    """raw/value: SCC12 aReqRaw/aReqValue openpilot wants to send. Returns what to send instead.
    long_active is False while disengaged or while the driver overrides with the gas; the guard then starts over."""
    if not long_active:
      self.last_raw, self.last_value = raw, value
      self.prev_acc_act = ecm_acc_active
      self.acc_exit_timer = ACC_EXIT_TIME
      self.push_hold = False
      return raw, value

    if self.prev_acc_act and not ecm_acc_active and min(raw, value) < 0.:
      self.acc_exit_timer = 0.
    self.prev_acc_act = ecm_acc_active

    # holding the car at a standstill needs the full request
    if not stopping:
      low_speed_scale = float(np.interp(v_ego, LOW_SPEED_BRAKE_BP, LOW_SPEED_BRAKE_V))
      raw, value = scale_braking(raw, low_speed_scale), scale_braking(value, low_speed_scale)

      if self.acc_exit_timer < ACC_EXIT_TIME:
        exit_scale = float(np.interp(self.acc_exit_timer, [0., ACC_EXIT_TIME], [ACC_EXIT_START_SCALE, 1.]))
        if raw > ACC_EXIT_KEEP_BELOW:
          raw = scale_braking(raw, exit_scale)
        if value > ACC_EXIT_KEEP_BELOW:
          value = scale_braking(value, exit_scale)
    self.acc_exit_timer += dt

    braking = min(raw, value, self.last_raw, self.last_value) < 0.
    throttle_push = ecm_acc_active and ecm_tps > ENGINE_PUSH_TPS
    # the torque target also rises when speeding up, so it only counts while braking or holding after braking
    torque_push = ecm_acc_active and ecm_tq_target > ENGINE_PUSH_TQ_TARGET and (braking or self.push_hold)
    pushing = throttle_push or torque_push
    if not pushing or self.push_hold_timer >= PUSH_HOLD_MAX:
      self.push_hold = False
    elif not self.push_hold and min(self.last_raw, self.last_value) < 0.:
      self.push_hold = True  # the engine started pushing (or still pushes) while we were braking
      self.push_hold_timer = 0.
    if self.push_hold:
      self.push_hold_timer += dt
    elif not pushing:
      self.push_hold_timer = 0.

    if pushing:
      fade = max(float(np.interp(ecm_tps, ENGINE_PUSH_FADE_TPS, [0., 1.])),
                 float(np.interp(ecm_tq_target, ENGINE_PUSH_FADE_TQ_TARGET, [0., 1.])))
      raw, value = push_brake(raw, fade), push_brake(value, fade)

      max_rise = ENGINE_PUSH_RISE_RATE * dt
      raw = min(raw, self.last_raw + max_rise)
      value = min(value, self.last_value + max_rise)

      if self.push_hold:
        raw, value = min(raw, 0.), min(value, 0.)

    self.last_raw, self.last_value = raw, value
    return raw, value
