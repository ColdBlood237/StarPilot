import math
from collections import deque
import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_vm
from opendbc.car.leapmotor import leapmotorcan
from opendbc.car.leapmotor.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


LCC_RAMP_STOCK_LIMIT = leapmotorcan.LCC_RAMP_IDLE - leapmotorcan.LCC_RAMP_STEP * leapmotorcan.LCC_RAMP_STEPS_MAX


def get_safety_CP():
  # the safety model's vehicle-model limits are computed for this platform
  from opendbc.car.leapmotor.interface import CarInterface
  return CarInterface.get_non_essential_params("LEAPMOTOR_B10")


class CarController(CarControllerBase):
  """Replaces the camera's ADAS_LKA (0x83) with a copy carrying openpilot's angle request, and cancels the
  stock ACC through the camera's copy of POWERTRAIN_STATE when openpilot disengages."""

  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.apply_angle_last = 0.
    self.lcc_ramp = leapmotorcan.LCC_RAMP_IDLE
    self.blended_lcc_ramp = leapmotorcan.LCC_RAMP_IDLE
    self.steer_angle_history: deque[float | None] = deque(maxlen=CarControllerParams.BLEND_ANGLE_DELAY_FRAMES)
    self.blend_samples = 0
    self.lat_active_last = False
    self.VM = VehicleModel(get_safety_CP())
    self.adas_lka_idle = leapmotorcan.decode_adas_lka_idle()
    self.ramp_boost = 0
    self.tap_frames = 0  # frames of the current resume tap, 0 when not tapping
    self.tap_released_frames = 0
    self.tap_cooldown = 0
    self.release_frames = 0  # frames of the current accelerator release shown to the camera, 0 when none
    self.release_seen_frames = 0
    self.release_tried = False  # once per hold
    self.release_counter: int | None = None  # of the last POWERTRAIN_STATE copied for it
    self.override_lka: dict | None = None  # the camera's last frame before that release
    self.override_lka_frames = 0

  def update_ramp_boost(self, lat_active: bool, CS) -> int:
    """Extra LCC_RAMP steps: one more per frame while the wheel lags the command at low speed, one fewer once it is
    back (see CarControllerParams.RAMP_BOOST_LAG), and none past the EPS torque at which the EPS lets go by itself
    (see CarControllerParams.RAMP_BOOST_EPS_TORQUE_HOLD)."""
    if not lat_active or CS.out.vEgoRaw * 3.6 > CarControllerParams.RAMP_BOOST_MAX_SPEED:
      return 0
    behind = abs(self.apply_angle_last - CS.out.steeringAngleDeg)
    eps_torque = abs(CS.out.steeringTorqueEps)
    boost = self.ramp_boost
    if eps_torque >= CarControllerParams.RAMP_BOOST_EPS_TORQUE_BACK or behind < CarControllerParams.RAMP_BOOST_CAUGHT_UP:
      boost -= 1
    elif behind > CarControllerParams.RAMP_BOOST_LAG and eps_torque < CarControllerParams.RAMP_BOOST_EPS_TORQUE_HOLD:
      boost += 1
    return min(max(boost, 0), leapmotorcan.LCC_RAMP_STEPS_BOOST_MAX - leapmotorcan.LCC_RAMP_STEPS_MIN)

  def update_steer_blend(self, lat_active: bool, CS, now_nanos: int) -> bool:
    if not lat_active:
      self.steer_angle_history.clear()
      self.blend_samples = 0
      self.blended_lcc_ramp = self.lcc_ramp
      return False

    params = CarControllerParams
    eps_fresh = CS.steering_timestamp > 0 and 0 <= now_nanos - CS.steering_timestamp < params.BLEND_MAX_EPS_AGE_NS
    delayed_angle = self.steer_angle_history[0] if len(self.steer_angle_history) == params.BLEND_ANGLE_DELAY_FRAMES else None
    departing = (self.lcc_ramp >= LCC_RAMP_STOCK_LIMIT and eps_fresh and delayed_angle is not None and CS.out.vEgoRaw >= params.BLEND_MIN_SPEED * CV.KPH_TO_MS and
                 abs(CS.out.steeringTorque) >= params.BLEND_MIN_DRIVER_TORQUE and
                 abs(CS.out.steeringAngleDeg - delayed_angle) >= params.BLEND_MIN_ANGLE_ERROR)
    self.blend_samples = min(self.blend_samples + 1, params.BLEND_MIN_SAMPLES) if departing else 0
    return eps_fresh

  def long_accel(self, CC, camera_lka: dict) -> float | None:
    """openpilot's acceleration request for ADAS_LKA, or None to send the camera's.

    Only while the stock ACC is engaged (ACC_STATE 3): the camera keeps engagement, the standstill hold and the
    accelerator override (ACC_STATE 5), and its request goes through unchanged then, as during its emergency braking. When the camera asks for hard
    braking, openpilot never asks for less.
    """
    if not (self.CP.openpilotLongitudinalControl and CC.longActive and int(camera_lka["ACC_STATE"]) == leapmotorcan.ACC_ENGAGED) or \
       leapmotorcan.camera_emergency(camera_lka):
      return None
    accel = float(np.clip(CC.actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    camera_accel = float(camera_lka["ACC_ACCEL_REQ"])
    if camera_accel <= CarControllerParams.STOCK_BRAKE_PASSTHROUGH:
      accel = min(accel, camera_accel)
    return accel

  def resume_tap(self, CC, CS) -> bool:
    """Whether to send the camera an accelerator press this frame (see CarControllerParams.CAMERA_HOLD_ACCEL).

    Starts when openpilot wants to go while the car is stopped in Drive and the camera holds it, and stops a few frames
    after the camera shows the override (ACC_STATE 5), after RESUME_TAP_MAX_FRAMES, or as soon as the car moves, the
    driver brakes or openpilot lets go.
    """
    camera = CS.adas_lka
    if self.tap_frames > 0:
      if camera is not None and int(camera["ACC_STATE"]) in leapmotorcan.ACC_OVERRIDDEN:
        self.tap_released_frames += 1
      done = (self.tap_released_frames >= CarControllerParams.RESUME_TAP_RELEASED_FRAMES or
              self.tap_frames >= CarControllerParams.RESUME_TAP_MAX_FRAMES or
              not CC.longActive or CS.out.brakePressed or CS.out.vEgoRaw > CarControllerParams.RESUME_TAP_MAX_SPEED)
      if done:
        self.tap_frames = 0
        self.tap_cooldown = CarControllerParams.RESUME_TAP_COOLDOWN_FRAMES
        return False
      self.tap_frames += 1
      return True

    if self.tap_cooldown > 0:
      self.tap_cooldown -= 1
      return False

    holding = (camera is not None and int(camera["ACC_STATE"]) == leapmotorcan.ACC_ENGAGED and not leapmotorcan.camera_emergency(camera) and
               abs(float(camera["ACC_ACCEL_REQ"]) - CarControllerParams.CAMERA_HOLD_ACCEL) < 0.01)
    if (self.CP.openpilotLongitudinalControl and CC.longActive and holding and CS.out.standstill and
        CS.out.gearShifter == structs.CarState.GearShifter.drive and not CS.out.brakePressed and not CS.out.gasPressed and
        CC.actuators.accel > CarControllerParams.RESUME_TAP_MIN_ACCEL and CS.vehicle_state is not None):
      self.tap_frames = 1
      self.tap_released_frames = 0
      return True
    return False

  def accel_release(self, CC, CS) -> bool:
    """Whether to show the camera a released accelerator this frame (see CarControllerParams.ACCEL_HOLD_RESET_FRAMES).

    Once per hold, while the driver overrides the engaged ACC (ACC_STATE 5). Ends as soon as the camera took over
    (ACC_STATE 3), after ACCEL_RELEASE_MAX_FRAMES if it did not, and at once if the driver brakes or lifts off, ACC
    drops, or the camera warns or brakes hard. One that the camera did not take is the last of the drive.
    """
    params = CarControllerParams
    camera = CS.adas_lka
    acc_state = int(camera["ACC_STATE"]) if camera is not None else 0
    ok = (self.CP.openpilotLongitudinalControl and CC.enabled and not CC.cruiseControl.cancel and CS.out.cruiseState.enabled and
          CS.out.gasPressed and not CS.out.brakePressed and not CS.out.stockFcw and CS.vehicle_state is not None and
          CS.powertrain_state is not None and
          CS.out.gearShifter == structs.CarState.GearShifter.drive and CS.out.vEgoRaw > params.ACCEL_RELEASE_MIN_SPEED and
          camera is not None and float(camera["ACC_ACCEL_REQ"]) > params.STOCK_BRAKE_PASSTHROUGH and
          not leapmotorcan.camera_emergency(camera))

    if self.release_frames > 0:
      self.release_seen_frames += acc_state == leapmotorcan.ACC_ENGAGED
      ignored = acc_state not in (leapmotorcan.ACC_ENGAGED, *leapmotorcan.ACC_OVERRIDDEN) or self.release_frames >= params.ACCEL_RELEASE_MAX_FRAMES
      if not ok or ignored or self.release_seen_frames >= params.ACCEL_RELEASE_SEEN_FRAMES:
        if ignored and self.release_seen_frames < params.ACCEL_RELEASE_SEEN_FRAMES:
          CS.accel_release_works = False
        self.release_frames = 0
        return False
      self.release_frames += 1
      return True

    if CS.accel_hold_frames < params.ACCEL_HOLD_RESET_FRAMES:
      self.release_tried = False
    elif ok and acc_state in leapmotorcan.ACC_OVERRIDDEN and not self.release_tried and CS.accel_release_works:
      self.release_tried = True
      self.release_frames = 1
      self.release_seen_frames = 0
      self.release_counter = None
      CS.accel_release_shown = True
      self.override_lka = dict(camera)
      self.override_lka_frames = 0
      return True
    return False

  def camera_frame(self, CS) -> dict:
    """The camera frame to rebuild. While the camera believes the accelerator is released, the VCU keeps getting the
    override frame from just before, so the car never sees ACC take over under the driver's foot. The live frame is back
    as soon as the camera sees the pedal again, asks for hard braking or drops ACC, or the driver does anything else."""
    camera = CS.adas_lka if CS.adas_lka is not None else self.adas_lka_idle
    if self.override_lka is None:
      return camera
    self.override_lka_frames += 1
    waiting = self.release_frames > 0 or int(camera["ACC_STATE"]) == leapmotorcan.ACC_ENGAGED
    if (not waiting or self.override_lka_frames > CarControllerParams.ACCEL_RELEASE_HIDE_FRAMES or
        int(camera["ACC_STATE"]) not in (leapmotorcan.ACC_ENGAGED, *leapmotorcan.ACC_OVERRIDDEN) or leapmotorcan.camera_emergency(camera) or
        float(camera["ACC_ACCEL_REQ"]) <= CarControllerParams.STOCK_BRAKE_PASSTHROUGH or
        not CS.out.gasPressed or CS.out.brakePressed or not CS.out.cruiseState.enabled):
      self.override_lka = None
      return camera
    return self.override_lka

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []
    # like the stock LCC, let go while the driver steers (the EPS flags it), then ramp back in
    # (while the wheel follows openpilot's angle, the stricter rule: see CarControllerParams.OVERRIDE_TRACKING_ERROR)
    tracking = (self.lat_active_last and
                abs(self.apply_angle_last - CS.out.steeringAngleDeg) < CarControllerParams.OVERRIDE_TRACKING_ERROR)
    lat_active = CC.latActive and not (CS.driver_override_tracking if tracking else CS.driver_override)
    # take the wheel back only once it is near the angle openpilot wants: after the driver let go mid-turn at walking
    # pace with the wheel at +308 deg and the model at +24, the EPS swung it to -203 deg in 3 s
    if lat_active and not self.lat_active_last:
      lat_active = abs(actuators.steeringAngleDeg - CS.out.steeringAngleDeg) < CarControllerParams.TAKE_BACK_MAX_ANGLE_ERROR
      # and within the angle openpilot may command at this speed: otherwise the first frame jumps to that limit, the
      # panda blocks it, and the missing frame cancels ACC
      if CS.out.vEgoRaw > 1.:
        max_angle = get_max_angle_vm(CS.out.vEgoRaw, self.VM, CarControllerParams)
        lat_active = lat_active and abs(CS.out.steeringAngleDeg) < max_angle - 1.0

    release_accel = self.accel_release(CC, CS)
    eps_fresh = self.update_steer_blend(lat_active, CS, now_nanos)
    if self.frame % CarControllerParams.STEER_STEP == 0:
      camera_lka = self.camera_frame(CS)
      # never keep braking on an emergency request the camera no longer sends
      if now_nanos - CS.adas_lka_timestamp > CarControllerParams.CAMERA_MAX_AGE_NS:
        camera_lka = leapmotorcan.without_brake_requests(camera_lka)
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                          CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
      lat_accel = self.VM.calc_curvature(math.radians(self.apply_angle_last), CS.out.vEgoRaw, 0.) * CS.out.vEgoRaw ** 2
      self.ramp_boost = self.update_ramp_boost(lat_active, CS)
      ramp_target = leapmotorcan.lcc_ramp_target(lat_accel, CS.out.vEgoRaw * 3.6, self.ramp_boost)
      self.lcc_ramp = leapmotorcan.lcc_ramp_next(self.lcc_ramp, lat_active, ramp_target)
      if lat_active and self.lat_active_last:
        blend_target = self.lcc_ramp
        min_effort = leapmotorcan.LCC_RAMP_IDLE - leapmotorcan.LCC_RAMP_STEP * leapmotorcan.LCC_RAMP_STEPS_MIN
        # Start reductions within stock effort. Any existing reduction recovers through the ramp.
        if self.blend_samples >= CarControllerParams.BLEND_MIN_SAMPLES and LCC_RAMP_STOCK_LIMIT <= blend_target <= min_effort:
          blend_target = min(blend_target + leapmotorcan.LCC_RAMP_STEP * CarControllerParams.BLEND_REDUCTION_STEPS, min_effort)
        # Keep the original ramp as a reference and recover through the same effort ladder.
        self.blended_lcc_ramp = max(self.lcc_ramp, leapmotorcan.lcc_ramp_next(self.blended_lcc_ramp, True, blend_target))
      else:
        self.blended_lcc_ramp = self.lcc_ramp
      can_sends.append(leapmotorcan.create_steering_control(self.packer, camera_lka, self.apply_angle_last, lat_active,
                                                             self.blended_lcc_ramp, self.long_accel(CC, camera_lka)))

    if lat_active:
      self.steer_angle_history.append(self.apply_angle_last if eps_fresh else None)

    # cancel stock ACC when openpilot asks (it is engaged with ACC, so it cancels ACC whenever it disengages)
    if CC.cruiseControl.cancel and self.frame % CarControllerParams.STEER_STEP == 0 and CS.powertrain_state is not None:
      can_sends.append(leapmotorcan.create_cancel(self.packer, CS.powertrain_state))

    # answer the camera's standstill hold with an accelerator press when openpilot wants to go (every frame: the real
    # VEHICLE_STATE is 100 Hz too)
    if self.resume_tap(CC, CS):
      can_sends.append(leapmotorcan.create_accel_tap(self.packer, CS.vehicle_state, CarControllerParams.RESUME_TAP_PEDAL))
    elif release_accel:
      can_sends.append(leapmotorcan.create_accel_release(self.packer, CS.vehicle_state))
      # POWERTRAIN_STATE is 50 Hz: one copy for each frame received, so its counter runs on
      if int(CS.powertrain_state["COUNTER"]) != self.release_counter:
        self.release_counter = int(CS.powertrain_state["COUNTER"])
        can_sends.append(leapmotorcan.create_override_release(self.packer, CS.powertrain_state))

    self.lat_active_last = lat_active
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
