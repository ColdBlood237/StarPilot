import numpy as np
from opendbc.car import DT_CTRL, Bus, create_button_events, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.dashboard_speed_limit import Tracker as LimitTracker, leapmotor_sign, parser_expiry
from opendbc.car.interfaces import CarStateBase
from opendbc.car.leapmotor.leapmotorcan import ACC_OVERRIDDEN
from opendbc.car.leapmotor.values import DBC, CarControllerParams

GearShifter = structs.CarState.GearShifter
ButtonType = structs.CarState.ButtonEvent.Type
GEARS = {0: GearShifter.park, 1: GearShifter.reverse, 2: GearShifter.neutral, 3: GearShifter.drive}
# POWERTRAIN_STATE.STALK_PUSH 3 (stalk pushed up) cancels assist; the engage pushes (1, 2) are not reported
STALK_CANCEL = 3


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.steering_angle_last = 0.0
    self.steering_timestamp = 0
    self.adas_lka: dict | None = None
    self.adas_lka_timestamp = 0
    self.lka_received_seen = False
    self.driver_override_frames = 0
    self.driver_override = False
    # the override used by the controller while the wheel follows openpilot's angle (see OVERRIDE_TRACKING_ERROR)
    self.tracking_pressed_cnt = 0
    self.tracking_override_frames = 0
    self.driver_override_tracking = False
    # the EPS's own effort as it shows up in the driver-torque reading, which lags it (see EPS_TORQUE_LAG)
    self.eps_torque_lagged = FirstOrderFilter(0., CarControllerParams.EPS_TORQUE_LAG, DT_CTRL)
    self.powertrain_state: dict | None = None
    self.vehicle_state: dict | None = None
    # how long the camera has been yielding to the accelerator (see CarControllerParams.ACCEL_HOLD_RESET_FRAMES)
    self.accel_hold_frames = 0
    self.accel_released_frames = 0
    self.accel_release_shown = False  # the controller showed the camera a release during this press
    self.accel_release_works = True  # False for the rest of the drive after one that did not help
    self.frames_since_stalk_cancel = 1000
    self.cruise_enabled_last = False
    self.dashboard_limit = LimitTracker()
    self.stalk_cancel = False

  def update_accel_hold(self, gas: bool, brake: bool, cruise: bool, acc_state: int) -> bool:
    """Track the stock ACC's 60 s accelerator limit (see CarControllerParams.ACCEL_HOLD_RESET_FRAMES).
    Returns whether to ask the driver to lift off."""
    params = CarControllerParams
    self.frames_since_stalk_cancel = 0 if self.stalk_cancel else self.frames_since_stalk_cancel + 1
    if (self.cruise_enabled_last and not cruise and gas and not brake and self.accel_release_shown and
        self.frames_since_stalk_cancel > 50):
      self.accel_release_works = False  # the car cancelled after it: only ask the driver for the rest of the drive
    self.cruise_enabled_last = cruise

    self.accel_released_frames = 0 if gas else self.accel_released_frames + 1
    released = self.accel_released_frames >= params.ACCEL_HOLD_RELEASE_FRAMES
    if released:
      self.accel_release_shown = False
    # with ACC engaged only the camera taking over starts it over, whatever the pedal does
    if (cruise and acc_state == 3) or (not cruise and released):
      self.accel_hold_frames = 0
    elif gas or self.accel_hold_frames > 0:
      self.accel_hold_frames += 1
    return cruise and gas and acc_state in ACC_OVERRIDDEN and self.accel_hold_frames >= params.ACCEL_HOLD_NOTICE_FRAMES

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    # speed
    self.parse_wheel_speeds(ret,
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_FL'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_FR'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_RL'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_RR'],
    )
    ret.vEgoCluster = cp.vl['CLUSTER']['DISPLAY_SPEED'] * CV.KPH_TO_MS
    ret.standstill = ret.vEgoRaw < 0.01
    ret.yawRate = cp.vl['IMU']['YAW_RATE'] * CV.DEG_TO_RAD

    # pedals
    ret.gasPressed = cp.vl['VEHICLE_STATE']['ACCEL_PEDAL'] > 0
    ret.brakePressed = bool(cp.vl['VEHICLE_STATE']['BRAKE_PRESSED'])

    # steering: the EPS speed field has no sign, so take the sign from the angle change
    angle = cp.vl['EPS_STEERING']['STEER_ANGLE']
    self.steering_timestamp = cp.ts_nanos['EPS_STEERING']['COUNTER']
    sign = 1.0 if angle > self.steering_angle_last else (-1.0 if angle < self.steering_angle_last else 0.0)
    ret.steeringAngleDeg = angle
    ret.steeringRateDeg = sign * cp.vl['EPS_STEERING']['STEER_SPEED_ABS']
    self.steering_angle_last = angle
    ret.steeringTorqueEps = cp.vl['EPS_STEERING']['STEER_TORQUE_EPS']
    # the driver's torque: the reading minus the share that follows the EPS's own effort
    driver_torque_raw = cp.vl['EPS_STEERING']['STEER_TORQUE_DRIVER']
    eps_share = self.eps_torque_lagged.update(ret.steeringTorqueEps) / CarControllerParams.EPS_TORQUE_PER_DRIVER_TORQUE
    ret.steeringTorque = driver_torque_raw + eps_share
    # the torque reading is coarse: during an LCC override it only reached 2-3, but the EPS flagged the override itself.
    # The EPS also sets that flag whenever the car is above about 121 km/h, with or without the driver (99% of frames
    # above 121 km/h on a stock drive, and openpilot's own drive at 125 km/h), so above 118 km/h only the torque counts.
    eps_override = cp.vl['EPS_STEERING']['DRIVER_OVERRIDE'] and ret.vEgoRaw < 118 * CV.KPH_TO_MS
    self.driver_override_frames = self.driver_override_frames + 1 if eps_override else 0
    torque_pressed = self.update_steering_pressed(abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    ret.steeringPressed = torque_pressed or self.driver_override_frames >= 2
    # When to let go of the wheel: on the EPS's own flag, like stock LCC, or on the driver's torque. Not on the raw
    # reading, which read 5-7 whenever the EPS pushed 65-95 in a curve: letting go on it dropped the EPS to 0 and back
    # every 0.7 s (41 times in 14 min). The flag alone is not enough: above 118 km/h it is always set, and at walking
    # pace it stayed off while openpilot pulled the wheel from +324 to -203 deg through the driver's hands.
    self.driver_override = self.driver_override_frames >= 2 or torque_pressed
    # While the wheel follows openpilot the share estimate overshoots, so there it only removes torque, and the flag
    # needs torque against the EPS as well (see CarControllerParams.OVERRIDE_TRACKING_ERROR)
    tracking_torque = ret.steeringTorque if ret.steeringTorque * eps_share <= 0 else \
                      (driver_torque_raw if driver_torque_raw * eps_share > 0 else 0.)
    pressed = abs(tracking_torque) > CarControllerParams.STEER_DRIVER_ALLOWANCE
    self.tracking_pressed_cnt = int(np.clip(self.tracking_pressed_cnt + (1 if pressed else -1), 0, 11))
    opposing = tracking_torque * eps_share < 0 and abs(tracking_torque) >= CarControllerParams.OVERRIDE_OPPOSING_TORQUE
    self.tracking_override_frames = self.tracking_override_frames + 1 if eps_override and opposing else 0
    self.driver_override_tracking = self.tracking_override_frames >= 2 or self.tracking_pressed_cnt > 5
    # The EPS reports whether it receives ADAS_LKA (0x83): losing it after it was received means our steering frame is
    # missing or rejected (camera-unplug test). Not set before the camera's first frame after ignition.
    lka_received = bool(cp.vl['EPS_STEERING']['ADAS_LKA_RECEIVED'])
    self.lka_received_seen = self.lka_received_seen or lka_received
    ret.steerFaultTemporary = self.lka_received_seen and not lka_received

    # latest VCU frame, copied by the controller for the resume tap; None until received
    self.vehicle_state = dict(cp.vl['VEHICLE_STATE']) if cp.ts_nanos['VEHICLE_STATE']['COUNTER'] > 0 else None

    # gear
    ret.gearShifter = GEARS.get(int(cp.vl['VEHICLE_STATE']['GEAR']), GearShifter.unknown)

    # body
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl['BODY_CONTROL']['BLINKER_LEFT'] == 1,
                                                                      cp.vl['BODY_CONTROL']['BLINKER_RIGHT'] == 1)
    ret.doorOpen = bool(cp.vl['BODY_CONTROL']['DRIVER_DOOR_OPEN'])
    ret.seatbeltUnlatched = bool(cp.vl['SEATBELT']['DRIVER_SEATBELT_UNLATCHED'])

    # blind-spot radars: silent when stopped, so they are not timeout-checked (see get_can_parsers)
    ret.leftBlindspot = bool(cp.vl['BSD_LEFT']['OBJECT_DETECTED'])
    ret.rightBlindspot = bool(cp.vl['BSD_RIGHT']['OBJECT_DETECTED'])

    # stock ACC / LCC, read from the camera side
    ret.cruiseState.enabled = bool(cp.vl['POWERTRAIN_STATE']['ASSIST_ENGAGED'])
    # the driver's cancel push, so a cancel the car makes by itself can be told apart from the driver's
    prev_cancel = self.stalk_cancel
    self.stalk_cancel = int(cp.vl['POWERTRAIN_STATE']['STALK_PUSH']) == STALK_CANCEL
    ret.buttonEvents = create_button_events(int(self.stalk_cancel), int(prev_cancel), {1: ButtonType.cancel})
    # latest VCU frame, copied by the controller to cancel ACC; None until received
    self.powertrain_state = dict(cp.vl['POWERTRAIN_STATE']) if cp.ts_nanos['POWERTRAIN_STATE']['COUNTER'] > 0 else None
    # ACC_STATE: 1 not ready (Park, brake), 2 ready, 3 engaged, 5 accelerator override, 7 failure. Engaged also counts as
    # available so that an accelerator override (state 5 while engaged) does not raise wrongCarMode
    ret.cruiseState.available = ret.cruiseState.enabled or int(cp_cam.vl['ADAS_LKA']['ACC_STATE']) in (2, 3)
    ret.cruiseState.speed = cp_cam.vl['ADAS_LKA']['ACC_SET_SPEED'] * CV.KPH_TO_MS
    ret.cruiseState.speedCluster = ret.cruiseState.speed
    # With openpilot longitudinal, openpilot pulls away by itself after a stop: when the camera holds the car and waits
    # for the accelerator, the controller answers with a short accelerator press of its own (see
    # CarControllerParams.CAMERA_HOLD_ACCEL). With the stock ACC, the hold is reported and the driver resumes.
    ret.cruiseState.standstill = ret.cruiseState.enabled and ret.standstill and not self.CP.openpilotLongitudinalControl
    # shown as the lift-off notice, not as a low speed alert (see starpilot/car/leapmotor/events.py)
    ret.lowSpeedAlert = self.update_accel_hold(ret.gasPressed, ret.brakePressed, ret.cruiseState.enabled,
                                               int(cp_cam.vl['ADAS_LKA']['ACC_STATE']))
    # the camera's forward collision warning, shown by openpilot too
    ret.stockFcw = bool(cp_cam.vl['ROAD_SIGNS']['FCW'])
    # the camera's posted speed limit, as the cluster shows it; offered to the speed limit controller as the dashboard
    timestamp, expiry = parser_expiry(cp_cam, 'ROAD_SIGNS', 'SPEED_LIMIT')
    if timestamp > self.dashboard_limit.observation.observed_ns:
      status, value_mps = leapmotor_sign(int(cp_cam.vl['ROAD_SIGNS']['SPEED_LIMIT']))
      self.dashboard_limit.update(timestamp, status, value_mps, valid_until_ns=expiry)
    # latest camera frame, rebuilt by the controller; None until the camera's 0x83 has been received
    self.adas_lka_timestamp = cp_cam.ts_nanos['ADAS_LKA']['COUNTER']
    self.adas_lka = dict(cp_cam.vl['ADAS_LKA']) if cp_cam.ts_nanos['ADAS_LKA']['COUNTER'] > 0 else None

    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [("BSD_LEFT", float('nan')), ("BSD_RIGHT", float('nan'))], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
