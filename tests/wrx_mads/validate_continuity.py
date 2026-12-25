"""Exercise the WRX development ELF's driving policy in the H7 emulator.

Run with python tests/wrx_mads/validate_continuity.py <panda_h7/main.elf>.
Inputs use raw WRX wheel codes, simulated CAN registers, and the SPI sender.
The observed transmit results are simulated and do not measure physical response.
"""
from validate_h7 import CANPacker, angle, armed, send_active, tx_stats

# First equal-wheel sample above 0.3 m/s, and an ordinary 10 mph sample,
# in 0.057 km/h units.
FLOOR, ROAD = 19, 283
# Gear, clutch, neutral. A press, the lever in neutral, coasting with the
# clutch up, and the delay before the car reports the new gear.
COASTING = ((3, True, False), (0, True, False), (0, True, True), (0, False, True), (0, False, False))


class Session:
  def __init__(self, flipped, acc=False):
    self.m, self.p, self.pack = armed(flipped, acc)
    assert "wrx_replay_only" not in self.m.sym
    self.host = CANPacker("subaru_global_2017_generated").make_can_msg
    self.ts = 360_000

  def granted(self):
    health = self.p.health()
    for key in ("safety_rx_invalid", "tx_buffer_overflow", "rx_buffer_overflow", "faults", "heartbeat_lost", "safety_rx_checks_invalid", "spi_error_count"):
      assert not health[key], (key, health)
    return health["controls_allowed_mads"]

  def wheels(self, raw):
    msg = self.pack("Wheel_Speeds", 1, dict.fromkeys(("FL", "FR", "RL", "RR"), raw * 0.057))
    assert all(((int.from_bytes(msg[1], "little") >> offset) & 0x1FFF) == raw for offset in (12, 25, 38, 51))
    self.m.inject(msg)

  def frame(self, raw, *, gear=1, clutch=False, neutral=False, brake=False, ambiguous=False, main=True, torque=0, acc=False, measured=0, gap=20_000,
            lkas=0, camera=False):
    self.ts += gap
    self.m.tick(self.ts)
    self.p.send_heartbeat(acc, True)
    for name, bus, values in (
      ("WRX_Cruise_Status", 1, {"Cruise_On": main}),
      ("ES_Status", 1, {"Cruise_Activated": acc}),
      ("ES_Distance", 1, {}),
      ("Cruise_Status", 1, {"WRX_Gear_Indicator": gear, "Clutch_Depressed": clutch}),
      ("ES_Brake", 1, {}),
      ("Brake_Status", 1, {"Brake": brake}),
      ("WRX_Direction", 1, {f"State_{j}": 3 if ambiguous and j == 4 else 1 for j in range(1, 5)}),
      ("ES_DashStatus", 2, {"Cruise_On": main, "Display_Own_Car": main}),
      ("ES_LKAS_State", 2, {"LKAS_Dash_State": lkas}),
      ("BodyInfo", 0, {}),
      ("BSD_RCTA", 0, {}),
      ("Steering_2", 0, {"Steering_Angle": measured}),
      ("Steering_Torque", 0, {"Steer_Torque_Sensor": torque}),
      ("Throttle", 0, {"Engine_RPM": 1200, "Neutral": neutral}),
    ):
      self.m.inject(self.pack(name, bus, values))
    self.wheels(raw)
    self.forwarded = self.m.inject(angle(self.pack, camera, 2))
    self.p.can_recv()
    self.m.tick(self.ts + 100)

  def command(self, accept, *, active=True, acc=False):
    f = angle(self.host, active)
    count = len(self.m.order)
    prior = tx_stats(self.p, 2)
    if active:
      send_active(self.p, f, acc)
    else:
      self.p.can_send(*f)
    echoes = [e for e in self.p.can_recv() if e[0] == 0x124 and e[2] >= 128]
    assert len(echoes) == 1 and echoes[0][2] == (128 if accept else 192), (accept, echoes, self.p.health())
    assert len(self.m.order) == count + accept
    stats = tx_stats(self.p, 2)
    assert stats.submitted == prior.submitted + accept and not stats.unknown
    if accept:
      slot, data = self.m.order[-1]
      assert slot == 2 and bool(data[1] & 16) == active and echoes[0][1] == data
      assert (stats.pending == 1) if self.m.hold & 2 else (stats.sent == prior.sent + 1)

  def stop(self, *, clutch=True):
    self.frame(ROAD)
    self.command(True)
    self.frame(ROAD)
    self.command(True, active=False)
    self.frame(0, gear=0, clutch=clutch, neutral=not clutch)
    assert self.granted()


def threshold(flipped):
  s = Session(flipped)
  for code in (0, 1, FLOOR - 1, FLOOR, 85, ROAD, FLOOR, FLOOR - 1, 0, FLOOR, ROAD):
    s.frame(code)
    s.command(code >= FLOOR)
  assert s.granted() and not s.p.health()["controls_allowed"]
  print("PASS independent entry, hold and withdrawal", flipped)


def low_speed(flipped, case):
  # One speed starts, holds and restarts steering, whatever came before.
  s = Session(flipped)
  s.frame(ROAD)
  s.command(True)
  s.frame(142)
  s.command(True)
  s.frame(FLOOR - 1, gear=0, clutch=True)
  s.command(False)
  s.frame(1, gear=0, clutch=True)
  s.command(True, active=False)
  if case in ("main_off", "rollback"):
    s.frame(FLOOR - 1, gear=0, clutch=True, main=case != "main_off", ambiguous=case == "rollback")
    assert not s.granted()
  s.frame(FLOOR, gear=0, clutch=True, brake=case == "brake", torque=81 if case == "override" else 0,
          measured=30 if case == "wheel_moved" else 0)
  s.command(case == "resume")
  if case != "resume":
    s.frame(FLOOR)
    s.command(True, active=False)
    s.frame(FLOOR)
    s.command(case in ("brake", "override", "wheel_moved"))
  print("PASS low speed", flipped, case)


def restart(flipped, case):
  s = Session(flipped)
  if case not in ("startup", "no_request", "rolling", "in_gear", "connected"):
    s.stop(clutch=case != "neutral")
  else:
    if case != "startup":
      s.frame(ROAD)
      if case != "no_request":
        s.command(True)
      s.frame(ROAD)
      s.command(True, active=False)
    s.frame(int(case == "rolling"), gear=int(case == "in_gear"), clutch=case not in ("connected", "rolling"), neutral=case == "rolling")
  assert s.granted()
  if case == "heartbeat":
    s.p.send_heartbeat(False, False)
    assert not s.granted()
  if case == "rollback":
    s.frame(0, gear=0, clutch=True, ambiguous=True)
    assert s.granted()
  blocked = case in ("rollback", "main_off", "brake", "override", "wheel_moved")
  for code in (FLOOR - 1, FLOOR, FLOOR - 1):
    s.frame(code, main=case != "main_off", brake=case == "brake", clutch=case == "rollback",
            ambiguous=case == "rollback", torque=81 if case == "override" else 0, measured=30 if case == "wheel_moved" else 0)
    s.command(code == FLOOR and not blocked)
  if case in ("rollback", "main_off"):
    assert not s.granted()
  print("PASS stop and restart", flipped, case)


def coast(flipped, case):
  s = Session(flipped)
  s.stop()
  brake = case != "launch"
  if case == "launch":
    codes = (FLOOR, 142, ROAD)
  else:
    s.frame(ROAD)
    s.command(True)
    codes = (1200, 565, ROAD, ROAD - 1, FLOOR)
  for code in codes:
    for gear, clutch, neutral in COASTING:
      s.frame(code, gear=gear, clutch=clutch, neutral=neutral, brake=brake)
      s.command(True)
  s.frame(FLOOR - 1, gear=0, clutch=True, brake=brake)
  s.command(False)
  s.frame(FLOOR - 1, gear=0, clutch=True, brake=brake)
  s.command(True, active=False)
  # Braking cannot start steering. Releasing the brake can, with the clutch still in.
  s.frame(ROAD, gear=0, clutch=True, brake=True)
  s.command(False)
  s.frame(ROAD, gear=0, clutch=True)
  s.command(True)
  assert s.granted() and not s.p.health()["controls_allowed"]
  print("PASS steering through brake, clutch and neutral", flipped, case)


def long_coast(flipped):
  s = Session(flipped)
  s.frame(ROAD)
  s.command(True)
  for i in range(250):  # 5 s, past the old shift limit
    gear, clutch, neutral = COASTING[1 + i // 50 % 4]
    s.frame(ROAD, gear=gear, clutch=clutch, neutral=neutral, brake=i % 100 < 50)
    s.command(True)
  print("PASS no time limit while rolling forward", flipped)


def acc_shift(flipped):
  s = Session(flipped, acc=True)
  s.frame(ROAD, gear=0, clutch=True, torque=81, acc=True)
  s.command(False, acc=True)
  print("PASS touch during an ACC shift withdraws", flipped)


def pending(flipped, case):
  s = Session(flipped)
  s.stop()
  s.frame(FLOOR)
  coasting = case.startswith("coast")
  if coasting:
    s.command(True)
    s.frame(FLOOR, gear=0, clutch=True, neutral=True)
  s.m.hold = 2
  s.command(True)
  s.m.tick(s.ts + 450)
  if case == "touch":
    # The frame already waiting for the bus survives a light touch only.
    s.m.inject(s.pack("Steering_Torque", 0, {"Steer_Torque_Sensor": 150}))
    stats = tx_stats(s.p, 2)
    assert stats.pending == 1 and not stats.cancelled
  if case in ("override", "touch"):
    s.m.inject(s.pack("Steering_Torque", 0, {"Steer_Torque_Sensor": 151}))
  elif case in ("coast_speed", "speed"):
    if coasting:
      # The frame already waiting for the bus survives the pedals.
      s.m.inject(s.pack("Brake_Status", 1, {"Brake": 1}))
      s.m.inject(s.pack("Cruise_Status", 1, {"WRX_Gear_Indicator": 0, "Clutch_Depressed": 0}))
      stats = tx_stats(s.p, 2)
      assert stats.pending == 1 and not stats.cancelled
    s.wheels(FLOOR - 1)
  elif case in ("coast_rollback", "coast_reverse"):
    if case == "coast_rollback":
      s.m.inject(s.pack("WRX_Direction", 1, {f"State_{j}": 3 for j in range(1, 5)}))
    else:
      s.m.inject(s.pack("BodyInfo", 0, {"WRX_Reverse": 1}))
  elif case == "camera":
    s.m.inject(angle(s.pack, False, 2))
  elif case == "factory":
    factory = angle(s.pack, True, 2)
    assert s.m.inject(factory) == [(0x124, factory[1], 0)]
    assert not s.m.inject(factory)
    assert tx_stats(s.p, 1).sent == 1
  else:
    raise ValueError(case)
  stats = tx_stats(s.p, 2)
  assert not stats.pending and stats.cancelled == 1 and not stats.unknown
  s.m.hold = 0
  if case in ("factory", "coast_rollback", "coast_reverse"):
    assert not s.granted()
  else:
    raw = ROAD if coasting else FLOOR
    s.frame(raw)
    assert s.granted()
    s.command(False)
    s.frame(raw)
    s.command(True, active=False)
    s.frame(raw)
    s.command(True)
  print("PASS queued withdrawal", flipped, case)


def touch(flipped, torque, acc):
  s = Session(flipped, acc=acc)
  s.frame(ROAD, acc=acc)
  s.command(True, acc=acc)
  held = abs(torque) <= 150
  # frame() is 20 ms, so the sixth sample is 100 ms after the first.
  for i in range(8):
    s.frame(ROAD, torque=torque, acc=acc)
    s.command(held and i < 5, acc=acc)
  s.frame(ROAD, acc=acc)
  s.command(False, acc=acc)  # an inactive command comes first
  s.frame(ROAD, acc=acc)
  s.command(True, active=False)
  # A touch cannot start steering, however brief.
  s.frame(ROAD, torque=81 if torque > 0 else -81, acc=acc)
  s.command(False, acc=acc)
  s.frame(ROAD, acc=acc)
  s.command(True, acc=acc)
  print("PASS brief touch and release", flipped, torque, "ACC" if acc else "independent")


def acc_owner(flipped):
  s = Session(flipped, acc=True)
  for code in (ROAD - 1, FLOOR, FLOOR - 1):
    s.frame(code, acc=True)
    assert s.p.health()["controls_allowed"]
    s.command(False)  # Independent source cannot take over from ACC.
    s.command(True, acc=True)
  print("PASS ACC retains its own authority", flipped)


def lost_history(flipped, acc):
  s = Session(flipped, acc=acc)
  s.frame(ROAD, acc=acc)
  s.command(True, acc=acc)
  if not acc:
    s.p.send_heartbeat(False, False)
    assert not s.granted()
    s.command(False)
  # Neither a former grant nor ACC can start steering with the brake held.
  s.frame(ROAD, brake=not acc)
  assert s.granted() and not s.p.health()["controls_allowed"]
  s.command(acc)
  s.frame(ROAD)
  s.command(True)
  print("PASS return after", "ACC handoff" if acc else "lost heartbeat", flipped)


def camera_steering(flipped):
  # With LKAS on and ACC set, the camera keeps asking to steer. It never may.
  s = Session(flipped, acc=True)
  s.frame(ROAD, acc=True, lkas=1)
  s.command(True, acc=True)
  for _ in range(150):  # longer than the time limit after switching off
    s.frame(ROAD, acc=True, lkas=2, camera=True)
    assert not s.forwarded
    s.command(True, acc=True)
  # A driver override releases the wheel. The camera must not take it then either.
  for _ in range(10):
    s.frame(ROAD, acc=True, lkas=2, camera=True, torque=200)
    assert not s.forwarded
    s.command(True, active=False)
  s.frame(ROAD, acc=True, lkas=2, camera=True)
  s.command(True, acc=True)
  # Switched off: openpilot is refused at once and the camera's last requests are dropped.
  for _ in range(50):
    s.frame(ROAD, acc=True, lkas=0, camera=True)
    assert not s.forwarded
    s.command(True, active=False)
  s.frame(ROAD, acc=True, lkas=0)
  s.command(False, acc=True)
  assert tx_stats(s.p, 1).submitted == 0
  print("PASS camera steering dropped with LKAS on", flipped)


def camera_unexpected(flipped):
  # Without the setting, the camera still wins and openpilot is refused.
  s = Session(flipped, acc=True)
  for lkas, count in ((0, 5), (2, 1)):
    for _ in range(count):
      s.frame(ROAD, acc=True, lkas=lkas, camera=True)
      assert bool(s.forwarded) == (lkas == 0)
      if lkas == 0:
        s.command(False, active=False)
  # Taking over from the camera needs a release first.
  s.command(False, acc=True)
  s.frame(ROAD, acc=True, lkas=2, camera=True)
  assert not s.forwarded
  s.command(True, active=False)
  print("PASS camera steering without LKAS", flipped)


if __name__ == "__main__":
  for orientation in (False, True):
    threshold(orientation)
    for scenario in ("startup", "no_request", "rolling", "in_gear", "connected", "heartbeat", "rollback",
                     "main_off", "brake", "override", "wheel_moved", "neutral", "clutch"):
      restart(orientation, scenario)
    for scenario in ("resume", "main_off", "rollback", "brake", "override", "wheel_moved"):
      low_speed(orientation, scenario)
    for scenario in ("launch", "slowdown"):
      coast(orientation, scenario)
    long_coast(orientation)
    acc_shift(orientation)
    for scenario in ("speed", "coast_speed", "coast_rollback", "coast_reverse", "override", "touch", "camera", "factory"):
      pending(orientation, scenario)
    for torque in (81, -81, 150, -150, 151, -151):
      for cruise in (False, True):
        touch(orientation, torque, cruise)
    acc_owner(orientation)
    camera_steering(orientation)
    camera_unexpected(orientation)
    lost_history(orientation, False)
    lost_history(orientation, True)
