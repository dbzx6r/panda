"""Exercise the WRX development ELF's driving policy in the H7 emulator.

Run with python tests/wrx_mads/validate_continuity.py <panda_h7/main.elf>.
Inputs use raw WRX wheel codes, simulated CAN registers, and the SPI sender.
The observed transmit results are simulated and do not measure physical response.
"""
from validate_h7 import CANPacker, angle, armed, send_active, tx_stats

# First equal-wheel samples above 3 and 10 mph in 0.057 km/h units.
HOLD, ENTRY = 85, 283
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

  def frame(self, raw, *, gear=1, clutch=False, neutral=False, brake=False, ambiguous=False, main=True, torque=0, acc=False, measured=0, gap=20_000):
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
      ("ES_LKAS_State", 2, {}),
      ("BodyInfo", 0, {}),
      ("BSD_RCTA", 0, {}),
      ("Steering_2", 0, {"Steering_Angle": measured}),
      ("Steering_Torque", 0, {"Steer_Torque_Sensor": torque}),
      ("Throttle", 0, {"Engine_RPM": 1200, "Neutral": neutral}),
    ):
      self.m.inject(self.pack(name, bus, values))
    self.wheels(raw)
    self.m.inject(angle(self.pack, False, 2))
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
    self.frame(ENTRY)
    self.command(True)
    self.frame(ENTRY)
    self.command(True, active=False)
    self.frame(0, gear=0, clutch=clutch, neutral=not clutch)
    assert self.granted()


def threshold(flipped):
  s = Session(flipped)
  for code in (0, HOLD - 1, HOLD, 142, ENTRY - 1, ENTRY):
    s.frame(code)
    s.command(code >= ENTRY)
  assert s.granted() and not s.p.health()["controls_allowed"]
  for code, allowed in ((ENTRY - 1, True), (142, True), (HOLD, True), (HOLD - 1, False), (0, False), (HOLD, False), (ENTRY - 1, False), (ENTRY, True)):
    s.frame(code)
    s.command(allowed)
  print("PASS independent entry, hold and withdrawal", flipped)


def near_stop(flipped, case):
  s = Session(flipped)
  s.frame(ENTRY)
  s.command(True)
  s.frame(142)
  if case == "above_floor":
    s.command(True, active=False)
  else:
    s.command(True)
    s.frame(HOLD - 1, gear=0, clutch=True)
    s.command(False)
    s.frame(1, gear=0, clutch=True)
    s.command(True, active=False)
  if case == "main_off":
    s.frame(HOLD - 1, main=False)
    assert not s.granted()
  if case == "rollback":
    s.frame(HOLD - 1, gear=0, clutch=True, ambiguous=True)
    assert not s.granted()
  allowed = case == "resume"
  s.frame(HOLD, gear=0, clutch=True, brake=case == "brake", torque=81 if case == "override" else 0)
  s.command(allowed)
  if case == "resume":
    s.frame(ENTRY - 1)
    s.command(True)
  if case in ("brake", "above_floor"):
    s.frame(ENTRY - 1)
    s.command(True, active=False)
    s.frame(ENTRY - 1)
    s.command(case == "brake")
  print("PASS near-stop", flipped, case)


def restart(flipped, case):
  s = Session(flipped)
  if case not in ("startup", "no_request", "no_witness", "rolling", "in_gear", "connected"):
    s.stop(clutch=case != "neutral")
  else:
    if case != "startup":
      s.frame(ENTRY)
      if case != "no_request":
        s.command(True)
      if case != "no_witness":
        s.frame(ENTRY)
        s.command(True, active=False)
    s.frame(int(case == "rolling"), gear=int(case == "in_gear"), clutch=case not in ("connected", "rolling"), neutral=case == "rolling")
  assert s.granted()
  if case in ("neutral", "clutch", "rolling"):
    for code in (HOLD - 1, HOLD, HOLD - 1):
      s.frame(code)
      s.command(code == HOLD)
  else:
    if case == "heartbeat":
      s.p.send_heartbeat(False, False)
      assert not s.granted()
    if case == "back_at_entry":
      s.frame(ENTRY)
    if case == "rollback":
      s.frame(0, gear=0, clutch=True, ambiguous=True)
      assert s.granted()
    s.frame(HOLD, main=case != "main_off", brake=case == "brake", clutch=case == "rollback",
            ambiguous=case == "rollback", torque=81 if case == "override" else 0, measured=30 if case == "wheel_moved" else 0)
    s.command(False)
    if case in ("rollback", "main_off"):
      assert not s.granted()
  print("PASS qualified stop and restart", flipped, case)


def coast(flipped, case):
  s = Session(flipped)
  s.stop()
  brake = case != "launch"
  if case == "launch":
    codes = (HOLD, 142, ENTRY)
  else:
    s.frame(ENTRY)
    s.command(True)
    codes = (1200, 565, ENTRY, ENTRY - 1, HOLD)
  for code in codes:
    for gear, clutch, neutral in COASTING:
      s.frame(code, gear=gear, clutch=clutch, neutral=neutral, brake=brake)
      s.command(True)
  s.frame(HOLD - 1, gear=0, clutch=True, brake=brake)
  s.command(False)
  s.frame(HOLD - 1, gear=0, clutch=True, brake=brake)
  s.command(True, active=False)
  # Braking cannot start steering. Releasing the brake can, with the clutch still in.
  s.frame(ENTRY, gear=0, clutch=True, brake=True)
  s.command(False)
  s.frame(ENTRY, gear=0, clutch=True)
  s.command(True)
  assert s.granted() and not s.p.health()["controls_allowed"]
  print("PASS steering through brake, clutch and neutral", flipped, case)


def long_coast(flipped):
  s = Session(flipped)
  s.frame(ENTRY)
  s.command(True)
  for i in range(250):  # 5 s, past the old shift limit
    gear, clutch, neutral = COASTING[1 + i // 50 % 4]
    s.frame(ENTRY, gear=gear, clutch=clutch, neutral=neutral, brake=i % 100 < 50)
    s.command(True)
  print("PASS no time limit while rolling forward", flipped)


def acc_shift(flipped):
  s = Session(flipped, acc=True)
  s.frame(ENTRY, gear=0, clutch=True, torque=81, acc=True)
  s.command(False, acc=True)
  print("PASS touch during an ACC shift withdraws", flipped)


def pending(flipped, case):
  s = Session(flipped)
  s.stop()
  s.frame(HOLD)
  coasting = case.startswith("coast")
  if coasting:
    s.command(True)
    s.frame(HOLD, gear=0, clutch=True, neutral=True)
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
    s.wheels(HOLD - 1)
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
    raw = ENTRY if coasting else HOLD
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
  s.frame(ENTRY, acc=acc)
  s.command(True, acc=acc)
  held = abs(torque) <= 150
  # frame() is 20 ms, so the sixth sample is 100 ms after the first.
  for i in range(8):
    s.frame(ENTRY, torque=torque, acc=acc)
    s.command(held and i < 5, acc=acc)
  s.frame(ENTRY, acc=acc)
  s.command(False, acc=acc)  # an inactive command comes first
  s.frame(ENTRY, acc=acc)
  s.command(True, active=False)
  # A touch cannot start steering, however brief.
  s.frame(ENTRY, torque=81 if torque > 0 else -81, acc=acc)
  s.command(False, acc=acc)
  s.frame(ENTRY, acc=acc)
  s.command(True, acc=acc)
  print("PASS brief touch and release", flipped, torque, "ACC" if acc else "independent")


def acc_owner(flipped):
  s = Session(flipped, acc=True)
  for code in (ENTRY - 1, HOLD, HOLD - 1):
    s.frame(code, acc=True)
    assert s.p.health()["controls_allowed"]
    s.command(False)  # Independent source cannot take over from ACC.
    s.command(True, acc=True)
  print("PASS ACC retains its own authority", flipped)


def lost_history(flipped, acc):
  s = Session(flipped, acc=acc)
  s.frame(ENTRY, acc=acc)
  s.command(True, acc=acc)
  s.frame(ENTRY - 1, acc=acc)
  s.command(True, acc=acc)
  if not acc:
    s.p.send_heartbeat(False, False)
    assert not s.granted()
  s.frame(ENTRY - 1)
  assert s.granted() and not s.p.health()["controls_allowed"]
  s.command(False)
  s.frame(ENTRY)
  s.command(True)
  print("PASS prior request cannot carry through", "ACC handoff" if acc else "lost heartbeat", flipped)


if __name__ == "__main__":
  for orientation in (False, True):
    threshold(orientation)
    for scenario in ("startup", "no_request", "no_witness", "rolling", "in_gear", "connected", "heartbeat", "back_at_entry", "rollback",
                     "main_off", "brake", "override", "wheel_moved", "neutral", "clutch"):
      restart(orientation, scenario)
    for scenario in ("resume", "above_floor", "main_off", "rollback", "brake", "override"):
      near_stop(orientation, scenario)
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
    lost_history(orientation, False)
    lost_history(orientation, True)
