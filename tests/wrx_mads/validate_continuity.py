"""Exercise the WRX development ELF's continuity policy in the H7 emulator.

Run with python tests/wrx_mads/validate_continuity.py <panda_h7/main.elf>.
Inputs use raw WRX wheel codes, simulated CAN registers, and the SPI sender.
The observed transmit results are simulated and do not measure physical response.
"""
from validate_h7 import CANPacker, angle, angle_packet, armed, send_active, tx_stats

# First equal-wheel samples above 3 and 10 mph in 0.057 km/h units.
HOLD, ENTRY = 85, 283
SHIFT = ENTRY


class Session:
  def __init__(self, flipped, acc=False):
    self.m, self.p, self.pack = armed(flipped, acc)
    assert not {"wrx_shift_replay_only", "wrx_replay_only"} & self.m.sym.keys()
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
  if case in ("neutral", "clutch"):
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
    s.frame(HOLD, main=case != "main_off", brake=case == "brake", clutch=case in ("held_clutch", "rollback"), neutral=case == "still_neutral",
            ambiguous=case == "rollback", torque=81 if case == "override" else 0, measured=30 if case == "wheel_moved" else 0)
    s.command(False)
    if case in ("rollback", "main_off"):
      assert not s.granted()
  print("PASS qualified stop and restart", flipped, case)


def shift(flipped, code):
  s = Session(flipped)
  s.stop()
  s.frame(HOLD)
  s.command(True)
  s.frame(code)
  s.command(True)
  s.frame(code, gear=0, clutch=True, neutral=True)
  s.command(code >= SHIFT)
  assert s.granted() and not s.p.health()["controls_allowed"]
  if code >= SHIFT:
    s.frame(code, gear=0, clutch=True, neutral=True)
    s.command(True)
    s.frame(code, gear=2)
    s.command(True)
  print("PASS clutch after launch", flipped, code)


def shift_floor(flipped, during):
  s = Session(flipped)
  s.frame(ENTRY)
  s.command(True)
  # In-gear steering can continue below entry speed. Shift carry cannot.
  s.frame(SHIFT if during else SHIFT - 1)
  s.command(True)
  # frame() delivers the clutch edge before the new wheel sample. An
  # increase on that sample cannot retroactively qualify the edge.
  s.frame(SHIFT, gear=0, clutch=True, neutral=True)
  s.command(during)
  if during:
    # A brief dip and recovery between commands must end the hold.
    s.m.tick(s.ts + 450)
    s.wheels(SHIFT - 1)
    s.m.tick(s.ts + 900)
    s.wheels(SHIFT)
  s.frame(SHIFT, gear=0, clutch=True, neutral=True)
  s.command(False)
  s.frame(SHIFT, gear=0, clutch=True, neutral=True)
  s.command(True, active=False)
  s.frame(SHIFT, gear=0, clutch=True, neutral=True)
  s.command(False)
  assert s.granted() and not s.p.health()["controls_allowed"]
  s.frame(SHIFT, gear=2)
  s.command(True)
  print("PASS no mid-shift restart after speed drop", "during" if during else "before", "clutch-in", flipped)


def active_shift(flipped, *, neutral=True):
  s = Session(flipped)
  for _ in range(2):
    s.frame(SHIFT)
    s.command(True)
  s.frame(SHIFT, gear=0, clutch=True, neutral=neutral)
  s.command(True)
  return s


def final_release(flipped, case):
  s = active_shift(flipped, neutral=case != "no_neutral")
  if case != "late_clear":
    s.frame(SHIFT, gear=0, clutch=True)
    s.command(True)
  # Cruise_Status arrives before Throttle. Clearing neutral after the
  # clutch release is too late to establish the final gear indication gap.
  s.frame(SHIFT, gear=0)
  expected = case == "confirmed"
  s.command(expected)
  if expected:
    for _ in range(11):
      s.frame(SHIFT, gear=0)
      s.command(True)
    s.frame(SHIFT, gear=2)
    s.command(True)
  assert s.granted() and not s.p.health()["controls_allowed"]
  print("PASS shift release", flipped, case)


def double_clutch(flipped, case):
  s = active_shift(flipped)
  s.frame(SHIFT, gear=0, neutral=True)
  if case == "steer_in_neutral":
    s.command(False)
    print("PASS no steering in clutch-up neutral", flipped)
    return
  if case != "no_inactive":
    if case == "cancel_inactive":
      s.m.hold = 2
    s.command(True, active=False)
  if case in ("just_before", "timeout"):
    for _ in range(7):
      s.frame(SHIFT, gear=0, neutral=True)
      s.command(True, active=False)
  gap = {"just_before": 9_999, "timeout": 10_000}.get(case, 20_000)
  s.frame(SHIFT, gear=0, clutch=True, neutral=True, gap=gap)
  if case == "cancel_inactive":
    assert tx_stats(s.p, 2).cancelled == 1
    s.m.hold = 0
  if case == "source_edge":
    # The second press was 100 us ago. A fresh SPI read must not renew
    # an angle generated before the press or at the same timestamp.
    count = len(s.m.order)
    for age in (101, 100, 99):
      f = angle(s.host)
      s.p._handle.bulkWrite(0x83, angle_packet(s.p, f, age_us=age))
      replies = [e for e in s.p.can_recv() if e[0] == 0x124 and e[2] >= 128]
      assert len(replies) == 1 and replies[0][2] == (128 if age < 100 else 192)
      assert len(s.m.order) == count + (age < 100)
  else:
    s.command(case in ("just_before", "third_press", "final_release"))
  if case == "third_press":
    s.frame(SHIFT, gear=0, neutral=True)
    s.command(True, active=False)
    s.frame(SHIFT, gear=0, clutch=True, neutral=True)
    s.command(False)
  if case == "final_release":
    s.frame(SHIFT, gear=0, clutch=True)
    s.command(True)
    s.frame(SHIFT, gear=0)
    s.command(True)
    s.frame(SHIFT, gear=2)
    s.command(True)
  assert s.granted() and not s.p.health()["controls_allowed"]
  print("PASS double clutch", flipped, case)


def pending_release(flipped, case):
  s = active_shift(flipped)
  started = s.ts
  near_limit = case in ("original_deadline", "second_deadline")
  if near_limit:
    # Keep input and command ages below their freshness limits while
    # approaching the original 3 s boundary without restarting its timer.
    for _ in range(49):
      s.frame(SHIFT, gear=0, clutch=True, neutral=True, gap=60_000)
      s.command(True)
  if case == "second_deadline":
    s.frame(SHIFT, gear=0, neutral=True)
    s.command(True, active=False)
    s.frame(SHIFT, gear=0, clutch=True, neutral=True, gap=30_000)
  else:
    s.frame(SHIFT, gear=0, clutch=True)
    s.command(True)
    s.frame(SHIFT, gear=0, gap=30_000 if near_limit else 20_000)
  if case == "release_deadline":
    for _ in range(12):
      s.command(True)
      s.frame(SHIFT, gear=0)
  s.m.hold = 2
  s.command(True)
  if case in ("brake", "override", "main_off"):
    s.m.tick(s.ts + 450)
    if case == "brake":
      s.m.inject(s.pack("Brake_Status", 1, {"Brake": 1}))
    elif case == "override":
      s.m.inject(s.pack("Steering_Torque", 0, {"Steer_Torque_Sensor": 81}))
    else:
      s.m.inject(s.pack("WRX_Cruise_Status", 1, {"Cruise_On": False}))
  else:
    deadline = started + 3_000_000 if near_limit else started + 40_000 + 250_000
    assert s.m.u32(0x40000034) == deadline
    s.m.tick(deadline - 1)
    s.m.call("wrx_deadline")
    assert tx_stats(s.p, 2).pending == 1
    s.m.tick(deadline)
    s.m.call("wrx_deadline")
  stats = tx_stats(s.p, 2)
  assert not stats.pending and stats.cancelled == 1 and not stats.unknown
  print("PASS pending shift withdrawal", flipped, case)


def pending(flipped, case):
  s = Session(flipped)
  s.stop()
  s.frame(HOLD)
  if case in ("shift_speed", "shift_brake"):
    s.command(True)
    s.frame(SHIFT)
    s.command(True)
    s.frame(SHIFT, gear=0, clutch=True, neutral=True)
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
  elif case == "shift_brake":
    s.m.inject(s.pack("Brake_Status", 1, {"Brake": 1}))
  elif case in ("shift_speed", "speed"):
    s.wheels((SHIFT if case == "shift_speed" else HOLD) - 1)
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
  if case == "factory":
    assert not s.granted()
  else:
    raw = SHIFT if case.startswith("shift") else HOLD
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
                     "main_off", "brake", "held_clutch", "still_neutral", "override", "wheel_moved", "neutral", "clutch"):
      restart(orientation, scenario)
    for speed in (HOLD, 142, SHIFT - 1, SHIFT, 451, 452, 500, 564, 565, 700):
      shift(orientation, speed)
    for during_shift in (False, True):
      shift_floor(orientation, during_shift)
    for scenario in ("confirmed", "no_neutral", "late_clear"):
      final_release(orientation, scenario)
    for scenario in ("steer_in_neutral", "no_inactive", "cancel_inactive", "just_before", "timeout", "source_edge", "third_press", "final_release"):
      double_clutch(orientation, scenario)
    for scenario in ("release_deadline", "original_deadline", "second_deadline", "brake", "override", "main_off"):
      pending_release(orientation, scenario)
    for scenario in ("speed", "shift_speed", "shift_brake", "override", "touch", "camera", "factory"):
      pending(orientation, scenario)
    for torque in (81, -81, 150, -150, 151, -151):
      for cruise in (False, True):
        touch(orientation, torque, cruise)
    acc_owner(orientation)
    lost_history(orientation, False)
    lost_history(orientation, True)
