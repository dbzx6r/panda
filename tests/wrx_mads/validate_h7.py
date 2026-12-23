"""PC-only Cuatro H7 validation. Inputs, SPI DMA, GPIO and CAN registers are simulated.

Execute the ELF's SPI, safety, CAN RX and TX code in Unicorn. A TXBAR
write records submission. The tests explicitly choose whether cancellation
wins or loses. Neither event is evidence of physical wire delivery.
"""

import contextlib
import io
import struct
import sys
from pathlib import Path
from typing import NamedTuple

from elftools.elf.elffile import ELFFile
from opendbc.can import CANPacker
from panda import Panda
from panda.python.spi import PandaSpiHandle
from unicorn import (
  UC_ARCH_ARM,
  UC_HOOK_MEM_INVALID,
  UC_HOOK_MEM_READ,
  UC_HOOK_MEM_WRITE,
  UC_MODE_MCLASS,
  UC_MODE_THUMB,
  UC_PROT_EXEC,
  UC_PROT_READ,
  Uc,
)
from unicorn.arm_const import (
  UC_ARM_REG_LR,
  UC_ARM_REG_PC,
  UC_ARM_REG_PRIMASK,
  UC_ARM_REG_R0,
  UC_ARM_REG_R1,
  UC_ARM_REG_SP,
  UC_ARM_REG_XPSR,
  UC_CPU_ARM_CORTEX_M7,
)

if not __debug__:
  raise RuntimeError("Run with assertions enabled")
# H725 addresses and FDCAN RAM layout from stm32h725xx.h and llfdcan_declarations.h.
CANS = (0x4000A000, 0x4000A400, 0x4000D400)
TXRAM = tuple(0x4000AC00 + i * 3384 + 46 * 72 for i in range(3))
IR, TXFQS, TXBAR, FULL, TFE = 0x50, 0xC4, 0xD0, 1 << 21, 1 << 11
# Offset of each UInt32 in the packed can_health_t (64 bytes, board/health.h).
TX_CNT, FWD_CNT, CHECKSUM_ERR = 25, 33, 37
TC, TCF = 1 << 9, 1 << 10
SP, STOP = 0x20020000, 0x080F0000
SIZE = 72


class Machine:
  def __init__(self, flipped):
    self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    self.cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M7)
    self.cpu.mem_map(0x08000000, 0x100000, UC_PROT_READ | UC_PROT_EXEC)
    for addr, size in (
      (0, 0x10000),
      (0x20000000, 0x20000),
      (0x24000000, 0x50000),
      (0x30000000, 0x8000),
      (0x38000000, 0x4000),
      (0x4000A000, 0x4000),
    ):
      self.cpu.mem_map(addr, size)
    with io.BytesIO(Path(sys.argv[1]).read_bytes()) as stream:
      elf = ELFFile(stream)
      assert elf["e_machine"] == "EM_ARM" and elf.little_endian
      table = elf.get_section_by_name(".symtab")
      self.sym = {s.name: s["st_value"] for s in table.iter_symbols()}
      self.sizes = {s.name: s["st_size"] for s in table.iter_symbols()}
      for seg in elf.iter_segments():
        if seg["p_type"] == "PT_LOAD" and seg["p_filesz"]:
          self.cpu.mem_write(seg["p_vaddr"], seg.data())
    assert "wrx_tx" in self.sym and self.sizes["can_health"] == 3 * 64
    assert struct.unpack("<III", self.read(self.sym["cans"], 12)) == CANS
    self.cpu.mem_map(self.u32(self.sym["USBx"]), 0x1000)  # no paused USB endpoint
    self.pending_tx = False
    self.cpu.mem_map(0xE000E000, 0x1000)
    self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.nvic, begin=0xE000E200, end=0xE000E23F)
    self.tx = []
    self.busy = [False] * 3
    self.destination = 2 if flipped else 0
    for base in CANS:
      self.write32(base + TXFQS, 1)
    self.irq_flags = [0] * 3
    self.cpu.hook_add(UC_HOOK_MEM_READ, self.mmio_read, begin=0x4000A000, end=0x4000DFFF)
    self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.mmio, begin=0x4000A000, end=0x4000DFFF)
    self.cpu.reg_write(UC_ARM_REG_XPSR, 1 << 24)
    self.call("enable_interrupts")
    self.call("enable_fpu")
    self.configuring = False
    for addr, size in ((0x40000000, 0x1000), (0x40013000, 0x1000), (0x40020000, 0x1000), (0x58020000, 0x3000)):
      self.cpu.mem_map(addr, size)
    self.cpu.mem_map(0x58000000, 0x1000)
    self.write32(0x58021010, 1 << 11)  # PE11 NSS high, SPI idle
    self.flipped = flipped
    self.seq = 0
    self.ack = []
    self.write32(0x58020C10, 3 << 4)  # GPIOD Cuatro identification straps.
    self.call("detect_board_type")
    assert self.u32(self.sym["current_board"]) == self.sym["board_cuatro"]
    assert self.read(self.sym["hw_type"], 1) == b"\x0a"
    self.call("crc32_init")
    self.call("refresh_can_tx_slots_available")
    self.call("can_set_orientation", int(flipped))
    assert self.read(self.sym["bus_config"] + 1, 1) == bytes([self.destination])

  def read(self, addr, n):
    return bytes(self.cpu.mem_read(addr, n))

  def u32(self, addr):
    return int.from_bytes(self.read(addr, 4), "little")

  def write32(self, addr, value):
    if addr - IR in CANS:
      i = CANS.index(addr - IR)
      self.irq_flags[i] |= value
      value = self.irq_flags[i]
    self.cpu.mem_write(addr, struct.pack("<I", value))

  def mmio_read(self, cpu, access, addr, size, value, unused):
    if addr - IR in CANS:
      # Firmware IR writes acknowledge the written bits. Peripheral
      # arrivals can raise further bits before the next CPU read.
      cpu.mem_write(addr, struct.pack("<I", self.irq_flags[CANS.index(addr - IR)]))

  def nvic(self, cpu, access, addr, size, value, _):
    irq = (21, 22, 160)[self.destination]
    assert addr == 0xE000E200 + (irq // 32) * 4 and size == 4 and value == (1 << (irq % 32))
    assert not self.pending_tx and not self.busy[self.destination]
    self.pending_tx = True

  def call(self, name, arg=0, arg2=0):
    uc = self.cpu
    uc.reg_write(UC_ARM_REG_SP, SP)
    uc.reg_write(UC_ARM_REG_LR, STOP | 1)
    uc.reg_write(UC_ARM_REG_R0, arg)
    uc.reg_write(UC_ARM_REG_R1, arg2)
    uc.emu_start(self.sym[name] | 1, STOP, count=2000000)
    assert uc.reg_read(UC_ARM_REG_PC) == STOP and uc.reg_read(UC_ARM_REG_SP) == SP, (
      name,
      hex(uc.reg_read(UC_ARM_REG_PC)),
    )
    assert self.read(self.sym["global_critical_depth"], 1) == b"\0"
    assert uc.reg_read(UC_ARM_REG_PRIMASK) == 0
    # TX add requests self-clear. Unserved IR bits stay pending.
    for base in CANS:
      self.write32(base + TXBAR, 0)
    return uc.reg_read(UC_ARM_REG_R0)

  def mmio(self, cpu, access, addr, size, value, _):
    if self.configuring:
      assert addr not in {b + TXBAR for b in CANS}
      return
    for i, base in enumerate(CANS):
      if addr == base + 0xA8:
        f = self.u32(base + 0xA4)
        n = f & 127
        assert n > 0 and value == ((f >> 8) & 63), (i, f, value)
        self.ack.append(i)
        self.write32(base + 0xA4, 0 if n == 1 else ((value + 1) % 44 << 8) | (n - 1))
        return
      if addr == base + IR:
        assert size == 4 and value in (0, 1, TFE, TFE | TC, TFE | TCF, TFE | TC | TCF, 8, 9, 1 << 25)
        self.irq_flags[i] &= ~value
        return
      if TXRAM[i] <= addr < TXRAM[i] + 16:
        return
      if addr == base + TXBAR:
        assert size == 4 and value == 1 and not self.busy[i]
        assert cpu.reg_read(UC_ARM_REG_PRIMASK) == 1
        header, dlc, body = struct.unpack("<II8s", self.read(TXRAM[i], 16))
        assert header & 0x3FFFF == 0 and dlc == ((8 << 16) | (int(getattr(self, "expect_fd", False)) << 21))
        self.tx.append((header >> 18, body, self.index(i)))
        self.busy[i] = True
        self.write32(base + TXFQS, FULL)
        return
    raise AssertionError(f"unknown MMIO {addr:#x} {value:#x}")

  def index(self, bus):
    return 2 - bus if self.flipped else bus

  def complete(self):
    for i in range(3):
      if self.busy[i]:
        self.busy[i] = False
        self.write32(CANS[i] + TXFQS, 1)
        self.write32(CANS[i] + IR, TFE)
        self.call(f"FDCAN{i + 1}_IT1_IRQ_Handler")

  def inject(self, frame, fd=False, *, complete=True):
    addr, data, bus = frame
    assert len(data) == 8 and addr < 2048 and bus < 3
    i = self.index(bus)
    self.expect_fd = fd
    self.cpu.mem_write(0x4000AC00 + i * 3384, struct.pack("<II8s", addr << 18, (8 << 16) | (int(fd) << 21), data))
    self.write32(CANS[i] + IR, 1)
    self.write32(CANS[i] + 0xA4, 1)
    before = len(self.ack)
    start = len(self.tx)
    self.call(f"FDCAN{i + 1}_IT0_IRQ_Handler")
    assert self.ack[before:] == [i]
    assert self.u32(CANS[i] + 0xA4) == 0
    if complete:
      self.complete()
    self.expect_fd = False
    assert self.read(self.sym["safety_redundancy_fault"], 1) == b"\0"
    assert self.u32(self.sym["tx_buffer_overflow"]) == getattr(self, "expected_overflow", 0)
    assert self.u32(self.sym["rx_buffer_overflow"]) == 0
    return self.tx[start:]

  def tick(self, us):
    self.write32(0x40000024, us & 0xFFFFFFFF)
    assert self.call("microsecond_timer_get") == us & 0xFFFFFFFF

  def transfer(self, raw, tx_remaining=0, sr=0, dma=0):
    # Simulated DMA supplies received bytes and its remaining count.
    # Run the original rising-edge handler and inspect its next DMA setup.
    self.cpu.mem_write(self.sym["spi_buf_rx"], raw)
    self.write32(0x40020444, 4096 - len(raw))
    self.write32(0x4002045C, tx_remaining)
    self.write32(0x40013414, sr)
    self.write32(0x40020400, dma)
    try:
      self.call("spi_cs_rising")
    except Exception:
      print("SPI", hex(self.cpu.reg_read(UC_ARM_REG_PC)), file=sys.stderr)
      raise
    assert self.u32(0x40020444) == 4096
    self.write32(0x40013414, 0)
    self.write32(0x40020400, 0)
    return self.u32(0x40020464), self.u32(0x4002045C)


class Emu(Machine):
  def write32(self, addr, value):
    if addr - TXFQS in CANS:
      value |= 2 << 16
    super().write32(addr, value)

  def finish_tx(self, mask, *, sent, cancelled):
    base = CANS[self.destination]
    assert self.u32(base + 0xCC) & mask
    if sent:
      self.write32(base + 0xD8, self.u32(base + 0xD8) | mask)
    if cancelled:
      self.write32(base + 0xDC, self.u32(base + 0xDC) | mask)
    self.write32(base + 0xCC, self.u32(base + 0xCC) & ~mask)

  def mmio(self, cpu, access, addr, size, value, unused):
    if addr - 0x18 in CANS and value & 2:  # Entering configuration clears transmission state.
      for reg in (0xCC, 0xD8, 0xDC):
        self.write32(addr - 0x18 + reg, 0)
    if self.configuring and addr - 0xD4 not in CANS:
      return super().mmio(cpu, access, addr, size, value, unused)
    for i, base in enumerate(CANS):
      start = TXRAM[i] - 2 * 72
      if start <= addr < start + 2 * 72:
        return
      if addr == base + 0xD4:
        assert i == self.destination and value in (1, 2) and self.u32(base + 0xCC) & value
        self.cancels += 1
        if self.finish_before_cancel:
          # TX completed between reading TXBRP and applying the cancel.
          # M_CAN sets TXBCF even if the buffer has just become idle.
          self.finish_tx(value, sent=True, cancelled=False)
          self.write32(base + 0xDC, self.u32(base + 0xDC) | value)
        elif not self.late:
          self.finish_tx(value, sent=False, cancelled=True)
        return
      if addr == base + 0xD0:
        if value == 4:
          return super().mmio(cpu, access, addr, size, 1, unused)
        assert cpu.reg_read(UC_ARM_REG_PRIMASK) == 1
        assert i == self.destination and value in (1, 2) and not self.u32(base + 0xCC) & value
        header, dlc, data = struct.unpack("<II8s", self.read(start + (value - 1) * 72, 16))
        assert header == 0x124 << 18 and dlc == 8 << 16
        assert data[0] == ((0x25 + sum(data[1:])) & 255)
        self.tx.append((0x124, data, 0))
        self.order.append((value, data))
        # M_CAN resets only this buffer's completion flags on TXBAR.
        for reg in (0xD8, 0xDC):
          self.write32(base + reg, self.u32(base + reg) & ~value)
        self.write32(base + 0xCC, self.u32(base + 0xCC) | value)
        if not self.hold & value:
          self.finish_tx(value, sent=True, cancelled=False)
        return
    return super().mmio(cpu, access, addr, size, value, unused)

  def __init__(self, flipped=False):
    self.hold = 0
    self.late = False
    self.finish_before_cancel = False
    self.cancels = 0
    self.order = []
    super().__init__(flipped)
    self.cpu.mem_map(0x40022000, 0x1000)  # ADC 1
    self.write32(0x40022000, 8)  # ADC EOS
    self.cpu.mem_map(0x1FF1E000, 0x1000)
    self.cpu.mem_map(0x58026000, 0x1000)
    self.cpu.mem_map(0x58006000, 0x1000)
    self.write32(0x1FF1E860, 1500)
    self.write32(0x40022140, 24000)
    self.cpu.hook_add(UC_HOOK_MEM_READ, self.adc, begin=0x40022000, end=0x400221FF)
    self.cpu.hook_add(UC_HOOK_MEM_INVALID, self.invalid)
    self.call("spi_init")
    self.nx = 0

  def adc(self, cpu, access, addr, size, value, _):
    if addr & 0xFF == 0:
      self.write32(addr, 0x1009)
    if addr & 0xFF == 8:
      self.write32(addr, self.u32(addr) & 0x7FFFFFFF)

  def invalid(self, cpu, access, addr, size, value, _):
    print("BAD", hex(addr), hex(cpu.reg_read(UC_ARM_REG_PC)), file=sys.stderr)
    return False

  @contextlib.contextmanager
  def acquire(self):
    yield self

  def xfer2(self, data):
    if data[0] == 0x81:
      self.read_id = struct.unpack_from("<I", data, 1)[0]
    addr, n = self.u32(0x40020464), self.u32(0x4002045C)
    assert 1 <= n <= 4096 and 1 <= len(data) <= 4096
    reply = self.read(addr, min(n, len(data))).ljust(len(data), b"\0")
    self.configuring = len(data) > 9 and data[0] == 0 and data[9] in (0xDC, 0xDF)
    self.transfer(bytes(data))
    for _ in range(420):
      if not any(self.busy):
        break
      self.complete()
    assert not any(self.busy)
    self.configuring = False
    self.nx += 1
    return reply

  xfer = xfer2


def host(m):
  p = Panda.__new__(Panda)
  p._handle = PandaSpiHandle.__new__(PandaSpiHandle)
  p._handle.dev = m
  p.can_rx_overflow_buffer = b""
  p.health_version, p.can_version = p.get_packets_versions()
  return p


class TxStats(NamedTuple):
  submitted: int
  cancel_requests: int
  sent: int
  cancelled: int
  sent_despite_cancel: int
  sent_without_cancel_flag: int
  unknown: int
  pending: int
  last_cancel_observation_us: int


def tx_stats(p, mask):
  # Read the validation firmware via SPI, without inspecting its C variables.
  stats = TxStats(*struct.unpack("<9I", p._handle.controlRead(Panda.REQUEST_IN, 0xA9, mask, 0, 36)))
  assert stats.pending in (0, 1)
  assert (
    stats.submitted
    == (stats.sent + stats.cancelled + stats.sent_despite_cancel + stats.sent_without_cancel_flag + stats.unknown + stats.pending)
    & 0xFFFFFFFF
  )
  return stats


def configured(flipped=False, mode=1024, param=0x109):
  m = Emu(flipped)
  p = host(m)
  m.tick(10000)
  p.set_safety_mode(19)
  p.set_alternative_experience(mode)
  p.set_safety_mode(11, param)
  return m, p


def angle(pack, active=True, bus=0):
  return pack("ES_LKAS_ANGLE", bus, {"LKAS_Output": 0.1 if active else 0.0, "LKAS_Request": active, "SET_3": 3})


def angle_packet(p, frame, acc=False, age_us=0):
  assert frame[0] == 0x124 and frame[2] == 0 and frame[1][1] & 0x10
  p._handle.bulkRead(0x81, 16384)
  return struct.pack("<IIB8s", p._handle.dev.read_id, age_us, 2 if acc else 1, frame[1])


def send_active(p, frame, acc=False):
  p._handle.bulkWrite(0x83, angle_packet(p, frame, acc))


def armed(flipped=False, acc=False):
  m, p = configured(flipped)
  assert p.health()["safety_param"] == 0x109
  pack = CANPacker("subaru_global_2017_generated").make_can_msg
  for i in range(36):
    m.tick(10000 + i * 10000)
    if i % 5 == 0:
      for name, values in (
        ("WRX_Cruise_Status", {"Cruise_On": i >= 25, "Cruise_Cancel": i == 25}),
        ("ES_Status", {"Cruise_Activated": acc and i >= 35}),
        ("ES_Distance", {"Cruise_Cancel": i == 25}),
        ("Cruise_Status", {"WRX_Gear_Indicator": 4}),
        ("ES_Brake", {}),
        ("Brake_Status", {}),
        ("WRX_Direction", {f"State_{j}": 1 for j in range(1, 5)}),
      ):
        m.inject(pack(name, 1, values))
    if i % 10 == 0:
      m.inject(pack("ES_DashStatus", 2, {"Cruise_On": i >= 25, "Display_Own_Car": i >= 25}))
      m.inject(pack("ES_LKAS_State", 2, {}))
      m.inject(pack("BodyInfo", 0, {}))
    if i % 6 == 0:
      m.inject(pack("BSD_RCTA", 0, {}))
    if i % 2 == 0:
      m.inject(pack("Steering_2", 0, {}))
      m.inject(pack("Steering_Torque", 0, {}))
      m.inject(pack("Wheel_Speeds", 1, dict.fromkeys(("FL", "FR", "RL", "RR"), 72)))
      m.inject(angle(pack, False, 2))
    m.inject(pack("Throttle", 0, {"Engine_RPM": 2200}))
    p.can_recv()
  assert not p.health()["controls_allowed_mads"]
  p.send_heartbeat(acc, True)
  assert p.health()["controls_allowed_mads"], p.health()
  m.tx.clear()
  return m, p, pack


def trial(flipped, event):
  acc = event == "acc_off"
  m, p, pack = armed(flipped, acc)
  base = CANS[m.destination]
  m.hold = 2
  m.write32(base + TXFQS, FULL)
  hostpack = CANPacker("subaru_global_2017_generated").make_can_msg
  f = angle(hostpack)
  if acc:
    m.tick(360100)  # Fresh source after the ACC rising edge at 360000.
  send_active(p, f, acc)
  assert len(m.order) == 1 and m.order[-1][0] == 2 and m.u32(base + 0xCC) == 2, (event, m.order, p.health())
  assert len(p.can_recv()) == 1
  # Another command cannot occupy the same cycle or wait in the ordinary ring.
  send_active(p, f, acc)
  assert len(m.order) == 1 and p.can_recv() == [(f[0], f[1], 192)]
  m.tick(361000)
  if event == "heartbeat":
    p.send_heartbeat(False, False)
    assert not p.health()["controls_allowed_mads"]
  elif event == "override":
    m.inject(pack("Steering_Torque", 0, {"Steer_Torque_Sensor": 151}))
  elif event == "main_off":
    m.inject(pack("WRX_Cruise_Status", 1, {"Cruise_On": False}))
  elif event == "acc_off":
    m.inject(pack("ES_Status", 1, {"Cruise_Activated": False}))
  elif event == "inactive":
    p.can_send(*angle(hostpack, False))
  elif event == "expired":
    m.tick(370000)
    m.inject(pack("Throttle", 0, {"Engine_RPM": 2200}))
  elif event == "silent":
    # TIM2 runs independently of the CAN and SPI receive paths.
    deadline = m.u32(0x40000034)
    assert deadline == 370000, deadline
    m.tick(deadline)
    m.call("wrx_deadline")
  elif event == "reset":
    p.set_safety_mode(0)
  elif event == "camera":
    cam = angle(pack, True, 2)
    assert m.inject(cam) == [(0x124, cam[1], 0)]
    assert m.order[-1] == (1, cam[1])
    assert not m.inject(cam)
    assert not p.health()["controls_allowed_mads"]
    p.can_send(*angle(hostpack, False))
    assert len(m.order) == 2
    release = angle(pack, False, 2)
    assert m.inject(release) == [(0x124, release[1], 0)]
  else:
    raise AssertionError(event)
  assert m.cancels == 1 and m.u32(base + 0xCC) == 0, (event, m.cancels, m.u32(base + 0xCC))
  m.write32(base + TXFQS, 1)
  m.write32(base + IR, TFE)
  m.call(f"FDCAN{m.destination + 1}_IT1_IRQ_Handler")
  assert sum(k == 2 for k, _ in m.order) == 1 and len([f for f in m.tx if f[0] == 0x124 and f[2] == 0]) == len(m.order)
  assert tx_stats(p, 2) == TxStats(1, 1, 0, 1, 0, 0, 0, 0, 0)
  print("PASS", flipped, event)


def source_checks(flipped):
  frame = angle(CANPacker("subaru_global_2017_generated").make_can_msg)
  m, p, pack = armed(flipped)
  p.can_send(*frame)
  assert not m.order  # untagged active frame
  old = angle_packet(p, frame)
  p._handle.bulkRead(0x81, 16384)
  p._handle.bulkWrite(0x83, old)
  assert not m.order
  send_active(p, frame, True)
  assert not m.order
  # Expiry is inclusive even if the camera interval is still open.
  late = angle_packet(p, frame, age_us=99000)
  m.tick(361000)
  p._handle.bulkWrite(0x83, late)
  assert not m.order
  m.hold = 2
  p._handle.bulkWrite(0x83, angle_packet(p, frame, age_us=99000))
  assert len(m.order) == 1 and m.u32(0x40000034) == 362000
  m.tick(362000)
  m.call("wrx_deadline")
  assert tx_stats(p, 2).cancelled == 1

  m, p, pack = armed(flipped)
  old = angle_packet(p, frame)
  m.tick(361000)
  m.inject(pack("ES_Status", 1, {"Cruise_Activated": True}))
  assert p.health()["controls_allowed"]
  p._handle.bulkWrite(0x83, old)
  assert not m.order
  m.tick(362000)
  # Even matching the new owner cannot renew a pre-transition source.
  p._handle.bulkWrite(0x83, angle_packet(p, frame, True, 2000))
  assert not m.order
  send_active(p, frame, True)
  assert len(m.order) == 1
  print("PASS source age, superseded read, untagged request and cruise transfer", flipped)


def policy_selection():
  for mode in (1024, 3072, 5120):
    for param in (0x109, 0x209):
      m, p = configured(mode=mode, param=param)
      state = p.health()
      assert (state["safety_mode"], state["safety_param"], state["alternative_experience"]) == (11, param, mode)
      p.send_heartbeat(False, True)
      assert not p.health()["controls_allowed_mads"]
      p.set_alternative_experience(0)
      assert p.health()["alternative_experience"] == mode
      p.set_safety_mode(11, param)
      assert p.health()["safety_mode"] == 0
  for mode, param in ((0, 0x109), (7168, 0x109), (1025, 0x109), (1024, 9), (1024, 0x119), (1024, 0x309)):
    m, p = configured(mode=mode, param=param)
    assert p.health()["safety_mode"] == 0, (mode, param)
    p.set_alternative_experience(1024)
    p.set_safety_mode(19)
    p.set_safety_mode(11, 0x109)
    assert p.health()["safety_mode"] == 0
  m, p = configured(mode=0, param=9)
  assert p.health()["safety_mode"] == 11
  p.set_safety_mode(19)
  m.cpu.mem_write(m.sym["hw_type"], b"\x09")
  p.set_alternative_experience(1024)
  p.set_safety_mode(11, 0x109)
  assert p.health()["safety_mode"] == 0
  for mask, index, size in ((3, 0, 36), (1, 1, 36), (2, 0, 32)):
    assert not p._handle.controlRead(Panda.REQUEST_IN, 0xA9, mask, index, size)
  print("PASS selection")


def factory_priority(flipped):
  m, p = configured(flipped)
  pack = CANPacker("subaru_global_2017_generated").make_can_msg
  base = CANS[m.destination]
  q = m.sym["can_tx1_q"]
  capacity = m.u32(q + 8)
  # No room in the ordinary FIFO or in the software ring.
  m.write32(base + TXFQS, FULL)
  m.write32(q, capacity - 1)
  m.write32(q + 4, 0)
  for i in range(35):
    m.tick(10000 + 20000 * i)
    f = angle(pack, i != 34, 2)
    assert m.inject(f) == [(0x124, f[1], 0)]
    assert not m.inject(f)
    assert m.u32(q) == capacity - 1 and m.u32(q + 4) == 0
  assert len(m.order) == 35 and all(k == 1 for k, _ in m.order)
  assert not m.inject(angle(pack, False, 2))
  f = angle(pack, True, 2)
  assert not m.inject((f[0], bytes([f[1][0] ^ 1]) + f[1][1:], 2))
  assert not m.inject(f, fd=True)
  assert not m.inject((f[0], f[1], 1))
  assert tx_stats(p, 1) == TxStats(35, 0, 35, 0, 0, 0, 0, 0, 0)
  print("PASS factory priority and counter wrap", flipped)


def factory_irq(m, flags):
  base = CANS[m.destination]
  assert m.u32(base + 0x54) & flags == flags  # IE
  assert m.u32(base + 0x58) & flags == flags  # ILS
  assert m.u32(base + 0xE0) == 1 and m.u32(base + 0xE4) == 1
  m.write32(base + IR, flags | 1)  # Unrelated RX must survive acknowledgement.
  m.call(f"FDCAN{m.destination + 1}_IT1_IRQ_Handler")
  assert m.irq_flags[m.destination] == 1


def factory_blocked(flipped):
  m, p = configured(flipped)
  base = CANS[m.destination]
  pack = CANPacker("subaru_global_2017_generated").make_can_msg
  hostpack = CANPacker("subaru_global_2017_generated").make_can_msg
  m.hold = 1
  m.late = True
  m.tick(0xFFFFFFFF - 9999)
  request = angle(pack, True, 2)
  assert m.inject(request) == [(0x124, request[1], 0)]
  assert m.u32(0x40000034) == 10000
  m.tick(9999)
  m.call("wrx_deadline")
  assert m.cancels == 0
  m.tick(10000)
  m.call("wrx_deadline")
  assert m.cancels == 1 and m.u32(base + 0xCC) == 1
  # The deadline has elapsed but hardware has not finished cancellation.
  release = angle(pack, False, 2)
  assert not m.inject(release)
  assert m.u32(base + 0xCC) == 1
  assert tx_stats(p, 1) == TxStats(1, 1, 0, 0, 0, 0, 0, 1, 0)
  m.tick(10200)
  m.finish_tx(1, sent=False, cancelled=True)
  m.hold = 0
  m.late = False
  # No other SPI or CAN input is required. The first release is still fresh.
  factory_irq(m, TCF)
  assert m.u32(0x40000034) == 30000
  assert m.order == [(1, request[1]), (1, release[1])]
  p.can_send(*angle(hostpack, False))
  assert len(m.order) == 2
  result = tx_stats(p, 1)
  assert result == TxStats(2, 1, 1, 1, 0, 0, 0, 0, 200), result
  m.tick(30000)
  assert not m.inject(angle(pack, False, 2))
  print("PASS blocked factory release and timer wrap", flipped)


def factory_waiting(flipped, case):
  m, p = configured(flipped)
  pack = CANPacker("subaru_global_2017_generated").make_can_msg
  base = CANS[m.destination]
  m.hold = 1
  m.late = True
  m.tick(200000)
  first = angle(pack, True, 2)
  assert m.inject(first) == [(0x124, first[1], 0)]
  m.tick(220000)
  waiting = angle(pack, case != "reset", 2)
  assert not m.inject(waiting)
  assert m.u32(base + 0xCC) == 1 and m.u32(0x40000034) == 240000
  m.tick(221000)
  assert not m.inject(waiting)
  assert m.u32(0x40000034) == 240000
  expected = [(1, first[1])]
  if case in ("invalid", "superseded", "conflict"):
    m.expected_overflow = 1
    newer = angle(pack, False, 2)
    if case == "invalid":
      assert not m.inject(newer, fd=True)
    elif case == "conflict":
      body = bytearray(waiting[1])
      body[1] ^= 0x10
      body[0] = (0x25 + sum(body[1:])) & 255
      assert not m.inject((0x124, bytes(body), 2))
    else:
      assert not m.inject(newer)
      expected.append((1, newer[1]))
  elif case == "shutdown":
    p.set_safety_mode(0)
    assert m.u32(base + 0xCC) == 0
    factory_irq(m, TCF)
    assert m.order == expected
    return
  elif case == "remap":
    m.call("can_set_orientation", int(not flipped))
  elif case != "expired":
    expected.append((1, waiting[1]))
  m.tick(240000 if case == "expired" else 239999)
  flags = {"sent": TC, "both": TC | TCF}.get(case, TCF)
  m.finish_tx(1, sent=bool(flags & TC), cancelled=bool(flags & TCF))
  m.hold = int(case == "reset")
  factory_irq(m, flags)
  factory_irq(m, flags)
  assert m.order == expected, (case, m.order)
  if case == "remap":
    # The old controller's IRQ no longer owns main. The next pending
    # check must discard the old payload before it can use the new bus.
    p.send_heartbeat(False, True)
    assert m.order == expected
  assert m.u32(m.sym["tx_buffer_overflow"]) == int(case in ("invalid", "expired", "remap", "superseded", "conflict"))
  assert not any(tx_stats(p, 2))
  if case == "reset":
    assert m.u32(base + 0xCC) == 1
    m.configuring = True
    m.call("can_clear_send", base, m.destination)
    m.configuring = False
    assert tx_stats(p, 1).unknown == 1
    m.hold = 0
    m.tick(240000)
    release = angle(pack, False, 2)
    assert m.inject(release) == [(0x124, release[1], 0)]
  print("PASS factory wait", case, flipped)


def cancel_race(flipped):
  m, p, pack = armed(flipped)
  m.hold = 2
  m.late = True
  send_active(p, angle(CANPacker("subaru_global_2017_generated").make_can_msg))
  base = CANS[m.destination]
  assert m.u32(base + 0xCC) == 2
  cam = angle(pack, True, 2)
  assert m.inject(cam) == [(0x124, cam[1], 0)]
  assert m.cancels == 1 and m.u32(base + 0xCC) == 2
  assert tx_stats(p, 2) == TxStats(1, 1, 0, 0, 0, 0, 0, 1, 0)
  # The controller confirms both successful transmission and cancellation.
  m.tick(360232)
  m.finish_tx(2, sent=True, cancelled=True)
  assert tx_stats(p, 1) == TxStats(1, 0, 1, 0, 0, 0, 0, 0, 0)
  result = tx_stats(p, 2)
  assert result == TxStats(1, 1, 0, 0, 1, 0, 0, 0, 232)
  assert tx_stats(p, 2) == result
  assert len(m.order) == 2 and (m.order[0][1][1] + 1) & 15 == cam[1][1] & 15
  assert not p.health()["controls_allowed_mads"]
  print("PASS late cancellation modeled, previous TX can escape", flipped)


def completed_before_cancel(flipped):
  m, p, pack = armed(flipped)
  m.hold = 2
  m.finish_before_cancel = True
  send_active(p, angle(CANPacker("subaru_global_2017_generated").make_can_msg))
  m.inject(pack("Steering_Torque", 0, {"Steer_Torque_Sensor": 151}))
  assert tx_stats(p, 2) == TxStats(1, 1, 0, 0, 1, 0, 0, 0, 0)
  print("PASS transmit just before cancellation", flipped)


def overlapping_cancels(flipped):
  m, p, pack = armed(flipped)
  m.hold = 3
  m.late = True
  send_active(p, angle(CANPacker("subaru_global_2017_generated").make_can_msg))
  m.tick(361000)
  m.inject(angle(pack, True, 2))
  m.tick(381000)
  m.call("wrx_deadline")
  for mask in (1, 2):
    assert tx_stats(p, mask) == TxStats(1, 1, 0, 0, 0, 0, 0, 1, 0)
  # Host won before cancellation was acknowledged. EyeSight was already on the wire.
  m.finish_tx(2, sent=True, cancelled=False)
  m.finish_tx(1, sent=True, cancelled=True)
  m.tick(381150)
  assert tx_stats(p, 1) == TxStats(1, 1, 0, 0, 1, 0, 0, 0, 150)
  assert tx_stats(p, 2) == TxStats(1, 1, 0, 0, 0, 1, 0, 0, 20150)
  print("PASS independent results and repeated cancellation", flipped)


def stopped_repeat(flipped, prior_idle, rollback=False):
  m, p, pack = armed(flipped)
  host_pack = CANPacker("subaru_global_2017_generated").make_can_msg
  m.inject(pack("Wheel_Speeds", 1, {}))
  m.inject(pack("Cruise_Status", 1, {"Clutch_Depressed": 1}))
  m.inject(pack("WRX_Direction", 1, {f"State_{j}": 3 if j == 4 else 1 for j in range(1, 5)}))
  if prior_idle:
    p.can_send(*angle(host_pack, False))
    assert tx_stats(p, 2).sent == 1
  m.tick(370000)
  m.inject(angle(pack, False, 2))
  m.hold = 2
  m.tick(389600)
  p.can_send(*angle(host_pack, False))
  assert tx_stats(p, 2).pending == 1
  m.tick(389900)
  m.inject(angle(pack, False, 2))
  assert tx_stats(p, 2).cancelled == 1
  m.inject(pack("Throttle", 0, {"Engine_RPM": 1200}))
  assert bool(p.health()["controls_allowed_mads"]) == prior_idle
  if rollback:
    m.inject(pack("Wheel_Speeds", 1, {"FL": 0.057}))
    assert not p.health()["controls_allowed_mads"]
  else:
    m.inject(pack("WRX_Direction", 1, {f"State_{j}": 1 for j in range(1, 5)}))
    m.inject(pack("Cruise_Status", 1, {"WRX_Gear_Indicator": 2}))
    m.inject(pack("Wheel_Speeds", 1, dict.fromkeys(("FL", "FR", "RL", "RR"), 72)))
    # Retained permission alone cannot clear the pending withdrawal.
    m.hold = 0
    send_active(p, angle(host_pack))
    assert tx_stats(p, 2).submitted == 1 + int(prior_idle)
    m.tick(409800)
    m.inject(angle(pack, False, 2))
    p.can_send(*angle(host_pack, False))
    assert tx_stats(p, 2).sent == 1 + int(prior_idle)
    m.tick(429700)
    m.inject(angle(pack, False, 2))
    send_active(p, angle(host_pack))
    assert tx_stats(p, 2).sent == 1 + 2 * int(prior_idle)
  print("PASS stopped inactive cancellation", flipped, prior_idle, rollback)


def lost_status(flipped):
  m, p = configured(flipped)
  pack = CANPacker("subaru_global_2017_generated").make_can_msg
  m.hold = 1
  m.late = True
  m.inject(angle(pack, True, 2))
  m.finish_tx(1, sent=False, cancelled=False)
  assert tx_stats(p, 1).pending == 1
  # Neither bit survived. Do not count successful delivery or withdrawal.
  m.inject(angle(pack, True, 2))
  assert tx_stats(p, 1) == TxStats(2, 0, 0, 0, 0, 0, 1, 1, 0)
  p.set_safety_mode(0)
  assert tx_stats(p, 1) == TxStats(2, 1, 0, 0, 0, 0, 2, 0, 0)
  print("PASS unknown on reuse and unresolved reset", flipped)


def host_reset(flip, active, result):
  m, p, pack = armed(flip)
  host = CANPacker("subaru_global_2017_generated").make_can_msg
  d = m.destination
  root = CANS[d]
  m.hold = 2
  if active:
    send_active(p, angle(host))
  else:
    p.can_send(*angle(host, False))
  assert tx_stats(p, 2).pending == 1
  p.can_recv()
  if result != "pending":
    m.finish_tx(2, sent=result == "sent", cancelled=result == "cancelled")
  writes = set()

  def observe(cpu, access, addr, size, value, copy):
    assert cpu.reg_read(UC_ARM_REG_PRIMASK) == 1
    assert m.read(m.sym["mpu_safety_depth"], 1) == b"\x01"
    writes.add(copy)

  hooks = []
  for name in ("safety_a", "safety_b"):
    start = m.sym[name]
    hooks.append(m.cpu.hook_add(UC_HOOK_MEM_WRITE, observe, name, begin=start, end=start + m.sizes[name] - 1))
  m.configuring = True
  m.call("can_clear_send", root, d)
  m.configuring = False
  for hook in hooks:
    m.cpu.hook_del(hook)
  expect_block = result != "sent"
  assert writes == ({"safety_a", "safety_b"} if expect_block else set()), writes
  assert m.read(m.sym["mpu_safety_depth"], 1) == b"\x00"
  assert m.read(m.sym["global_critical_depth"], 1) == b"\x00"
  assert all(m.u32(root + offset) == 0 for offset in (0xcc, 0xd8, 0xdc))
  stats = tx_stats(p, 2)
  assert not stats.pending and stats.submitted == 1
  assert stats.sent == (result == "sent")
  assert stats.unknown == (result in ("pending", "lost"))
  assert stats.cancelled == (result == "cancelled")
  assert p.health()["controls_allowed_mads"] and not p.health()["faults"]
  m.hold = 0

  def next_frame(i, enabled, expected):
    m.tick(360000 + i * 20000)
    m.inject(angle(pack, False, 2))
    p.can_recv()
    count = len(m.order)
    if enabled:
      send_active(p, angle(host))
    else:
      p.can_send(*angle(host, False))
    echoes = [f for f in p.can_recv() if f[0] == 0x124 and f[2] >= 128]
    assert len(echoes) == 1 and echoes[0][2] == (128 if expected else 192), (i, echoes)
    assert len(m.order) == count + int(expected)
    if expected:
      slot, data = m.order[-1]
      assert slot == 2 and bool(data[1] & 16) == enabled
  next_frame(1, True, not expect_block)
  if expect_block:
    next_frame(2, True, False)
    next_frame(3, False, True)
    assert tx_stats(p, 2).sent == 1
    next_frame(4, True, True)
    assert tx_stats(p, 2).sent == 2
  assert p.health()["controls_allowed_mads"] and not p.health()["faults"]
  print("PASS host reset", "flip", int(flip), "initial", "active" if active else "inactive", result,
        "next active", "refused until inactive" if expect_block else "accepted")


def can_reset(flipped):
  m, p, _ = armed(flipped)
  m.hold = 2
  send_active(p, angle(CANPacker("subaru_global_2017_generated").make_can_msg))
  m.configuring = True
  m.call("can_clear_send", CANS[1], 1)
  # A reset of another controller and a rate-limited reset do not retire this TX.
  m.call("can_clear_send", CANS[m.destination], m.destination)
  m.configuring = False
  assert tx_stats(p, 2) == TxStats(1, 0, 0, 0, 0, 0, 0, 1, 0)
  m.tick(470000)
  m.configuring = True
  m.call("can_clear_send", CANS[m.destination], m.destination)
  m.configuring = False
  assert tx_stats(p, 2) == TxStats(1, 0, 0, 0, 0, 0, 1, 0, 0)
  print("PASS controller reset and rate limit", flipped)


def remap(flipped):
  m, p = configured(flipped)
  m.hold = 1
  m.late = True
  pack = CANPacker("subaru_global_2017_generated").make_can_msg
  m.tick(0xFFFFFFFF - 20049)
  m.inject(angle(pack, True, 2))
  m.tick(0xFFFFFFFF - 49)
  m.call("wrx_deadline")
  m.finish_tx(1, sent=False, cancelled=True)
  m.call("can_set_orientation", int(not flipped))
  m.tick(70)
  p.set_safety_mode(0)
  # CAN reinitialization has discarded both controller status registers.
  assert m.u32(CANS[m.destination] + 0xDC) == 0
  assert tx_stats(p, 1) == TxStats(1, 1, 0, 1, 0, 0, 0, 0, 120)
  print("PASS original controller across remap and time wrap", flipped)


if __name__ == "__main__":
  policy_selection()
  for orientation in (False, True):
    source_checks(orientation)
    factory_priority(orientation)
    factory_blocked(orientation)
    for case in ("sent", "both", "expired", "invalid", "conflict", "superseded", "remap", "shutdown", "reset"):
      factory_waiting(orientation, case)
    cancel_race(orientation)
    completed_before_cancel(orientation)
    overlapping_cancels(orientation)
    stopped_repeat(orientation, False)
    stopped_repeat(orientation, True)
    stopped_repeat(orientation, True, rollback=True)
    lost_status(orientation)
    can_reset(orientation)
    for prior_active in (False, True):
      for outcome in ("pending", "lost", "cancelled", "sent"):
        host_reset(orientation, prior_active, outcome)
    remap(orientation)
    for event in ("camera", "override", "heartbeat", "main_off", "inactive", "expired", "silent", "acc_off", "reset"):
      trial(orientation, event)
