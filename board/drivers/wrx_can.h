#pragma once

// WRX H7 validation target only. Dedicated M_CAN buffers are cancellable.
// Buffer 0 is reserved for EyeSight and buffer 1 for the periodic sender.
// The ordinary FIFO and its software ring never hold a WRX steering frame.
#define WRX_HOST_TX 2U
#define WRX_CAMERA_PERIOD_US 20000U
#define WRX_SOURCE_LIMIT_US 100000U

// SPI 0x83 only. The on-wire CAN frame never contains transport metadata.
typedef struct {
  uint32_t read_id;
  uint32_t age_us;
  uint8_t owner;  // 1 independent, 2 cruise
  uint8_t data[8];
} __attribute__((packed)) WrxAngle;

typedef struct {
  bool seen;
  bool host_slot;
  bool factory_active;
  bool factory_waiting;
  uint8_t factory_src;
  CANPacket_t factory_frame;
  bool host_submitted;
  bool host_active;
  bool host_stopped_idle;
  bool host_acc;
  uint8_t counter;
  uint32_t camera_ts;
  uint32_t host_limit_us;
  uint32_t read_id;
  uint32_t read_ts;
  bool read_valid;
  bool acc;
  bool recent_edge;
  uint32_t edge_ts;
} WrxTx;

static WrxTx wrx_tx;

// Use the existing CAN read as a common time reference. Panda records it
// before the host receives the response, so the estimated age rounds up.
static void wrx_note_read(uint32_t id) {
  wrx_tx.read_id = id;
  wrx_tx.read_ts = microsecond_timer_get();
  wrx_tx.read_valid = true;
}

// Diagnostic state survives safety mode changes. Only the H7 validation
// target exposes these counters. They do not participate in authorization.
typedef struct {
  uint32_t submitted;
  uint32_t cancel_requests;
  uint32_t sent;
  uint32_t cancelled;
  uint32_t sent_despite_cancel;
  uint32_t sent_without_cancel_flag;
  uint32_t unknown;
  uint32_t pending;
  uint32_t last_cancel_observation_us;
} WrxTxStats;

typedef struct {
  WrxTxStats stats;
  uint32_t mask;
  uint8_t can_num;
  bool cancel_requested;
  uint32_t cancel_ts;
} WrxTxMonitor;

static WrxTxMonitor wrx_host_monitor = {.mask = WRX_HOST_TX};
static WrxTxMonitor wrx_factory_monitor = {.mask = WRX_FACTORY_TX};

// Call with interrupts masked. Each TXBAR write clears both result bits for
// that buffer. Read them before reuse or reset, on the original controller
// even if the harness mapping has changed. Never infer success from TXBCR.
static void wrx_observe_tx(WrxTxMonitor *mon, bool retire) {
  WrxTxStats *stats = &mon->stats;
  if (stats->pending == 0U) {
    return;
  }
  FDCAN_GlobalTypeDef *can = CANIF_FROM_CAN_NUM(mon->can_num);
  bool busy = (can->TXBRP & mon->mask) != 0U;
  bool sent = !busy && ((can->TXBTO & mon->mask) != 0U);
  bool cancelled = !busy && ((can->TXBCF & mon->mask) != 0U);
  if (sent && cancelled) {
    // M_CAN also acknowledges cancellation of a just-finished buffer.
    // Both flags prove transmission, not which event happened first.
    stats->sent_despite_cancel++;
  } else if (cancelled) {
    stats->cancelled++;
  } else if (sent) {
    // TX may already have won before the controller saw the cancel write.
    if (mon->cancel_requested) {
      stats->sent_without_cancel_flag++;
    } else {
      stats->sent++;
    }
  } else if (retire) {
    stats->unknown++;
  } else {
    return;  // Still pending or neither result is visible yet.
  }
  if (mon->cancel_requested && (sent || cancelled)) {
    // Includes polling latency. This is not a timestamp from the wire.
    stats->last_cancel_observation_us = get_ts_elapsed(microsecond_timer_get(), mon->cancel_ts);
  }
  stats->pending = 0U;
}

// Losing a waiting frame keeps the host blocked through the next fresh
// EyeSight release. Count a loss only if the frame actually expires or
// is displaced, never just because cancellation takes time.
static void wrx_discard_waiting(void) {
  if (wrx_tx.factory_waiting) {
    wrx_tx.factory_waiting = false;
    tx_buffer_overflow += 1U;
  }
}

// An unconfirmed active command may never reach the car. A lost
// inactive command cannot complete a withdrawal either.
static void wrx_require_inactive(void) {
  safety_a.state.wrx_request_prev = false;
  safety_b.state.wrx_request_prev = false;
  safety_a.state.wrx_override_pending = true;
  safety_b.state.wrx_override_pending = true;
}

static void wrx_before_can_reset(uint8_t num) {
  ENTER_CRITICAL();
  if (wrx_tx.seen && ((num == CAN_NUM_FROM_BUS_NUM(2U)) || (num == CAN_NUM_FROM_BUS_NUM(SUBARU_MAIN_BUS)))) {
    wrx_tx.host_slot = false;
    wrx_tx.read_valid = false;
    wrx_tx.host_stopped_idle = false;
    wrx_discard_waiting();
  }
  if (wrx_host_monitor.can_num == num) {
    // A core reset erases the dedicated buffer's status. Check the original
    // controller before reset, independent of diagnostic counter reads.
    if (wrx_tx.host_submitted) {
      FDCAN_GlobalTypeDef *can = CANIF_FROM_CAN_NUM(num);
      if (((can->TXBRP & WRX_HOST_TX) != 0U) || ((can->TXBTO & WRX_HOST_TX) == 0U)) {
        mpu_safety_open();
        wrx_require_inactive();
        mpu_safety_close();
      }
      wrx_tx.host_submitted = false;
    }
    wrx_observe_tx(&wrx_host_monitor, true);
  }
  if (wrx_factory_monitor.can_num == num) {
    // A reset can erase a submitted release. Require a fresh release if
    // transmission was unconfirmed in the current camera session.
    FDCAN_GlobalTypeDef *can = CANIF_FROM_CAN_NUM(num);
    if (wrx_tx.seen && (wrx_factory_monitor.stats.pending != 0U) &&
        (((can->TXBRP & WRX_FACTORY_TX) != 0U) || ((can->TXBTO & WRX_FACTORY_TX) == 0U))) {
      wrx_tx.factory_active = true;
    }
    wrx_observe_tx(&wrx_factory_monitor, true);
  }
  EXIT_CRITICAL();
}

static void wrx_record_cancel(FDCAN_GlobalTypeDef *can, WrxTxMonitor *mon, uint32_t now) {
  if ((mon->stats.pending != 0U) && (CANIF_FROM_CAN_NUM(mon->can_num) == can) && !mon->cancel_requested) {
    mon->cancel_requested = true;
    mon->cancel_ts = now;
    mon->stats.cancel_requests++;
  }
  wrx_observe_tx(mon, false);
}

static FDCAN_GlobalTypeDef *wrx_main_can(void) {
  return CANIF_FROM_CAN_NUM(CAN_NUM_FROM_BUS_NUM(SUBARU_MAIN_BUS));
}

static bool wrx_angle_format(const CANPacket_t *msg) {
  return !msg->extended && !msg->fd && !msg->returned && !msg->rejected && (GET_LEN(msg) == 8U) &&
         (subaru_get_checksum(msg) == subaru_compute_checksum(msg));
}

static void wrx_cancel_host(void) {
  FDCAN_GlobalTypeDef *can = wrx_main_can();
  if ((can->TXBRP & WRX_HOST_TX) != 0U) {
    // TXBCR is a request. An already-started frame may still complete.
    uint32_t now = microsecond_timer_get();
    can->TXBCR = WRX_HOST_TX;
    wrx_require_inactive();
    wrx_record_cancel(can, &wrx_host_monitor, now);
  }
}

static void wrx_cancel_factory(void) {
  FDCAN_GlobalTypeDef *can = wrx_main_can();
  if ((can->TXBRP & WRX_FACTORY_TX) != 0U) {
    uint32_t now = microsecond_timer_get();
    can->TXBCR = WRX_FACTORY_TX;
    wrx_record_cancel(can, &wrx_factory_monitor, now);
    // Keep EyeSight ownership until a fresh release can be submitted.
    wrx_tx.factory_active = true;
  }
}

static void wrx_service_factory(void);

// Called with interrupts masked and safety MPU open. Do not re-run the
// stateful angle/rate checks on an already admitted packet.
static void wrx_check_pending(void) {
  const uint32_t now = microsecond_timer_get();
  if (safety_a.state.vehicle_moving || safety_b.state.vehicle_moving) {
    wrx_tx.host_stopped_idle = false;
    safety_a.state.wrx_stopped_repeat = false;
    safety_b.state.wrx_stopped_repeat = false;
  }
  if (safety_get_ts_elapsed(now, wrx_tx.read_ts) >= WRX_SOURCE_LIMIT_US) {
    wrx_tx.read_valid = false;
  }
  if (wrx_tx.acc != safety.wrx_cruise.acc) {
    wrx_tx.acc = safety.wrx_cruise.acc;
    wrx_tx.edge_ts = now;
    wrx_tx.recent_edge = true;
  } else if (safety_get_ts_elapsed(now, wrx_tx.edge_ts) >= WRX_SOURCE_LIMIT_US) {
    wrx_tx.recent_edge = false;
  }
  if (safety.m_mads_state.system_enabled && ((wrx_main_can()->TXBRP & (WRX_FACTORY_TX | WRX_HOST_TX)) != 0U)) {
    safety_ts = microsecond_timer_get();
    if (safety_get_ts_elapsed(safety_ts, wrx_tx.camera_ts) >= WRX_CAMERA_PERIOD_US) {
      wrx_cancel_host();
      wrx_cancel_factory();
    } else if (wrx_tx.host_active && ((wrx_main_can()->TXBRP & WRX_HOST_TX) != 0U)) {
      current_copy = &safety_b;
      bool allowed_b = wrx_lateral_allowed() && (wrx_tx.host_acc == safety.wrx_cruise.acc);
      current_copy = &safety_a;
      bool allowed_a = wrx_lateral_allowed() && (wrx_tx.host_acc == safety.wrx_cruise.acc);
      if (!allowed_a || !allowed_b || (safety_get_ts_elapsed(safety_ts, wrx_tx.camera_ts) >= wrx_tx.host_limit_us)) {
        wrx_cancel_host();
      }
    }
  }
  wrx_observe_tx(&wrx_host_monitor, false);
  wrx_observe_tx(&wrx_factory_monitor, false);
  wrx_service_factory();
}

// Use TIM2 output compare so silence on both CAN and SPI cannot leave
// the previous camera interval pending indefinitely.
static void wrx_deadline(void) {
  MICROSECOND_TIMER->SR = 0U;
  mpu_safety_open();
  wrx_check_pending();
  mpu_safety_close();
}

static bool wrx_submit(const CANPacket_t *msg, bool factory) {
  const uint8_t num = CAN_NUM_FROM_BUS_NUM(SUBARU_MAIN_BUS);
  FDCAN_GlobalTypeDef *can = CANIF_FROM_CAN_NUM(num);
  const uint32_t base = FDCAN_START_ADDRESS + (num * FDCAN_OFFSET) + (FDCAN_RX_FIFO_0_EL_CNT * FDCAN_RX_FIFO_0_EL_SIZE);
  canfd_fifo *tx = (canfd_fifo *)(base + (factory ? 0U : FDCAN_TX_FIFO_EL_SIZE));
  tx->header[0] = MSG_SUBARU_ES_LKAS_ANGLE << 18U;
  tx->header[1] = 8U << 16U;
  BYTE_ARRAY_TO_WORD(tx->data_word[0], &msg->data[0]);
  BYTE_ARRAY_TO_WORD(tx->data_word[1], &msg->data[4]);
  WrxTxMonitor *mon = factory ? &wrx_factory_monitor : &wrx_host_monitor;
  wrx_observe_tx(mon, true);
  // Check after staging the bytes, before committing the buffer to CAN.
  const uint32_t limit = factory ? WRX_CAMERA_PERIOD_US : wrx_tx.host_limit_us;
  if (safety_get_ts_elapsed(microsecond_timer_get(), wrx_tx.camera_ts) >= limit) {
    if (!factory) {
      wrx_require_inactive();
    }
    return false;
  }
  mon->can_num = num;
  mon->cancel_requested = false;
  mon->stats.submitted++;
  mon->stats.pending = 1U;
  __DMB();
  can->TXBAR = factory ? WRX_FACTORY_TX : WRX_HOST_TX;
  can_health[num].total_tx_cnt += 1U;

  // Like the existing driver, echo submission, not physical completion.
  CANPacket_t echo = *msg;
  echo.bus = SUBARU_MAIN_BUS;
  echo.returned = 1U;
  can_set_checksum(&echo);
  rx_buffer_overflow += can_push(&can_rx_q, &echo) ? 0U : 1U;
  return true;
}

static bool wrx_factory_allowed(void) {
  return safety.m_mads_state.system_enabled && !safety.relay_malfunction && !safety_b.state.relay_malfunction &&
         !safety_setup.current_safety_config.disable_forwarding && !safety_redundancy_fault;
}

// Only the current camera interval can own a waiting packet. Called under
// the same critical section from RX, the TX completion IRQ or a pending check.
static void wrx_service_factory(void) {
  if (wrx_tx.factory_waiting) {
    if (!wrx_factory_allowed() || (wrx_tx.factory_src != CAN_NUM_FROM_BUS_NUM(2U)) ||
        !can_check_checksum(&wrx_tx.factory_frame) || !wrx_angle_format(&wrx_tx.factory_frame) ||
        (safety_get_ts_elapsed(microsecond_timer_get(), wrx_tx.camera_ts) >= WRX_CAMERA_PERIOD_US)) {
      wrx_discard_waiting();
    } else if ((wrx_main_can()->TXBRP & WRX_FACTORY_TX) == 0U) {
      if (wrx_submit(&wrx_tx.factory_frame, true)) {
        wrx_tx.factory_waiting = false;
        wrx_tx.factory_active = GET_BIT(&wrx_tx.factory_frame, 12U);
        can_health[wrx_tx.factory_src].total_fwd_cnt += 1U;
      } else {
        wrx_discard_waiting();
      }
    }
  }
}

// Process the actual camera payload in the RX interrupt. The generic
// address-only forwarding hook continues to block 0x124.
static void wrx_camera_rx(const CANPacket_t *msg, bool valid, uint8_t num) {
  wrx_cancel_host();
  wrx_tx.host_slot = false;
  if (!valid) {
    wrx_discard_waiting();
    current_copy = &safety_b;
    wrx_revoke();
    current_copy = &safety_a;
    wrx_revoke();
    return;
  }
  if (!wrx_factory_allowed()) {
    wrx_discard_waiting();
    return;
  }
  const uint8_t counter = subaru_get_counter(msg);
  if (wrx_tx.seen && (counter == wrx_tx.counter) && (safety_get_ts_elapsed(safety_ts, wrx_tx.camera_ts) < 150000U)) {
    if (wrx_tx.factory_waiting && (memcmp(msg->data, wrx_tx.factory_frame.data, 8U) != 0)) {
      wrx_discard_waiting();
    }
    return;
  }
  // The prior camera interval is over even if the timer IRQ is late.
  wrx_discard_waiting();
  wrx_cancel_factory();
  wrx_tx.seen = true;
  wrx_tx.counter = counter;
  wrx_tx.camera_ts = safety_ts;
  const bool request = GET_BIT(msg, 12U);
  const bool forward = request || wrx_tx.factory_active;  // include the factory withdrawal
  if (forward) {
    MICROSECOND_TIMER->CCR1 = wrx_tx.camera_ts + WRX_CAMERA_PERIOD_US;
    wrx_tx.factory_active = true;
    wrx_tx.factory_src = num;
    wrx_tx.factory_frame = *msg;
    wrx_tx.factory_waiting = true;
    wrx_service_factory();
  } else {
    wrx_tx.host_slot = true;
  }
}

#ifdef WRX_SHIFT_ENABLED
// The final gear indication may shorten the original shift window, never extend it.
static uint32_t wrx_shift_copy_remaining_us(const SafetyState *state, uint32_t now) {
  bool shifting = state->wrx_shift == WRX_SHIFT_HELD;
#ifdef WRX_MADS_CONTINUITY
  shifting = shifting || (state->wrx_shift == WRX_SHIFT_SECOND) || (state->wrx_shift == WRX_SHIFT_RELEASE);
#endif
  const uint32_t elapsed = shifting ? safety_get_ts_elapsed(now, state->wrx_shift_start_ts) : 0U;
  uint32_t remaining = (elapsed < WRX_SHIFT_LIMIT_US) ? WRX_SHIFT_LIMIT_US - elapsed : 0U;
#ifdef WRX_MADS_CONTINUITY
  if (state->wrx_shift == WRX_SHIFT_RELEASE) {
    const uint32_t released = safety_get_ts_elapsed(now, state->wrx_shift_release_ts);
    const uint32_t release_left = (released < WRX_SHIFT_RELEASE_US) ? WRX_SHIFT_RELEASE_US - released : 0U;
    remaining = MIN(remaining, release_left);
  }
#endif
  return remaining;
}

static uint32_t wrx_shift_remaining_us(uint32_t now) {
  const uint32_t remaining_a = wrx_shift_copy_remaining_us(&safety_a.state, now);
  const uint32_t remaining_b = wrx_shift_copy_remaining_us(&safety_b.state, now);
  return MIN(remaining_a, remaining_b);
}
#endif

static bool wrx_host_send(CANPacket_t *msg, const WrxAngle *angle) {
  bool sent = false;
  mpu_safety_open();
  wrx_check_pending();
  const bool active = GET_BIT(msg, 12U);
  bool valid = safety.m_mads_state.system_enabled && wrx_angle_format(msg) && can_check_checksum(msg) &&
               (msg->bus == SUBARU_MAIN_BUS) && (active == (angle != NULL));
  uint32_t limit = WRX_CAMERA_PERIOD_US;
  if (valid && active) {
    const uint32_t now = microsecond_timer_get();
    const uint32_t elapsed = safety_get_ts_elapsed(now, wrx_tx.read_ts);
    const bool acc = safety.wrx_cruise.acc;
    valid = wrx_tx.read_valid && (angle->read_id == wrx_tx.read_id) &&
            (angle->owner == (acc ? 2U : 1U)) && (safety_b.state.wrx_cruise.acc == acc) &&
            (angle->age_us < WRX_SOURCE_LIMIT_US) && (elapsed < (WRX_SOURCE_LIMIT_US - angle->age_us));
    if (valid) {
      const uint32_t age = angle->age_us + elapsed;
      // Even a switch away and back invalidates a pre-transition source.
      valid = !wrx_tx.recent_edge || (age < safety_get_ts_elapsed(now, wrx_tx.edge_ts));
      const uint32_t until_expiry = WRX_SOURCE_LIMIT_US - age;
      limit = MIN(limit, safety_get_ts_elapsed(now, wrx_tx.camera_ts) + until_expiry);
#ifdef WRX_SHIFT_ENABLED
      // Keep TIM2 and the final TX check on the same camera-relative deadline
      // even if both CAN and SPI go silent before the end of the shift.
      if (!acc) {
#ifdef WRX_MADS_CONTINUITY
        // Neutral interrupted steering. A new read cannot make an old
        // source fresh across the second press, even if its owner matches.
        if (safety_a.state.wrx_shift == WRX_SHIFT_SECOND) {
          valid = valid && (age < safety_get_ts_elapsed(now, safety_a.state.wrx_shift_release_ts));
        }
        if (safety_b.state.wrx_shift == WRX_SHIFT_SECOND) {
          valid = valid && (age < safety_get_ts_elapsed(now, safety_b.state.wrx_shift_release_ts));
        }
#endif
        const uint32_t shift_left = wrx_shift_remaining_us(now);
        limit = MIN(limit, safety_get_ts_elapsed(now, wrx_tx.camera_ts) + shift_left);
      }
#endif
    }
  }
  // One decision per read, including a rejection or an inactive withdrawal.
  wrx_tx.read_valid = false;
  if (valid && !active && wrx_tx.host_active) {
    wrx_cancel_host();
  }
  if (valid && wrx_tx.host_slot && ((wrx_main_can()->TXBRP & (WRX_FACTORY_TX | WRX_HOST_TX)) == 0U) &&
      (safety_get_ts_elapsed(microsecond_timer_get(), wrx_tx.camera_ts) < limit)) {
    // Preserve the camera's counter sequence across handoff. Only the
    // counter and its checksum change. The stock angle and request pass
    // through both TX hooks on the actual payload before submission.
    CANPacket_t wire = *msg;
    wire.data[1] = (wire.data[1] & 0xF0U) | wrx_tx.counter;
    wire.data[0] = (uint8_t)subaru_compute_checksum(&wire);
    can_set_checksum(&wire);
    wrx_tx.host_slot = false;
    wrx_tx.host_limit_us = limit;
    MICROSECOND_TIMER->CCR1 = wrx_tx.camera_ts + limit;
    if (safety_tx_hook(&wire)) {
      // TXBAR clears TXBTO on reuse. Only a completed inactive packet in
      // this same stop can make the next one a repeat, never a withdrawal.
      const bool idle = !active && !safety_a.state.vehicle_moving && !safety_b.state.vehicle_moving;
      const bool repeat = idle && wrx_tx.host_stopped_idle && ((wrx_main_can()->TXBTO & WRX_HOST_TX) != 0U);
      wrx_tx.host_stopped_idle = false;
      safety_a.state.wrx_stopped_repeat = repeat;
      safety_b.state.wrx_stopped_repeat = repeat;
      sent = wrx_submit(&wire, false);
      if (sent) {
        wrx_tx.host_submitted = true;
        wrx_tx.host_stopped_idle = idle;
        wrx_tx.host_active = active;
        wrx_tx.host_acc = safety.wrx_cruise.acc;
      }
    }
  }
  mpu_safety_close();
  return sent;
}
