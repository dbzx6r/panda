#pragma once

// WRX H7 validation target only. Dedicated M_CAN buffers are cancellable.
// Buffer 0 is reserved for EyeSight and buffer 1 for the periodic sender.
// The ordinary FIFO and its software ring never hold a WRX steering frame.
#define WRX_FACTORY_TX 1U
#define WRX_HOST_TX 2U
#define WRX_CAMERA_PERIOD_US 20000U

typedef struct {
  bool seen;
  bool host_slot;
  bool factory_active;
  bool host_active;
  bool host_acc;
  uint8_t counter;
  uint32_t camera_ts;
} WrxTx;

static WrxTx wrx_tx;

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

static void wrx_before_can_reset(uint8_t num) {
  ENTER_CRITICAL();
  if (wrx_host_monitor.can_num == num) {
    wrx_observe_tx(&wrx_host_monitor, true);
  }
  if (wrx_factory_monitor.can_num == num) {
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

// A cancelled active command may never reach the car. A cancelled
// inactive command cannot complete a withdrawal either.
static void wrx_require_inactive(void) {
  safety_a.state.wrx_request_prev = false;
  safety_b.state.wrx_request_prev = false;
  safety_a.state.wrx_override_pending = true;
  safety_b.state.wrx_override_pending = true;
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

// Called with interrupts masked and safety MPU open. Do not re-run the
// stateful angle/rate checks on an already admitted packet.
static void wrx_check_pending(void) {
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
      if (!allowed_a || !allowed_b) {
        wrx_cancel_host();
      }
    }
  }
  wrx_observe_tx(&wrx_host_monitor, false);
  wrx_observe_tx(&wrx_factory_monitor, false);
}

// Use TIM2 output compare so silence on both CAN and SPI cannot leave
// the previous camera interval pending indefinitely.
static void wrx_deadline(void) {
  MICROSECOND_TIMER->SR = 0U;
  mpu_safety_open();
  wrx_check_pending();
  mpu_safety_close();
}

static void wrx_submit(const CANPacket_t *msg, bool factory) {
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
}

// Process the actual camera payload in the RX interrupt. The generic
// address-only forwarding hook continues to block 0x124.
static void wrx_camera_rx(const CANPacket_t *msg, bool valid, uint8_t num) {
  wrx_cancel_host();
  wrx_tx.host_slot = false;
  if (!valid) {
    current_copy = &safety_b;
    wrx_revoke();
    current_copy = &safety_a;
    wrx_revoke();
    return;
  }
  if (safety.relay_malfunction || safety_b.state.relay_malfunction ||
      safety_setup.current_safety_config.disable_forwarding || safety_redundancy_fault) {
    return;
  }
  const uint8_t counter = subaru_get_counter(msg);
  if (wrx_tx.seen && (counter == wrx_tx.counter) && (safety_get_ts_elapsed(safety_ts, wrx_tx.camera_ts) < 150000U)) {
    return;
  }
  // The prior camera interval is over even if the timer IRQ is late.
  wrx_cancel_factory();
  wrx_tx.seen = true;
  wrx_tx.counter = counter;
  wrx_tx.camera_ts = safety_ts;
  const bool request = GET_BIT(msg, 12U);
  const bool forward = request || wrx_tx.factory_active;  // include the factory withdrawal
  if (forward) {
    MICROSECOND_TIMER->CCR1 = wrx_tx.camera_ts + WRX_CAMERA_PERIOD_US;
    if ((wrx_main_can()->TXBRP & WRX_FACTORY_TX) == 0U) {
      wrx_tx.factory_active = request;
      wrx_submit(msg, true);
      can_health[num].total_fwd_cnt += 1U;
    } else {
      // Do not overwrite a pending frame or replay missed requests later.
      wrx_tx.factory_active = true;
      tx_buffer_overflow += 1U;
    }
  } else {
    wrx_tx.host_slot = true;
  }
}

static bool wrx_host_send(CANPacket_t *msg) {
  bool sent = false;
  mpu_safety_open();
  wrx_check_pending();
  const bool valid = wrx_angle_format(msg) && can_check_checksum(msg) && (msg->bus == SUBARU_MAIN_BUS);
  if (valid && !GET_BIT(msg, 12U) && wrx_tx.host_active) {
    wrx_cancel_host();
  }
  if (valid && wrx_tx.host_slot && ((wrx_main_can()->TXBRP & (WRX_FACTORY_TX | WRX_HOST_TX)) == 0U) &&
      (safety_get_ts_elapsed(microsecond_timer_get(), wrx_tx.camera_ts) < WRX_CAMERA_PERIOD_US)) {
    // Preserve the camera's counter sequence across handoff. Only the
    // counter and its checksum change. The stock angle and request pass
    // through both TX hooks on the actual payload before submission.
    CANPacket_t wire = *msg;
    wire.data[1] = (wire.data[1] & 0xF0U) | wrx_tx.counter;
    wire.data[0] = (uint8_t)subaru_compute_checksum(&wire);
    can_set_checksum(&wire);
    wrx_tx.host_slot = false;
    MICROSECOND_TIMER->CCR1 = wrx_tx.camera_ts + WRX_CAMERA_PERIOD_US;
    if (safety_tx_hook(&wire)) {
      if (safety_get_ts_elapsed(microsecond_timer_get(), wrx_tx.camera_ts) < WRX_CAMERA_PERIOD_US) {
        wrx_tx.host_active = GET_BIT(&wire, 12U);
        wrx_tx.host_acc = safety.wrx_cruise.acc;
        wrx_submit(&wire, false);
        sent = true;
      } else {
        wrx_require_inactive();
      }
    }
  }
  mpu_safety_close();
  return sent;
}
