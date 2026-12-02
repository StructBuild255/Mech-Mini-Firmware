#ifndef MECH_MINI_MCU_CORE_H
#define MECH_MINI_MCU_CORE_H

/*
 * Mech-Mini Shared MCU Firmware Core Engine
 * Used by:
 *   - controllino_maxi/controllino_maxi.ino (ATmega2560 + W5100 + USB)
 *   - p1am_universal/p1am_universal.ino     (SAMD21/SAMD51 + W5500 + P1000 Backplane + USB)
 *   - arduino_opta/arduino_opta.ino         (STM32H747 + Eth + OptaBlue + USB-C)
 *
 * Zero dynamic allocation, strict bounds checking, deterministic 250 ms comm-lease safe-off,
 * COBS USB framing state machine, and integer linear acceleration/deceleration stepper profiler.
 *
 * On AVR (ATmega2560, 8 KB SRAM), runtime table & frame scratch capacities are tuned to the
 * 34-terminal Controllino Maxi layout while keeping 100% identical binary wire framing,
 * keeping global SRAM ~3 KB and loop() stack usage < 96 bytes.
 */

#include "mech_mini_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef __AVR__
  #define MECH_MINI_MCU_MAX_SLOTS      2U
  #define MECH_MINI_MCU_MAX_CHANNELS   36U
  #define MECH_MINI_MCU_MAX_RAW_FRAME  500U
  #define MECH_MINI_MCU_MAX_COBS_FRAME 512U
#else
  #define MECH_MINI_MCU_MAX_SLOTS      MECH_MINI_MAX_SLOTS
  #define MECH_MINI_MCU_MAX_CHANNELS   MECH_MINI_MAX_CHANNELS
  #define MECH_MINI_MCU_MAX_RAW_FRAME  MECH_MINI_MAX_RAW_FRAME
  #define MECH_MINI_MCU_MAX_COBS_FRAME MECH_MINI_MAX_COBS_FRAME
#endif

typedef struct MechMiniMcuRuntime MechMiniMcuRuntime;

typedef struct MechMiniHwCallbacks {
    void (*on_assign_ip)(MechMiniMcuRuntime* rt, const MechMiniAssignIp* assign);
    void (*on_pin_config)(MechMiniMcuRuntime* rt, const MechMiniPinConfigFixed* cfg);
    void (*apply_safe_outputs)(MechMiniMcuRuntime* rt);
    void (*sync_io)(MechMiniMcuRuntime* rt);
    void (*stepper_step_pulse)(MechMiniMcuRuntime* rt, int dir_sign);
} MechMiniHwCallbacks;

struct MechMiniMcuRuntime {
    uint64_t uid64;
    uint8_t  board_model;
    uint8_t  fw_major;
    uint8_t  fw_minor;
    uint8_t  mac[6];
    uint32_t ipv4_be;
    uint32_t subnet_mask_be;
    uint32_t master_ipv4_be;
    uint8_t  assigned_slot_id;
    uint8_t  master_locked;
    uint8_t  last_rx_opcode;

    uint8_t          slot_count;
    MechMiniSlotDesc slots[MECH_MINI_MCU_MAX_SLOTS];

    uint8_t          channel_count;
    MechMiniChanDesc chans[MECH_MINI_MCU_MAX_CHANNELS];
    uint16_t         chan_safe_val[MECH_MINI_MCU_MAX_CHANNELS];
    uint16_t         chan_ao_val[MECH_MINI_MCU_MAX_CHANNELS];
    uint16_t         chan_ai_val[MECH_MINI_MCU_MAX_CHANNELS];

    uint64_t di_mask;
    uint64_t do_cmd_mask;
    uint64_t do_actual_mask;

    uint16_t comm_lease_ms;
    uint16_t config_crc16;
    uint16_t tx_seq;
    uint8_t  status_flags;

    uint32_t boot_ms;
    uint32_t last_host_rx_ms;
    uint32_t last_eth_rx_ms;
    uint32_t last_hello_tx_ms;
    uint8_t  eth_leased;

    /* Stepper PUL/DIR motion state */
    uint8_t  stepper_count;
    uint8_t  stepper_enable_cfg;
    uint8_t  stepper_pul_chan;
    uint8_t  stepper_dir_chan;
    uint8_t  stepper_cmd_enabled;
    int32_t  stepper_target;
    volatile int32_t stepper_actual;
    int32_t  stepper_vel_sps;
    uint32_t stepper_max_hz;
    uint32_t stepper_accel_sps2;
    uint32_t last_ramp_ms;
    uint32_t last_step_us;
    uint32_t step_accum_us;

    /* Streaming USB COBS RX state + off-stack frame scratch buffers */
    uint8_t  usb_rx_buf[MECH_MINI_MCU_MAX_COBS_FRAME];
    uint16_t usb_rx_len;
    uint8_t  usb_rx_overflow;

    uint8_t  scratch_rx[MECH_MINI_MCU_MAX_RAW_FRAME];
    uint8_t  scratch_tx[MECH_MINI_MCU_MAX_RAW_FRAME];

    MechMiniHwCallbacks hw;
};

static inline void mm_mcu_init(
    MechMiniMcuRuntime* rt,
    uint64_t uid64,
    uint8_t board_model,
    uint8_t fw_major,
    uint8_t fw_minor,
    uint8_t mac_prefix_b1,
    uint32_t now_ms
) {
    (void)mac_prefix_b1;
    memset(rt, 0, sizeof(MechMiniMcuRuntime));
    rt->uid64              = uid64;
    rt->board_model        = board_model;
    rt->fw_major           = fw_major;
    rt->fw_minor           = fw_minor;
    rt->ipv4_be            = mm_pack_ipv4_be(192U, 168U, 77U, mm_provisional_boot_octet(uid64));
    rt->subnet_mask_be     = mm_pack_ipv4_be(255U, 255U, 255U, 0U);
    rt->master_ipv4_be     = mm_pack_ipv4_be(192U, 168U, 77U, 1U);
    rt->assigned_slot_id   = 0U;
    rt->master_locked      = 0U;
    rt->comm_lease_ms      = MECH_MINI_DEFAULT_LEASE_MS;
    rt->status_flags       = MM_STATUS_SAFE_OFF_ACTIVE | MM_STATUS_STEPPER_IN_POS;
    rt->boot_ms            = now_ms;
    rt->last_host_rx_ms    = now_ms;
    rt->last_hello_tx_ms   = now_ms;
    rt->stepper_max_hz     = 5000UL;
    rt->stepper_accel_sps2 = 20000UL;
    rt->stepper_pul_chan   = 0xFFU;
    rt->stepper_dir_chan   = 0xFFU;
    mm_derive_mac_uid64(uid64, rt->mac);
}

static inline int mm_mcu_add_slot(
    MechMiniMcuRuntime* rt,
    uint8_t slot_index,
    uint8_t slot_type,
    uint8_t di_count,
    uint8_t do_count,
    uint8_t ai_count,
    uint8_t ao_count,
    const char* model_name
) {
    if (rt->slot_count >= MECH_MINI_MCU_MAX_SLOTS) return -1;
    MechMiniSlotDesc* s = &rt->slots[rt->slot_count++];
    s->slot_index = slot_index;
    s->slot_type  = slot_type;
    s->di_count   = di_count;
    s->do_count   = do_count;
    s->ai_count   = ai_count;
    s->ao_count   = ao_count;
    mm_copy_fixed_str(s->model_name, sizeof(s->model_name), model_name);
    return (int)(rt->slot_count - 1U);
}

static inline int mm_mcu_add_channel(
    MechMiniMcuRuntime* rt,
    uint8_t slot_index,
    uint8_t sub_index,
    uint8_t cap_mask,
    uint8_t default_mode,
    uint8_t flags,
    uint16_t default_safe_val,
    const char* term_label
) {
    if (rt->channel_count >= MECH_MINI_MCU_MAX_CHANNELS) return -1;
    uint8_t idx = rt->channel_count++;
    MechMiniChanDesc* c = &rt->chans[idx];
    c->chan_index = idx;
    c->slot_index = slot_index;
    c->sub_index  = sub_index;
    c->cap_mask   = cap_mask;
    c->cur_mode   = default_mode;
    c->flags      = flags;
    mm_copy_fixed_str(c->term_label, sizeof(c->term_label), term_label);
    rt->chan_safe_val[idx] = default_safe_val;
    rt->chan_ao_val[idx]   = default_safe_val;
    if (default_mode == MM_MODE_DO && default_safe_val != 0) {
        rt->do_cmd_mask    |= (1ULL << idx);
        rt->do_actual_mask |= (1ULL << idx);
    }
    return (int)idx;
}

static inline uint64_t mm_mcu_compute_safe_do_mask(const MechMiniMcuRuntime* rt) {
    uint64_t mask = 0ULL;
    for (uint8_t i = 0; i < rt->channel_count; i++) {
        if (rt->chans[i].cur_mode == MM_MODE_DO && rt->chan_safe_val[i] != 0) {
            mask |= (1ULL << i);
        }
    }
    return mask;
}

static inline void mm_mcu_enter_safe_off(MechMiniMcuRuntime* rt, uint8_t watchdog_tripped) {
    rt->status_flags &= (uint8_t)~(MM_STATUS_LEASED | MM_STATUS_STEPPER_ENABLED);
    rt->status_flags |= MM_STATUS_SAFE_OFF_ACTIVE;
    rt->eth_leased    = 0U;
    if (watchdog_tripped) {
        rt->status_flags |= MM_STATUS_WATCHDOG_TRIPPED;
        rt->master_locked = 0U;
    }
    rt->stepper_cmd_enabled = 0;
    rt->stepper_vel_sps     = 0;
    rt->do_cmd_mask         = mm_mcu_compute_safe_do_mask(rt);
    for (uint8_t i = 0; i < rt->channel_count; i++) {
        if (rt->chans[i].cur_mode == MM_MODE_AO || rt->chans[i].cur_mode == MM_MODE_PWM_OUT) {
            rt->chan_ao_val[i] = rt->chan_safe_val[i];
        }
    }
    if (rt->hw.apply_safe_outputs) {
        rt->hw.apply_safe_outputs(rt);
    }
}

/* Enforce comm-lease watchdog; returns 1 if lease just expired on this tick. */
static inline int mm_mcu_check_lease(MechMiniMcuRuntime* rt, uint32_t now_ms) {
    if (rt->eth_leased) {
        uint32_t eth_elapsed = now_ms - rt->last_eth_rx_ms;
        if (eth_elapsed > (uint32_t)rt->comm_lease_ms) {
            rt->eth_leased    = 0U;
            rt->master_locked = 0U;
        }
    }
    if (rt->status_flags & MM_STATUS_LEASED) {
        uint32_t elapsed = now_ms - rt->last_host_rx_ms;
        if (elapsed > (uint32_t)rt->comm_lease_ms) {
            mm_mcu_enter_safe_off(rt, 1U);
            return 1;
        }
    }
    return 0;
}

/* Build MECH_HELLO or WHOAMI_ACK raw frame directly in out_buf (zero large stack copy). */
static inline size_t mm_mcu_build_hello_frame(
    MechMiniMcuRuntime* rt,
    uint8_t opcode,
    uint8_t transport,
    uint8_t* out_buf,
    size_t out_cap
) {
    size_t slots_bytes = (size_t)rt->slot_count * sizeof(MechMiniSlotDesc);
    size_t chans_bytes = (size_t)rt->channel_count * sizeof(MechMiniChanDesc);
    size_t pl_len      = sizeof(MechMiniHelloFixed) + slots_bytes + chans_bytes;
    size_t total_len   = sizeof(MechMiniHeader) + pl_len + 2U;
    if (!out_buf || total_len > out_cap || total_len > MECH_MINI_MAX_RAW_FRAME) {
        return 0;
    }

    if (rt->stepper_actual == rt->stepper_target && rt->stepper_vel_sps == 0) {
        rt->status_flags |= MM_STATUS_STEPPER_IN_POS;
    } else {
        rt->status_flags &= (uint8_t)~MM_STATUS_STEPPER_IN_POS;
    }

    MechMiniHelloFixed fx;
    memset(&fx, 0, sizeof(fx));
    fx.board_model   = rt->board_model;
    fx.transport     = transport;
    fx.fw_major      = rt->fw_major;
    fx.fw_minor      = rt->fw_minor;
    fx.status_flags  = rt->status_flags;
    fx.slot_count    = rt->slot_count;
    fx.channel_count = rt->channel_count;
    fx.stepper_count = rt->stepper_count;
    fx.comm_lease_ms = rt->comm_lease_ms;
    fx.config_crc16  = rt->config_crc16;
    fx.ipv4_be       = (transport == MM_TRANSPORT_ETHERNET_UDP) ? rt->ipv4_be : 0UL;
    memcpy(fx.mac, rt->mac, 6);

    uint8_t* dst = out_buf + sizeof(MechMiniHeader);
    memcpy(dst, &fx, sizeof(fx));
    dst += sizeof(fx);

    if (slots_bytes > 0) {
        memcpy(dst, rt->slots, slots_bytes);
        dst += slots_bytes;
    }
    if (chans_bytes > 0) {
        memcpy(dst, rt->chans, chans_bytes);
    }

    return mm_finalize_frame_inplace(
        out_buf, out_cap, opcode, ++rt->tx_seq, rt->uid64, (uint16_t)pl_len
    );
}

/* Process incoming raw frame; writes optional reply into tx_buf. Returns reply byte length. */
static inline size_t mm_mcu_handle_raw_frame(
    MechMiniMcuRuntime* rt,
    const uint8_t* rx_buf,
    size_t rx_len,
    uint8_t transport,
    uint32_t now_ms,
    uint8_t* tx_buf,
    size_t tx_cap
) {
    MechMiniHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    const uint8_t* pl = NULL;
    rt->last_rx_opcode = 0U;
    if (!mm_validate_frame(rx_buf, rx_len, &hdr, &pl)) {
        return 0;
    }
    /* Ignore frames targeting a different board UID (0 = broadcast discovery) */
    if (hdr.uid64 != 0ULL && hdr.uid64 != rt->uid64) {
        return 0;
    }
    rt->last_rx_opcode = hdr.opcode;

    if (hdr.opcode == MM_OP_WHOAMI_REQ) {
        return mm_mcu_build_hello_frame(rt, MM_OP_WHOAMI_ACK, transport, tx_buf, tx_cap);
    }

    if (hdr.opcode == MM_OP_ASSIGN_IP) {
        /* Dynamic coordinator lease requires exact uid64 match (never wildcard 0) */
        if (hdr.uid64 == 0ULL || hdr.uid64 != rt->uid64) return 0;
        if (hdr.payload_len < sizeof(MechMiniAssignIp) || !pl) return 0;

        MechMiniAssignIp assign;
        memcpy(&assign, pl, sizeof(assign));
        if (assign.assigned_ipv4_be == 0UL) return 0;

        rt->ipv4_be = assign.assigned_ipv4_be;
        if (assign.subnet_mask_be != 0UL) {
            rt->subnet_mask_be = assign.subnet_mask_be;
        }
        if (assign.master_ipv4_be != 0UL) {
            rt->master_ipv4_be = assign.master_ipv4_be;
        }
        rt->assigned_slot_id = assign.slot_id;
        rt->master_locked    = 1U;
        if (assign.comm_lease_ms >= MECH_MINI_MIN_LEASE_MS && assign.comm_lease_ms <= MECH_MINI_MAX_LEASE_MS) {
            rt->comm_lease_ms = assign.comm_lease_ms;
        }

        if (rt->hw.on_assign_ip) {
            rt->hw.on_assign_ip(rt, &assign);
        }

        return mm_mcu_build_hello_frame(rt, MM_OP_WHOAMI_ACK, transport, tx_buf, tx_cap);
    }

    if (hdr.opcode == MM_OP_PIN_CONFIG) {
        if (hdr.payload_len < sizeof(MechMiniPinConfigFixed) || !pl) return 0;
        MechMiniPinConfigFixed cfg;
        memcpy(&cfg, pl, sizeof(cfg));
        size_t expected_pl = sizeof(MechMiniPinConfigFixed) +
                             (size_t)cfg.channel_count * sizeof(MechMiniPinCfgItem);
        if (hdr.payload_len < expected_pl) return 0;

        if (cfg.comm_lease_ms >= MECH_MINI_MIN_LEASE_MS && cfg.comm_lease_ms <= MECH_MINI_MAX_LEASE_MS) {
            rt->comm_lease_ms = cfg.comm_lease_ms;
        } else if (cfg.comm_lease_ms == 0) {
            rt->comm_lease_ms = MECH_MINI_DEFAULT_LEASE_MS;
        }

        uint8_t applied = 0;
        const uint8_t* item_ptr = pl + sizeof(MechMiniPinConfigFixed);
        for (uint8_t i = 0; i < cfg.channel_count; i++) {
            MechMiniPinCfgItem it;
            memcpy(&it, item_ptr + (size_t)i * sizeof(MechMiniPinCfgItem), sizeof(it));
            if (it.chan_index < rt->channel_count) {
                MechMiniChanDesc* ch = &rt->chans[it.chan_index];
                if (it.mode == MM_MODE_DISABLED || (it.mode <= MM_MODE_STEPPER_PUL_DIR && ((ch->cap_mask & (uint8_t)(1U << it.mode)) != 0U))) {
                    ch->cur_mode = it.mode;
                    rt->chan_safe_val[it.chan_index] = it.safe_val;
                    applied++;
                }
            }
        }

        rt->stepper_enable_cfg = cfg.stepper_enable;
        if (cfg.stepper_enable) {
            rt->stepper_pul_chan = cfg.stepper_pul_chan;
            rt->stepper_dir_chan = cfg.stepper_dir_chan;
        }

        rt->config_crc16 = mm_crc16_ccitt(pl, hdr.payload_len);
        rt->status_flags |= MM_STATUS_CONFIGURED;

        if (rt->hw.on_pin_config) {
            rt->hw.on_pin_config(rt, &cfg);
        }
        if (rt->status_flags & MM_STATUS_SAFE_OFF_ACTIVE) {
            mm_mcu_enter_safe_off(rt, 0U);
        }

        MechMiniPinConfigAck ack;
        ack.config_crc16     = rt->config_crc16;
        ack.comm_lease_ms    = rt->comm_lease_ms;
        ack.applied_channels = applied;
        ack.status_flags     = rt->status_flags;
        ack.reserved         = 0;
        return mm_build_frame(
            tx_buf, tx_cap, MM_OP_PIN_CONFIG_ACK, hdr.seq, rt->uid64, &ack, sizeof(ack)
        );
    }

    if (hdr.opcode == MM_OP_IO_EXCHANGE) {
        if (hdr.payload_len < sizeof(MechMiniIoReqFixed) || !pl) return 0;
        MechMiniIoReqFixed req;
        memcpy(&req, pl, sizeof(req));
        size_t expected_pl = sizeof(MechMiniIoReqFixed) +
                             (size_t)req.ao_count * sizeof(MechMiniAoWrite);
        if (hdr.payload_len < expected_pl) return 0;

        rt->last_host_rx_ms = now_ms;
        if (transport == MM_TRANSPORT_ETHERNET_UDP) {
            rt->last_eth_rx_ms = now_ms;
            rt->eth_leased     = 1U;
        }
        if (req.comm_lease_ms >= MECH_MINI_MIN_LEASE_MS && req.comm_lease_ms <= MECH_MINI_MAX_LEASE_MS) {
            rt->comm_lease_ms = req.comm_lease_ms;
        }

        rt->status_flags |= MM_STATUS_LEASED;
        rt->status_flags &= (uint8_t)~(MM_STATUS_SAFE_OFF_ACTIVE | MM_STATUS_WATCHDOG_TRIPPED);

        rt->do_cmd_mask = req.do_mask;
        const uint8_t* ao_ptr = pl + sizeof(MechMiniIoReqFixed);
        for (uint8_t i = 0; i < req.ao_count; i++) {
            MechMiniAoWrite aw;
            memcpy(&aw, ao_ptr + (size_t)i * sizeof(MechMiniAoWrite), sizeof(aw));
            if (aw.chan_index < rt->channel_count) {
                rt->chan_ao_val[aw.chan_index] = aw.raw_u16;
            }
        }

        /* Stepper command flags & setpoint */
        if (req.stepper_cmd_flags & MM_STEP_CMD_ZERO_HOME) {
            rt->stepper_actual  = 0;
            rt->stepper_target  = 0;
            rt->stepper_vel_sps = 0;
        }
        if ((req.stepper_cmd_flags & MM_STEP_CMD_HALT) || !(req.stepper_cmd_flags & MM_STEP_CMD_ENABLE)) {
            rt->stepper_cmd_enabled = 0;
            rt->stepper_vel_sps     = 0;
            rt->status_flags &= (uint8_t)~MM_STATUS_STEPPER_ENABLED;
        } else if (rt->stepper_count > 0) {
            rt->stepper_cmd_enabled = 1;
            rt->stepper_target      = req.stepper_target;
            if (req.stepper_max_hz > 0UL)     rt->stepper_max_hz     = req.stepper_max_hz;
            if (req.stepper_accel_sps2 > 0UL) rt->stepper_accel_sps2 = req.stepper_accel_sps2;
            rt->status_flags |= MM_STATUS_STEPPER_ENABLED;
        }

        if (rt->hw.sync_io) {
            rt->hw.sync_io(rt);
        }

        if (rt->stepper_actual == rt->stepper_target && rt->stepper_vel_sps == 0) {
            rt->status_flags |= MM_STATUS_STEPPER_IN_POS;
        } else {
            rt->status_flags &= (uint8_t)~MM_STATUS_STEPPER_IN_POS;
        }

        size_t max_ack_pl = sizeof(MechMiniIoAckFixed) + 32U * sizeof(MechMiniAiRead);
        if (sizeof(MechMiniHeader) + max_ack_pl + 2U > tx_cap) {
            return 0;
        }

        uint8_t* ack_dst = tx_buf + sizeof(MechMiniHeader);
        uint8_t ai_n = 0;
        for (uint8_t ch = 0; ch < rt->channel_count && ai_n < 32U; ch++) {
            if (rt->chans[ch].cur_mode == MM_MODE_AI) {
                MechMiniAiRead ar;
                ar.chan_index = ch;
                ar.flags      = rt->chans[ch].flags;
                ar.raw_u16    = rt->chan_ai_val[ch];
                memcpy(ack_dst + sizeof(MechMiniIoAckFixed) + (size_t)ai_n * sizeof(MechMiniAiRead), &ar, sizeof(ar));
                ai_n++;
            }
        }

        MechMiniIoAckFixed ack;
        memset(&ack, 0, sizeof(ack));
        ack.di_mask         = rt->di_mask;
        ack.do_actual_mask  = rt->do_actual_mask;
        ack.stepper_actual  = rt->stepper_actual;
        ack.stepper_vel_sps = rt->stepper_vel_sps;
        ack.status_flags    = rt->status_flags;
        ack.ai_count        = ai_n;
        ack.uptime_sec      = (uint16_t)((now_ms - rt->boot_ms) / 1000UL);
        memcpy(ack_dst, &ack, sizeof(ack));

        uint16_t total_pl = (uint16_t)(sizeof(MechMiniIoAckFixed) + (size_t)ai_n * sizeof(MechMiniAiRead));
        return mm_finalize_frame_inplace(
            tx_buf, tx_cap, MM_OP_IO_EXCHANGE_ACK, hdr.seq, rt->uid64, total_pl
        );
    }

    if (hdr.opcode == MM_OP_SAFE_OFF) {
        mm_mcu_enter_safe_off(rt, 0U);
        MechMiniSafeOffAck ack;
        ack.do_safe_mask = rt->do_actual_mask;
        return mm_build_frame(
            tx_buf, tx_cap, MM_OP_SAFE_OFF_ACK, hdr.seq, rt->uid64, &ack, sizeof(ack)
        );
    }

    return 0;
}

/* Feed one byte from USB Serial into COBS decoder using off-stack rt->scratch_rx/tx buffers. */
static inline size_t mm_mcu_usb_feed_byte(
    MechMiniMcuRuntime* rt,
    uint8_t byte_in,
    uint32_t now_ms,
    uint8_t* cobs_tx_buf,
    size_t cobs_tx_cap
) {
    if (byte_in == 0x00U) {
        if (rt->usb_rx_overflow || rt->usb_rx_len == 0) {
            rt->usb_rx_len      = 0;
            rt->usb_rx_overflow = 0;
            return 0;
        }
        size_t raw_len = mm_cobs_decode(
            rt->usb_rx_buf, rt->usb_rx_len, rt->scratch_rx, sizeof(rt->scratch_rx)
        );
        rt->usb_rx_len = 0;
        if (raw_len == 0) return 0;

        size_t tx_raw_len = mm_mcu_handle_raw_frame(
            rt, rt->scratch_rx, raw_len, MM_TRANSPORT_USB_COBS, now_ms,
            rt->scratch_tx, sizeof(rt->scratch_tx)
        );
        if (tx_raw_len == 0) return 0;
        return mm_cobs_encode_with_delim(rt->scratch_tx, tx_raw_len, cobs_tx_buf, cobs_tx_cap);
    }

    if (rt->usb_rx_len < MECH_MINI_MCU_MAX_COBS_FRAME) {
        rt->usb_rx_buf[rt->usb_rx_len++] = byte_in;
    } else {
        rt->usb_rx_overflow = 1U;
    }
    return 0;
}

/*
 * Linear acceleration/deceleration velocity profiler (called every ~1..2 ms).
 * Updates rt->stepper_vel_sps smoothly toward stepper_target and sets MM_STATUS_STEPPER_IN_POS.
 */
static inline void mm_mcu_stepper_ramp_tick(MechMiniMcuRuntime* rt, uint32_t now_ms) {
    uint32_t dt_ms = now_ms - rt->last_ramp_ms;
    if (dt_ms == 0UL) return;
    if (dt_ms > 50UL) dt_ms = 50UL;
    rt->last_ramp_ms = now_ms;

    if (!rt->stepper_cmd_enabled || (rt->status_flags & MM_STATUS_SAFE_OFF_ACTIVE)) {
        rt->stepper_vel_sps = 0;
        return;
    }

    int32_t pos = rt->stepper_actual;
    int32_t tgt = rt->stepper_target;
    int32_t rem = tgt - pos;
    if (rem == 0) {
        rt->stepper_vel_sps = 0;
        rt->status_flags |= MM_STATUS_STEPPER_IN_POS;
        return;
    }

    rt->status_flags &= (uint8_t)~MM_STATUS_STEPPER_IN_POS;
    int32_t max_v = (int32_t)(rt->stepper_max_hz > 50000UL ? 50000UL : rt->stepper_max_hz);
    if (max_v < 50L) max_v = 50L;
    uint32_t accel = rt->stepper_accel_sps2 > 0UL ? rt->stepper_accel_sps2 : 10000UL;
    int32_t dv = (int32_t)((accel * dt_ms) / 1000UL);
    if (dv < 10L) dv = 10L;

    int32_t dir = (rem > 0) ? 1L : -1L;
    int32_t abs_rem = (rem > 0) ? rem : -rem;
    int64_t v_abs = (rt->stepper_vel_sps >= 0) ? rt->stepper_vel_sps : -rt->stepper_vel_sps;
    int64_t stop_steps = (v_abs * v_abs) / (int64_t)(2ULL * accel) + 1;

    /* Reverse if moving away from target, or decelerate when within stopping distance */
    if ((rt->stepper_vel_sps > 0 && dir < 0) || (rt->stepper_vel_sps < 0 && dir > 0) ||
        (int64_t)abs_rem <= stop_steps) {
        if (v_abs <= dv) {
            rt->stepper_vel_sps = dir * ((abs_rem < 50L) ? 50L : dv);
        } else {
            rt->stepper_vel_sps -= (rt->stepper_vel_sps > 0 ? dv : -dv);
        }
    } else {
        rt->stepper_vel_sps += dir * dv;
        if (rt->stepper_vel_sps > max_v)  rt->stepper_vel_sps = max_v;
        if (rt->stepper_vel_sps < -max_v) rt->stepper_vel_sps = -max_v;
    }
}

/* High-rate software pulse generator for SAMD21/SAMD51/STM32H747 GPIO stepper axes */
static inline void mm_mcu_stepper_soft_pulse_tick(MechMiniMcuRuntime* rt, uint32_t now_us) {
    uint32_t dt_us = now_us - rt->last_step_us;
    rt->last_step_us = now_us;
    if (!rt->stepper_cmd_enabled || rt->stepper_vel_sps == 0 || dt_us > 100000UL) {
        rt->step_accum_us = 0UL;
        return;
    }
    if (rt->stepper_actual == rt->stepper_target) {
        rt->stepper_vel_sps = 0;
        rt->status_flags |= MM_STATUS_STEPPER_IN_POS;
        return;
    }

    uint32_t abs_hz = (uint32_t)(rt->stepper_vel_sps > 0 ? rt->stepper_vel_sps : -rt->stepper_vel_sps);
    if (abs_hz == 0UL) return;
    uint32_t period_us = 1000000UL / abs_hz;
    if (period_us < 20UL) period_us = 20UL;

    rt->step_accum_us += dt_us;
    int dir_sign = (rt->stepper_target > rt->stepper_actual) ? 1 : -1;
    uint8_t max_burst = 4;
    while (rt->step_accum_us >= period_us && rt->stepper_actual != rt->stepper_target && max_burst-- > 0) {
        rt->step_accum_us -= period_us;
        if (rt->hw.stepper_step_pulse) {
            rt->hw.stepper_step_pulse(rt, dir_sign);
        }
        rt->stepper_actual += dir_sign;
    }
    if (rt->stepper_actual == rt->stepper_target) {
        rt->stepper_vel_sps = 0;
        rt->status_flags |= MM_STATUS_STEPPER_IN_POS;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* MECH_MINI_MCU_CORE_H */
