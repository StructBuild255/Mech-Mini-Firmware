/*
 * Mech-Mini Stateless Universal Local I/O Firmware — Arduino Opta (STM32H747 + Ethernet + USB-C + OptaBlue)
 *
 * Zero-Edit Universal Image (flash identical .ino to every Arduino Opta):
 *   - Reads STM32H747 96-bit factory Silicon UID (0x1FF1E800) into deterministic uid64 (zero flash/EEPROM state)
 *   - Unique locally-administered MAC derived from uid64: 02:4D:<b3>:<b2>:<b1>:<b0> (zero DIN-rail L2 collisions)
 *   - Instant (<50 ms, zero DHCP stall) provisional boot onto 192.168.77.(180 + uid64 % 70)/24 (gw 192.168.77.1)
 *   - Dynamic Coordinator Lease (MM_PKT_ASSIGN_IP): updates Opta Ethernet IP/mask/gw in-place to staging (.100..179)
 *     or deterministic Slot IP (.11..74) and immediately unicasts MECH_HELLO + WHOAMI_ACK to master_ipv4:12077
 *   - Dual transport: Stateless Ethernet UDP (:12077) + USB-C CDC COBS (115200/921600)
 *   - Built-in Opta terminals: I1..I8 (0-10V AI / 0-24V DI live configurable via PIN_CONFIG) + O1..O4 relays
 *   - Auto-discovers attached OptaBlue expansion slices (D1608E Mech Relay, D1608S Solid-State, A0602 Analog/PWM)
 *   - Hardware STM32/Mbed Watchdog + 250 ms comm-lease drop to configured safe states across base + expansion slices
 */

#include <Arduino.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <stdio.h>

#if defined(__has_include)
  #if __has_include(<mbed.h>)
    #include <mbed.h>
    #define MM_HAS_MBED_WDT 1
  #endif
  #if __has_include("OptaBlue.h")
    #include "OptaBlue.h"
    #define MM_HAS_OPTA_BLUE 1
  #endif
#endif

#include <mech_mini_mcu_core.h>

/* Built-in Arduino Opta pin definitions (fallback guards if compiled outside arduino:mbed_opta:opta) */
#ifndef A0
  #define A0 0
  #define A1 1
  #define A2 2
  #define A3 3
  #define A4 4
  #define A5 5
  #define A6 6
  #define A7 7
#endif
#ifndef D0
  #define D0 8
  #define D1 9
  #define D2 10
  #define D3 11
#endif

static const uint8_t kOptaInPins[8]    = { A0, A1, A2, A3, A4, A5, A6, A7 };
static const uint8_t kOptaRelayPins[4] = { D0, D1, D2, D3 };

struct OptaSliceMap {
    uint8_t exp_index;
    uint8_t slot_type;
    uint8_t first_in_chan;
    uint8_t in_count;
    uint8_t first_out_chan;
    uint8_t out_count;
};

static MechMiniMcuRuntime g_rt;
static EthernetUDP        g_udp;
static bool               g_eth_up            = false;
static bool               g_udp_bound         = false;
static EthernetLinkStatus g_prev_eth_link     = Unknown;
static uint32_t           g_last_link_poll_ms = 0;
static uint32_t           g_last_usb_hello_ms = 0;
#ifdef MM_HAS_OPTA_BLUE
static uint8_t            g_num_exp   = 0;
static OptaSliceMap       g_exp_map[5];
#endif

static uint64_t readStm32H7Uid64() {
#if defined(ARDUINO_OPTA) || defined(STM32H747xx)
    const volatile uint32_t* uid_base = (const volatile uint32_t*)0x1FF1E800UL;
    uint64_t w0 = (uint64_t)uid_base[0];
    uint64_t w1 = (uint64_t)uid_base[1];
    uint64_t w2 = (uint64_t)uid_base[2];
    uint64_t uid = ((w0 ^ w2) << 32) | (w1 ^ (w2 << 16));
    return (uid != 0ULL) ? uid : 0x4F50544100000001ULL;
#else
    return 0x4F50544100000001ULL;
#endif
}

static void hwApplyBaseModes() {
    analogReadResolution(12);
    for (uint8_t i = 0; i < 8; i++) {
        pinMode(kOptaInPins[i], INPUT);
    }
    for (uint8_t i = 0; i < 4; i++) {
        pinMode(kOptaRelayPins[i], OUTPUT);
    }
}

static void cbStepperStepPulse(MechMiniMcuRuntime* rt, int dir_sign) {
    /* Optional solid-state expansion / relay pulse output if configured */
    if (rt->stepper_pul_chan >= 8 && rt->stepper_pul_chan < 12 &&
        rt->stepper_dir_chan >= 8 && rt->stepper_dir_chan < 12) {
        uint8_t pul_pin = kOptaRelayPins[rt->stepper_pul_chan - 8];
        uint8_t dir_pin = kOptaRelayPins[rt->stepper_dir_chan - 8];
        digitalWrite(dir_pin, (dir_sign > 0) ? HIGH : LOW);
        digitalWrite(pul_pin, HIGH);
        delayMicroseconds(4);
        digitalWrite(pul_pin, LOW);
    }
}

static void syncAllOptaOutputs(MechMiniMcuRuntime* rt, bool force_safe) {
    uint64_t actual_do = 0ULL;

    /* 1. Built-in Opta O1..O4 relays (channels 8..11) */
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t ch = 8U + i;
        if (ch >= rt->channel_count) break;
        bool on = force_safe
            ? (rt->chan_safe_val[ch] != 0)
            : (((rt->do_cmd_mask >> ch) & 1ULL) != 0ULL);
        digitalWrite(kOptaRelayPins[i], on ? HIGH : LOW);
        if (on) actual_do |= (1ULL << ch);
    }

#ifdef MM_HAS_OPTA_BLUE
    /* 2. OptaBlue Expansion Slices (D1608E, D1608S, A0602) */
    for (uint8_t s = 0; s < g_num_exp; s++) {
        const OptaSliceMap& sm = g_exp_map[s];
        if (sm.slot_type == MM_SLOT_OPTA_D1608E || sm.slot_type == MM_SLOT_OPTA_D1608S) {
            Opta::DigitalExpansion exp = Opta::OptaController.getExpansion(sm.exp_index);
            if (exp) {
                for (uint8_t o = 0; o < sm.out_count; o++) {
                    uint8_t ch = sm.first_out_chan + o;
                    if (ch >= rt->channel_count) break;
                    bool on = force_safe
                        ? (rt->chan_safe_val[ch] != 0)
                        : (((rt->do_cmd_mask >> ch) & 1ULL) != 0ULL);
                    exp.digitalWrite(o, on ? HIGH : LOW, false);
                    if (on) actual_do |= (1ULL << ch);
                }
                exp.updateDigitalOutputs();
            }
        } else if (sm.slot_type == MM_SLOT_OPTA_A0602) {
            Opta::AnalogExpansion aexp = Opta::OptaController.getExpansion(sm.exp_index);
            if (aexp) {
                for (uint8_t o = 0; o < sm.out_count; o++) {
                    uint8_t ch = sm.first_out_chan + o;
                    if (ch >= rt->channel_count) break;
                    uint16_t raw = force_safe ? rt->chan_safe_val[ch] : rt->chan_ao_val[ch];
                    if (rt->chans[ch].cur_mode == MM_MODE_PWM_OUT) {
                        uint16_t duty_permille = (raw > 1000U) ? 1000U : raw;
                        aexp.setPwm(o, 1000U, duty_permille / 10U);
                    } else {
                        /* 0..4095 normalized -> 0.0..10.0V DAC output */
                        float volts = ((float)(raw > 4095U ? 4095U : raw) * 10.0f) / 4095.0f;
                        aexp.pinVoltage(o, volts, true);
                    }
                }
            }
        }
    }
#endif

    rt->do_actual_mask = actual_do;
}

static void cbApplySafeOutputs(MechMiniMcuRuntime* rt) {
    syncAllOptaOutputs(rt, true);
}

static void cbSyncIo(MechMiniMcuRuntime* rt) {
    syncAllOptaOutputs(rt, false);
    uint64_t di = 0ULL;

    /* 1. Built-in Opta I1..I8 (channels 0..7: 0-10V 12-bit AI or ~4.2V threshold DI) */
    for (uint8_t ch = 0; ch < 8 && ch < rt->channel_count; ch++) {
        uint16_t adc12 = (uint16_t)analogRead(kOptaInPins[ch]);
        if (adc12 > 4095U) adc12 = 4095U;
        rt->chan_ai_val[ch] = adc12;
        if (rt->chans[ch].cur_mode == MM_MODE_DI) {
            /* Opta input divider maps 0-10V -> 0-4095; > ~3.8V (1550 counts) = logic HIGH */
            if (adc12 >= 1550U || digitalRead(kOptaInPins[ch]) == HIGH) {
                di |= (1ULL << ch);
            }
        }
    }

#ifdef MM_HAS_OPTA_BLUE
    /* 2. Expansion Inputs */
    Opta::OptaController.update();
    for (uint8_t s = 0; s < g_num_exp; s++) {
        const OptaSliceMap& sm = g_exp_map[s];
        if (sm.slot_type == MM_SLOT_OPTA_D1608E || sm.slot_type == MM_SLOT_OPTA_D1608S) {
            Opta::DigitalExpansion exp = Opta::OptaController.getExpansion(sm.exp_index);
            if (exp) {
                exp.updateDigitalInputs();
                for (uint8_t i = 0; i < sm.in_count; i++) {
                    uint8_t ch = sm.first_in_chan + i;
                    if (ch >= rt->channel_count) break;
                    if (rt->chans[ch].cur_mode == MM_MODE_AI) {
                        uint16_t v = exp.analogRead(i, true);
                        rt->chan_ai_val[ch] = (v > 4095U) ? (v >> 4) : v;
                    } else {
                        if (exp.digitalRead(i, false) == HIGH) di |= (1ULL << ch);
                    }
                }
            }
        } else if (sm.slot_type == MM_SLOT_OPTA_A0602) {
            Opta::AnalogExpansion aexp = Opta::OptaController.getExpansion(sm.exp_index);
            if (aexp) {
                for (uint8_t i = 0; i < sm.in_count; i++) {
                    uint8_t ch = sm.first_in_chan + i;
                    if (ch >= rt->channel_count) break;
                    float volts = aexp.pinVoltage(i, true);
                    if (volts < 0.0f) volts = 0.0f;
                    if (volts > 10.0f) volts = 10.0f;
                    uint16_t norm12 = (uint16_t)((volts * 4095.0f) / 10.0f);
                    rt->chan_ai_val[ch] = norm12;
                    if (rt->chans[ch].cur_mode == MM_MODE_DI && norm12 >= 1550U) {
                        di |= (1ULL << ch);
                    }
                }
            }
        }
    }
#endif

    rt->di_mask = di;
}

static void cbOnPinConfig(MechMiniMcuRuntime* rt, const MechMiniPinConfigFixed* cfg) {
    (void)cfg;
#ifdef MM_HAS_OPTA_BLUE
    for (uint8_t s = 0; s < g_num_exp; s++) {
        const OptaSliceMap& sm = g_exp_map[s];
        if (sm.slot_type == MM_SLOT_OPTA_A0602) {
            Opta::AnalogExpansion aexp = Opta::OptaController.getExpansion(sm.exp_index);
            if (aexp) {
                for (uint8_t i = 0; i < sm.in_count; i++) {
                    uint8_t ch = sm.first_in_chan + i;
                    if (ch < rt->channel_count) {
                        if (rt->chans[ch].cur_mode == MM_MODE_DI) {
                            aexp.beginChannelAsDigitalInput(i);
                        } else {
                            aexp.beginChannelAsAdc(i, Opta::OA_VOLTAGE_ADC, true, false, true, 0);
                        }
                    }
                }
                for (uint8_t o = 0; o < sm.out_count; o++) {
                    uint8_t ch = sm.first_out_chan + o;
                    if (ch < rt->channel_count && rt->chans[ch].cur_mode != MM_MODE_PWM_OUT) {
                        aexp.beginChannelAsDac(o, Opta::OA_VOLTAGE_DAC, true, false, Opta::OA_SLEW_RATE_0);
                    }
                }
            }
        }
    }
#else
    (void)rt;
#endif
}

static void buildOptaManifestAndSlices() {
#ifdef MM_HAS_OPTA_BLUE
    memset(g_exp_map, 0, sizeof(g_exp_map));
#endif
    mm_mcu_add_slot(&g_rt, 0, MM_SLOT_BASE, 8, 4, 8, 0, "OPTA-BASE");
    char lbl[6];

    /* Channels 0..7: I1..I8 (0-10V AI / DI configurable) */
    for (uint8_t i = 0; i < 8; i++) {
        snprintf(lbl, sizeof(lbl), "I%u", (unsigned)(i + 1U));
        mm_mcu_add_channel(
            &g_rt, 0, i, MM_CAP_DI | MM_CAP_AI, MM_MODE_DI, MM_CHFLAG_ANALOG_0_10V, 0, lbl
        );
    }

    /* Channels 8..11: O1..O4 (10A Relays) */
    for (uint8_t i = 0; i < 4; i++) {
        snprintf(lbl, sizeof(lbl), "O%u", (unsigned)(i + 1U));
        mm_mcu_add_channel(&g_rt, 0, 8U + i, MM_CAP_DO, MM_MODE_DO, MM_CHFLAG_RELAY, 0, lbl);
    }

#ifdef MM_HAS_OPTA_BLUE
    Opta::OptaController.begin();
    uint8_t exp_total = Opta::OptaController.getExpansionNum();
    if (exp_total > 5) exp_total = 5;
    g_num_exp = 0;

    for (uint8_t e = 0; e < exp_total; e++) {
        Opta::ExpansionType_t et = Opta::OptaController.getExpansionType(e);
        uint8_t slot_num = (uint8_t)(e + 1U);

        if (et == Opta::EXPANSION_OPTA_DIGITAL_MEC || et == Opta::EXPANSION_OPTA_DIGITAL_STS) {
            bool is_sts = (et == Opta::EXPANSION_OPTA_DIGITAL_STS);
            uint8_t stype = is_sts ? MM_SLOT_OPTA_D1608S : MM_SLOT_OPTA_D1608E;
            mm_mcu_add_slot(&g_rt, slot_num, stype, 16, 8, 16, 0, is_sts ? "D1608S" : "D1608E");

            OptaSliceMap& sm = g_exp_map[g_num_exp++];
            sm.exp_index     = e;
            sm.slot_type     = stype;
            sm.first_in_chan = g_rt.channel_count;

            uint8_t added_in = 0;
            for (uint8_t i = 0; i < 16 && g_rt.channel_count < MECH_MINI_MAX_CHANNELS; i++) {
                snprintf(lbl, sizeof(lbl), "E%uI%u", (unsigned)slot_num, (unsigned)(i + 1U));
                mm_mcu_add_channel(
                    &g_rt, slot_num, i, MM_CAP_DI | MM_CAP_AI, MM_MODE_DI, MM_CHFLAG_ANALOG_0_10V, 0, lbl
                );
                added_in++;
            }
            sm.in_count       = added_in;
            sm.first_out_chan = g_rt.channel_count;

            uint8_t added_out = 0;
            for (uint8_t o = 0; o < 8 && g_rt.channel_count < MECH_MINI_MAX_CHANNELS; o++) {
                snprintf(lbl, sizeof(lbl), "E%uO%u", (unsigned)slot_num, (unsigned)(o + 1U));
                mm_mcu_add_channel(
                    &g_rt, slot_num, o, MM_CAP_DO, MM_MODE_DO, is_sts ? 0 : MM_CHFLAG_RELAY, 0, lbl
                );
                added_out++;
            }
            sm.out_count = added_out;
        } else if (et == Opta::EXPANSION_OPTA_ANALOG) {
            mm_mcu_add_slot(&g_rt, slot_num, MM_SLOT_OPTA_A0602, 0, 0, 6, 2, "A0602");

            OptaSliceMap& sm = g_exp_map[g_num_exp++];
            sm.exp_index     = e;
            sm.slot_type     = MM_SLOT_OPTA_A0602;
            sm.first_in_chan = g_rt.channel_count;

            uint8_t added_in = 0;
            for (uint8_t i = 0; i < 6 && g_rt.channel_count < MECH_MINI_MAX_CHANNELS; i++) {
                snprintf(lbl, sizeof(lbl), "E%uA%u", (unsigned)slot_num, (unsigned)(i + 1U));
                mm_mcu_add_channel(
                    &g_rt, slot_num, i, MM_CAP_AI | MM_CAP_DI, MM_MODE_AI, MM_CHFLAG_ANALOG_0_10V, 0, lbl
                );
                added_in++;
            }
            sm.in_count       = added_in;
            sm.first_out_chan = g_rt.channel_count;

            uint8_t added_out = 0;
            for (uint8_t o = 0; o < 2 && g_rt.channel_count < MECH_MINI_MAX_CHANNELS; o++) {
                snprintf(lbl, sizeof(lbl), "E%uQ%u", (unsigned)slot_num, (unsigned)(o + 1U));
                mm_mcu_add_channel(
                    &g_rt, slot_num, o, MM_CAP_AO | MM_CAP_PWM_OUT, MM_MODE_AO, MM_CHFLAG_PWM, 0, lbl
                );
                added_out++;
            }
            sm.out_count = added_out;
        }
    }
#endif
}

static inline void kickOptaWdt() {
#ifdef MM_HAS_MBED_WDT
    mbed::Watchdog::get_instance().kick();
#endif
}

static inline IPAddress mmUnpackIp(uint32_t ipv4_be) {
    return IPAddress(
        (uint8_t)(ipv4_be & 0xFFUL),
        (uint8_t)((ipv4_be >> 8) & 0xFFUL),
        (uint8_t)((ipv4_be >> 16) & 0xFFUL),
        (uint8_t)((ipv4_be >> 24) & 0xFFUL)
    );
}

static void ensureOptaUdpBound() {
    if (!g_eth_up) return;
    if (!g_udp_bound && Ethernet.linkStatus() == LinkON) {
        if (g_udp.begin(MECH_MINI_UDP_PORT)) {
            g_udp_bound = true;
        }
    }
}

static void emitUdpHelloBeacon(uint16_t dst_port) {
    if (!g_eth_up) return;
    ensureOptaUdpBound();
    if (!g_udp_bound) return;
    size_t udp_hlen = mm_mcu_build_hello_frame(
        &g_rt, MM_OP_MECH_HELLO, MM_TRANSPORT_ETHERNET_UDP,
        g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
    );
    if (udp_hlen == 0) return;

    uint16_t port = (dst_port != 0U) ? dst_port : MECH_MINI_UDP_PORT;

    /* 1. Limited broadcast 255.255.255.255:12077 (zero gateway ARP dependency) */
    kickOptaWdt();
    IPAddress lim_bcast(255, 255, 255, 255);
    g_udp.beginPacket(lim_bcast, MECH_MINI_UDP_PORT);
    g_udp.write(g_rt.scratch_tx, udp_hlen);
    g_udp.endPacket();
    kickOptaWdt();

    /* 2. Directed subnet broadcast (e.g. 192.168.77.255:12077) */
    uint32_t sub_bcast_be = g_rt.ipv4_be | (~g_rt.subnet_mask_be);
    if (sub_bcast_be != 0UL && sub_bcast_be != 0xFFFFFFFFUL) {
        IPAddress sub_bcast = mmUnpackIp(sub_bcast_be);
        g_udp.beginPacket(sub_bcast, MECH_MINI_UDP_PORT);
        g_udp.write(g_rt.scratch_tx, udp_hlen);
        g_udp.endPacket();
        kickOptaWdt();
    }

    /* 3. Unicast directly to Dedicated Local I/O coordinator (default 192.168.77.1:12077 or locked master_ipv4) */
    if (g_rt.master_ipv4_be != 0UL) {
        IPAddress master_ip = mmUnpackIp(g_rt.master_ipv4_be);
        g_udp.beginPacket(master_ip, port);
        g_udp.write(g_rt.scratch_tx, udp_hlen);
        g_udp.endPacket();
        kickOptaWdt();
    }
}

static void cbOnAssignIp(MechMiniMcuRuntime* rt, const MechMiniAssignIp* assign) {
    (void)assign;
    if (!g_eth_up) return;
    IPAddress new_ip   = mmUnpackIp(rt->ipv4_be);
    IPAddress new_mask = mmUnpackIp(rt->subnet_mask_be);
    IPAddress master   = mmUnpackIp(rt->master_ipv4_be);

    kickOptaWdt();
    g_udp.stop();
    g_udp_bound = false;
#ifdef MM_HAS_MBED_WDT
    Ethernet.disconnect();
    Ethernet.begin(rt->mac, new_ip, master, master, new_mask, 40UL, 40UL);
#else
    Ethernet.setLocalIP(new_ip);
    Ethernet.setSubnetMask(new_mask);
    Ethernet.setGatewayIP(master);
#endif
    if (g_udp.begin(MECH_MINI_UDP_PORT)) {
        g_udp_bound = true;
    }
    kickOptaWdt();
}

static void initOptaEthernetFieldbus() {
    IPAddress boot_ip   = mmUnpackIp(g_rt.ipv4_be);
    IPAddress boot_mask = mmUnpackIp(g_rt.subnet_mask_be);
    IPAddress boot_gw   = mmUnpackIp(g_rt.master_ipv4_be);

    /* Instant (<50 ms, non-blocking Mbed LwIP) provisional Local I/O Backplane boot */
#ifdef MM_HAS_MBED_WDT
    Ethernet.begin(g_rt.mac, boot_ip, boot_gw, boot_gw, boot_mask, 40UL, 40UL);
#else
    Ethernet.begin(g_rt.mac, boot_ip, boot_gw, boot_gw, boot_mask);
#endif

    IPAddress cur = Ethernet.localIP();
    if (Ethernet.hardwareStatus() != EthernetNoHardware &&
        cur != IPAddress(0, 0, 0, 0) && cur != IPAddress(255, 255, 255, 255)) {
        g_eth_up        = true;
        g_prev_eth_link = Ethernet.linkStatus();
        ensureOptaUdpBound();
    }
}

void setup() {
    Serial.begin(115200);

    uint64_t uid = readStm32H7Uid64();
    mm_mcu_init(&g_rt, uid, MM_BOARD_ARDUINO_OPTA, 1, 3, 0x4FU, millis());
    g_rt.hw.on_assign_ip       = cbOnAssignIp;
    g_rt.hw.on_pin_config      = cbOnPinConfig;
    g_rt.hw.apply_safe_outputs = cbApplySafeOutputs;
    g_rt.hw.sync_io            = cbSyncIo;
    g_rt.hw.stepper_step_pulse = cbStepperStepPulse;

    hwApplyBaseModes();
    buildOptaManifestAndSlices();
    cbOnPinConfig(&g_rt, NULL);
    mm_mcu_enter_safe_off(&g_rt, 0U);

    initOptaEthernetFieldbus();
    uint32_t boot_now     = millis();
    g_rt.last_hello_tx_ms = boot_now;
    g_last_link_poll_ms   = boot_now;
    g_last_usb_hello_ms   = boot_now;

#ifdef MM_HAS_MBED_WDT
    /* Hardware MCU lockup watchdog (1 s); comm-lease safe-off runs in software at exact 250 ms */
    mbed::Watchdog::get_instance().start(1000);
#endif
    emitUdpHelloBeacon(MECH_MINI_UDP_PORT);
}

void loop() {
    kickOptaWdt();
    uint32_t now_ms = millis();
    uint32_t now_us = micros();

    /* 1. Enforce 250 ms comm-lease watchdog */
    mm_mcu_check_lease(&g_rt, now_ms);

    /* 2. Stepper profiler */
    mm_mcu_stepper_ramp_tick(&g_rt, now_ms);
    mm_mcu_stepper_soft_pulse_tick(&g_rt, now_us);

    /* 3. Stateless Ethernet UDP (:12077) RX/TX */
    if (g_eth_up) {
        ensureOptaUdpBound();
        int pkt_sz = g_udp_bound ? g_udp.parsePacket() : 0;
        if (pkt_sz > 0) {
            IPAddress remote_ip   = g_udp.remoteIP();
            uint16_t  remote_port = g_udp.remotePort();
            int cap = (int)sizeof(g_rt.scratch_rx);
            int rd  = g_udp.read(g_rt.scratch_rx, (pkt_sz > cap) ? cap : pkt_sz);
            if (rd > 0) {
                size_t tx_len = mm_mcu_handle_raw_frame(
                    &g_rt, g_rt.scratch_rx, (size_t)rd, MM_TRANSPORT_ETHERNET_UDP,
                    now_ms, g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
                );
                if (tx_len > 0) {
                    if (g_rt.last_rx_opcode == MM_OP_ASSIGN_IP) {
                        IPAddress master_ip = (g_rt.master_ipv4_be != 0UL) ? mmUnpackIp(g_rt.master_ipv4_be) : remote_ip;
                        uint16_t  dst_port  = (remote_port != 0U) ? remote_port : MECH_MINI_UDP_PORT;
                        IPAddress lim_bcast(255, 255, 255, 255);
                        kickOptaWdt();
                        g_udp.beginPacket(master_ip, dst_port);
                        g_udp.write(g_rt.scratch_tx, tx_len);
                        g_udp.endPacket();
                        kickOptaWdt();

                        size_t hlen = mm_mcu_build_hello_frame(
                            &g_rt, MM_OP_MECH_HELLO, MM_TRANSPORT_ETHERNET_UDP,
                            g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
                        );
                        if (hlen > 0) {
                            g_udp.beginPacket(lim_bcast, MECH_MINI_UDP_PORT);
                            g_udp.write(g_rt.scratch_tx, hlen);
                            g_udp.endPacket();
                            kickOptaWdt();

                            g_udp.beginPacket(master_ip, dst_port);
                            g_udp.write(g_rt.scratch_tx, hlen);
                            g_udp.endPacket();
                            kickOptaWdt();
                        }
                    } else {
                        kickOptaWdt();
                        int ok = 0;
                        if (g_udp.beginPacket(remote_ip, remote_port)) {
                            g_udp.write(g_rt.scratch_tx, tx_len);
                            ok = g_udp.endPacket();
                        }
                        if (ok == 0 && g_rt.last_rx_opcode == MM_OP_WHOAMI_REQ) {
                            IPAddress lim_bcast(255, 255, 255, 255);
                            g_udp.beginPacket(lim_bcast, (remote_port != 0U) ? remote_port : MECH_MINI_UDP_PORT);
                            g_udp.write(g_rt.scratch_tx, tx_len);
                            g_udp.endPacket();
                        }
                        kickOptaWdt();
                    }
                }
            }
        }

        /* 3b. Fast Opta PHY LinkON transition beacon (<= 50 ms of cable plug-in) */
        if ((uint32_t)(now_ms - g_last_link_poll_ms) >= 50UL) {
            g_last_link_poll_ms = now_ms;
            EthernetLinkStatus ls = Ethernet.linkStatus();
            if (ls == LinkOFF) {
                if (g_prev_eth_link == LinkON) {
                    g_rt.eth_leased    = 0U;
                    g_rt.master_locked = 0U;
                }
                g_prev_eth_link = ls;
            } else if (ls == LinkON && g_prev_eth_link != LinkON) {
                g_prev_eth_link       = ls;
                g_rt.last_hello_tx_ms = now_ms;
                emitUdpHelloBeacon(MECH_MINI_UDP_PORT);
            }
        }
    }

    /* 4. USB-C CDC COBS RX/TX */
    uint8_t usb_budget = 64;
    while (Serial.available() > 0 && usb_budget-- > 0) {
        uint8_t b = (uint8_t)Serial.read();
        uint8_t cobs_tx[MECH_MINI_MCU_MAX_COBS_FRAME];
        size_t cobs_len = mm_mcu_usb_feed_byte(&g_rt, b, now_ms, cobs_tx, sizeof(cobs_tx));
        if (cobs_len > 0) {
            Serial.write(cobs_tx, cobs_len);
        }
    }

    /* 5a. Emit Ethernet UDP MECH_HELLO every 1000 ms whenever Ethernet is unleased */
    if (g_eth_up && !g_rt.eth_leased &&
        (uint32_t)(now_ms - g_rt.last_hello_tx_ms) >= MECH_MINI_HELLO_INTERVAL_MS) {
        g_rt.last_hello_tx_ms = now_ms;
        if (Ethernet.linkStatus() != LinkOFF) {
            emitUdpHelloBeacon(MECH_MINI_UDP_PORT);
        }
    }

    /* 5b. Emit USB-C COBS MECH_HELLO every 1000 ms when board has no active comm lease */
    if (!(g_rt.status_flags & MM_STATUS_LEASED) &&
        (uint32_t)(now_ms - g_last_usb_hello_ms) >= MECH_MINI_HELLO_INTERVAL_MS) {
        g_last_usb_hello_ms = now_ms;
        if (Serial) {
            uint8_t cobs_tx[MECH_MINI_MCU_MAX_COBS_FRAME];
            size_t usb_hlen = mm_mcu_build_hello_frame(
                &g_rt, MM_OP_MECH_HELLO, MM_TRANSPORT_USB_COBS,
                g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
            );
            if (usb_hlen > 0) {
                size_t clen = mm_cobs_encode_with_delim(g_rt.scratch_tx, usb_hlen, cobs_tx, sizeof(cobs_tx));
                if (clen > 0) Serial.write(cobs_tx, clen);
            }
        }
    }
}
