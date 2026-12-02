/*
 * Mech-Mini Stateless Universal Local I/O Firmware — ProductivityOpen P1AM-100 & P1AM-200
 *
 * Zero-Edit Universal Image (flash identical .ino to every P1AM-100 / P1AM-200):
 *   - Auto-detects SAMD21 (P1AM-100) vs SAMD51 (P1AM-200) and reads 128-bit Silicon Serial UID (zero EEPROM/SD state)
 *   - Unique locally-administered MAC derived from uid64: 02:4D:<b3>:<b2>:<b1>:<b0> (zero DIN-rail L2 collisions)
 *   - Instant (<50 ms, zero DHCP stall) provisional boot onto 192.168.77.(180 + uid64 % 70)/24 (gw 192.168.77.1)
 *   - Dynamic Coordinator Lease (MM_PKT_ASSIGN_IP): updates W5500 IP/mask/gw in-place to staging (.100..179)
 *     or deterministic Slot IP (.11..74) and immediately unicasts MECH_HELLO + WHOAMI_ACK to master_ipv4:12077
 *   - Dual transport: Stateless P1AM-ETH W5500 UDP (:12077) + Native USB CDC COBS (115200/921600)
 *   - Calls P1.init() + P1.readSlotProps(1..15) on boot to auto-discover attached P1000 DI/DO/Relay/AI/AO modules
 *     and include their exact slot layout in MECH_HELLO / WHOAMI_ACK
 *   - Header GPIO HDR0..HDR3 support live DI / DO / PWM_OUT / STEPPER_PUL_DIR linear motion ramp
 *   - Enforces 250 ms comm-lease drop to safe states across all P1000 discrete/analog outputs + GPIO
 */

#include <Arduino.h>
#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <P1AM.h>
#include <stdio.h>

#include <mech_mini_mcu_core.h>

#ifndef P1AM_ETH_CS_PIN
  #define P1AM_ETH_CS_PIN 5
#endif

static const uint8_t kHdrPins[4] = { 0, 1, 2, 3 };

struct P1SlotRuntime {
    uint8_t di_count;
    uint8_t do_count;
    uint8_t ai_count;
    uint8_t ao_count;
    uint8_t first_di_chan;
    uint8_t first_do_chan;
    uint8_t first_ai_chan;
    uint8_t first_ao_chan;
};

static MechMiniMcuRuntime g_rt;
static EthernetUDP        g_udp;
static bool               g_eth_up            = false;
static bool               g_udp_bound         = false;
static EthernetLinkStatus g_prev_eth_link     = Unknown;
static uint32_t           g_last_link_poll_ms = 0;
static uint32_t           g_last_usb_hello_ms = 0;
static uint8_t            g_num_p1            = 0;
static P1SlotRuntime      g_p1_slots[16];

static uint64_t readSamdSiliconUid64() {
#if defined(__SAMD51__)
    /* SAMD51 (P1AM-200) 128-bit Unique Serial Number registers */
    const volatile uint32_t* w0 = (const volatile uint32_t*)0x008061FCUL;
    const volatile uint32_t* w1 = (const volatile uint32_t*)0x00806010UL;
    const volatile uint32_t* w2 = (const volatile uint32_t*)0x00806014UL;
    const volatile uint32_t* w3 = (const volatile uint32_t*)0x00806018UL;
    uint64_t hi = (uint64_t)(*w0 ^ *w2);
    uint64_t lo = (uint64_t)(*w1 ^ *w3);
    uint64_t uid = (hi << 32) | lo;
    return (uid != 0ULL) ? uid : 0x5031414D00200001ULL;
#elif defined(ARDUINO_ARCH_SAMD)
    /* SAMD21G18A (P1AM-100) 128-bit Unique Serial Number registers */
    const volatile uint32_t* w0 = (const volatile uint32_t*)0x0080A00CUL;
    const volatile uint32_t* w1 = (const volatile uint32_t*)0x0080A040UL;
    const volatile uint32_t* w2 = (const volatile uint32_t*)0x0080A044UL;
    const volatile uint32_t* w3 = (const volatile uint32_t*)0x0080A048UL;
    uint64_t hi = (uint64_t)(*w0 ^ *w2);
    uint64_t lo = (uint64_t)(*w1 ^ *w3);
    uint64_t uid = (hi << 32) | lo;
    return (uid != 0ULL) ? uid : 0x5031414D00100001ULL;
#else
    return 0x5031414D00000001ULL;
#endif
}

static uint8_t detectP1BoardModel() {
#if defined(__SAMD51__)
    return MM_BOARD_P1AM_200;
#else
    return MM_BOARD_P1AM_100;
#endif
}

static void hwApplyHdrModes() {
    for (uint8_t i = 0; i < 4 && i < g_rt.channel_count; i++) {
        uint8_t mode = g_rt.chans[i].cur_mode;
        if (mode == MM_MODE_DO || mode == MM_MODE_PWM_OUT || mode == MM_MODE_STEPPER_PUL_DIR) {
            pinMode(kHdrPins[i], OUTPUT);
        } else {
            pinMode(kHdrPins[i], INPUT);
        }
    }
    if (g_rt.stepper_enable_cfg &&
        g_rt.stepper_pul_chan < 4 &&
        g_rt.stepper_dir_chan < 4) {
        pinMode(kHdrPins[g_rt.stepper_pul_chan], OUTPUT);
        pinMode(kHdrPins[g_rt.stepper_dir_chan], OUTPUT);
        digitalWrite(kHdrPins[g_rt.stepper_pul_chan], LOW);
        digitalWrite(kHdrPins[g_rt.stepper_dir_chan], LOW);
    }
}

static void cbStepperStepPulse(MechMiniMcuRuntime* rt, int dir_sign) {
    if (rt->stepper_pul_chan >= 4 || rt->stepper_dir_chan >= 4) return;
    uint8_t pul_pin = kHdrPins[rt->stepper_pul_chan];
    uint8_t dir_pin = kHdrPins[rt->stepper_dir_chan];
    digitalWrite(dir_pin, (dir_sign > 0) ? HIGH : LOW);
    digitalWrite(pul_pin, HIGH);
    delayMicroseconds(4);
    digitalWrite(pul_pin, LOW);
}

static void syncOutputs(MechMiniMcuRuntime* rt, bool force_safe) {
    uint64_t actual_do = 0ULL;

    /* 1. Base MKR Header GPIOs (channels 0..3) */
    for (uint8_t ch = 0; ch < 4 && ch < rt->channel_count; ch++) {
        if (rt->stepper_enable_cfg && (ch == rt->stepper_pul_chan || ch == rt->stepper_dir_chan)) {
            continue;
        }
        uint8_t mode = rt->chans[ch].cur_mode;
        if (mode == MM_MODE_DO) {
            bool on = force_safe
                ? (rt->chan_safe_val[ch] != 0)
                : (((rt->do_cmd_mask >> ch) & 1ULL) != 0ULL);
            digitalWrite(kHdrPins[ch], on ? HIGH : LOW);
            if (on) actual_do |= (1ULL << ch);
        } else if (mode == MM_MODE_PWM_OUT) {
            uint16_t permille = force_safe ? rt->chan_safe_val[ch] : rt->chan_ao_val[ch];
            if (permille > 1000U) permille = 1000U;
            uint8_t pwm8 = (uint8_t)(((uint32_t)permille * 255UL) / 1000UL);
            analogWrite(kHdrPins[ch], pwm8);
        }
    }

    /* 2. P1000 Backplane Slots 1..g_num_p1 (batched SPI writeDiscrete per slot) */
    for (uint8_t slot = 1; slot <= g_num_p1 && slot <= 15; slot++) {
        const P1SlotRuntime& sr = g_p1_slots[slot];
        if (sr.do_count > 0) {
            uint32_t slot_bits = 0;
            for (uint8_t b = 0; b < sr.do_count; b++) {
                uint8_t ch = sr.first_do_chan + b;
                if (ch >= rt->channel_count) break;
                bool on = force_safe
                    ? (rt->chan_safe_val[ch] != 0)
                    : (((rt->do_cmd_mask >> ch) & 1ULL) != 0ULL);
                if (on) {
                    slot_bits |= (1UL << b);
                    actual_do |= (1ULL << ch);
                }
            }
            P1.writeDiscrete(slot_bits, slot);
        }
        if (sr.ao_count > 0) {
            for (uint8_t a = 0; a < sr.ao_count; a++) {
                uint8_t ch = sr.first_ao_chan + a;
                if (ch >= rt->channel_count) break;
                uint16_t val = force_safe ? rt->chan_safe_val[ch] : rt->chan_ao_val[ch];
                P1.writeAnalog((uint32_t)val, slot, a + 1U);
            }
        }
    }

    rt->do_actual_mask = actual_do;
}

static void cbApplySafeOutputs(MechMiniMcuRuntime* rt) {
    if (rt->stepper_pul_chan < 4) {
        digitalWrite(kHdrPins[rt->stepper_pul_chan], LOW);
    }
    syncOutputs(rt, true);
}

static void cbSyncIo(MechMiniMcuRuntime* rt) {
    syncOutputs(rt, false);
    uint64_t di = 0ULL;

    /* 1. Base MKR Header DIs */
    for (uint8_t ch = 0; ch < 4 && ch < rt->channel_count; ch++) {
        if (rt->chans[ch].cur_mode == MM_MODE_DI) {
            if (digitalRead(kHdrPins[ch]) == HIGH) di |= (1ULL << ch);
        }
    }

    /* 2. P1000 Backplane Inputs across Slots 1..g_num_p1 */
    for (uint8_t slot = 1; slot <= g_num_p1 && slot <= 15; slot++) {
        const P1SlotRuntime& sr = g_p1_slots[slot];
        if (sr.di_count > 0) {
            uint32_t slot_in = P1.readDiscrete(slot);
            for (uint8_t b = 0; b < sr.di_count; b++) {
                uint8_t ch = sr.first_di_chan + b;
                if (ch < rt->channel_count && ((slot_in >> b) & 1UL) != 0UL) {
                    di |= (1ULL << ch);
                }
            }
        }
        if (sr.ai_count > 0) {
            for (uint8_t a = 0; a < sr.ai_count; a++) {
                uint8_t ch = sr.first_ai_chan + a;
                if (ch >= rt->channel_count) break;
                int raw = P1.readAnalog(slot, a + 1U);
                if (raw < 0) raw = 0;
                /* Normalize 16-bit/13-bit P1000 counts into uint16_t */
                rt->chan_ai_val[ch] = (raw > 65535) ? 65535U : (uint16_t)raw;
            }
        }
    }

    rt->di_mask = di;
}

static void cbOnPinConfig(MechMiniMcuRuntime* rt, const MechMiniPinConfigFixed* cfg) {
    (void)rt;
    (void)cfg;
    hwApplyHdrModes();
}

static void discoverP1000Backplane() {
    memset(g_p1_slots, 0, sizeof(g_p1_slots));

    /* Slot 0: Built-in CPU MKR GPIO Header (HDR0..HDR3: DI/DO/PWM/STEPPER) */
    const char* cpu_lbl = (g_rt.board_model == MM_BOARD_P1AM_200) ? "P1AM-200" : "P1AM-100";
    mm_mcu_add_slot(&g_rt, 0, MM_SLOT_BASE, 0, 4, 0, 0, cpu_lbl);
    char lbl[6];
    for (uint8_t i = 0; i < 4; i++) {
        snprintf(lbl, sizeof(lbl), "HDR%u", (unsigned)i);
        uint8_t caps  = MM_CAP_DI | MM_CAP_DO | MM_CAP_PWM_OUT | MM_CAP_STEPPER_PUL_DIR;
        uint8_t flags = MM_CHFLAG_PWM | MM_CHFLAG_STEP_CAP;
        mm_mcu_add_channel(&g_rt, 0, i, caps, MM_MODE_DO, flags, 0, lbl);
    }
    g_rt.stepper_count    = 1;
    g_rt.stepper_pul_chan = 0; /* HDR0 default PUL */
    g_rt.stepper_dir_chan = 1; /* HDR1 default DIR */

    /* Wait up to 800 ms for 24V P1000 Base Controller sign-on (never hang if running standalone USB!) */
    uint32_t t0 = millis();
    g_num_p1 = 0;
    while ((uint32_t)(millis() - t0) < 800UL) {
        g_num_p1 = P1.init();
        if (g_num_p1 > 0) break;
        delay(25);
    }
    if (g_num_p1 > 15) g_num_p1 = 15;

    for (uint8_t slot = 1; slot <= g_num_p1; slot++) {
        moduleProps mp = P1.readSlotProps(slot);
        uint8_t di_cnt = (uint8_t)mp.diBytes * 8U;
        uint8_t do_cnt = (uint8_t)mp.doBytes * 8U;
        uint8_t ai_cnt = ((uint8_t)mp.aiBytes >= 4U)
            ? ((uint8_t)mp.aiBytes / 4U)
            : ((uint8_t)mp.aiBytes / 2U);
        uint8_t ao_cnt = ((uint8_t)mp.aoBytes >= 4U)
            ? ((uint8_t)mp.aoBytes / 4U)
            : ((uint8_t)mp.aoBytes / 2U);

        uint8_t stype = MM_SLOT_P1000_COMBO;
        if (di_cnt > 0 && do_cnt == 0 && ai_cnt == 0 && ao_cnt == 0) stype = MM_SLOT_P1000_DI;
        else if (do_cnt > 0 && di_cnt == 0 && ai_cnt == 0 && ao_cnt == 0) stype = MM_SLOT_P1000_DO;
        else if (ai_cnt > 0 && ao_cnt == 0 && di_cnt == 0 && do_cnt == 0) stype = MM_SLOT_P1000_AI;
        else if (ao_cnt > 0 && ai_cnt == 0 && di_cnt == 0 && do_cnt == 0) stype = MM_SLOT_P1000_AO;

        const char* mname = (mp.moduleName != NULL) ? mp.moduleName : "P1-MOD";
        bool is_relay = (strstr(mname, "TR") != NULL || strstr(mname, "CDR") != NULL);

        mm_mcu_add_slot(&g_rt, slot, stype, di_cnt, do_cnt, ai_cnt, ao_cnt, mname);

        P1SlotRuntime& sr = g_p1_slots[slot];
        sr.di_count      = di_cnt;
        sr.do_count      = do_cnt;
        sr.ai_count      = ai_cnt;
        sr.ao_count      = ao_cnt;
        sr.first_di_chan = g_rt.channel_count;

        for (uint8_t i = 0; i < di_cnt && g_rt.channel_count < MECH_MINI_MAX_CHANNELS; i++) {
            snprintf(lbl, sizeof(lbl), "S%uI%u", (unsigned)slot, (unsigned)(i + 1U));
            mm_mcu_add_channel(&g_rt, slot, i, MM_CAP_DI, MM_MODE_DI, 0, 0, lbl);
        }

        sr.first_do_chan = g_rt.channel_count;
        for (uint8_t i = 0; i < do_cnt && g_rt.channel_count < MECH_MINI_MAX_CHANNELS; i++) {
            snprintf(lbl, sizeof(lbl), "S%uO%u", (unsigned)slot, (unsigned)(i + 1U));
            mm_mcu_add_channel(
                &g_rt, slot, i, MM_CAP_DO, MM_MODE_DO, is_relay ? MM_CHFLAG_RELAY : 0, 0, lbl
            );
        }

        sr.first_ai_chan = g_rt.channel_count;
        for (uint8_t i = 0; i < ai_cnt && g_rt.channel_count < MECH_MINI_MAX_CHANNELS; i++) {
            snprintf(lbl, sizeof(lbl), "S%uA%u", (unsigned)slot, (unsigned)(i + 1U));
            mm_mcu_add_channel(&g_rt, slot, i, MM_CAP_AI, MM_MODE_AI, 0, 0, lbl);
        }

        sr.first_ao_chan = g_rt.channel_count;
        for (uint8_t i = 0; i < ao_cnt && g_rt.channel_count < MECH_MINI_MAX_CHANNELS; i++) {
            snprintf(lbl, sizeof(lbl), "S%uQ%u", (unsigned)slot, (unsigned)(i + 1U));
            mm_mcu_add_channel(&g_rt, slot, i, MM_CAP_AO, MM_MODE_AO, 0, 0, lbl);
        }
    }
}

static inline IPAddress mmUnpackIp(uint32_t ipv4_be) {
    return IPAddress(
        (uint8_t)(ipv4_be & 0xFFUL),
        (uint8_t)((ipv4_be >> 8) & 0xFFUL),
        (uint8_t)((ipv4_be >> 16) & 0xFFUL),
        (uint8_t)((ipv4_be >> 24) & 0xFFUL)
    );
}

static bool isReadableLocalIp(const IPAddress& ip) {
    return (ip != IPAddress(0, 0, 0, 0)) && (ip != IPAddress(255, 255, 255, 255));
}

static void emitUdpHelloBeacon(uint16_t dst_port) {
    if (!g_eth_up || !g_udp_bound) return;
    size_t udp_hlen = mm_mcu_build_hello_frame(
        &g_rt, MM_OP_MECH_HELLO, MM_TRANSPORT_ETHERNET_UDP,
        g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
    );
    if (udp_hlen == 0) return;

    uint16_t port = (dst_port != 0U) ? dst_port : MECH_MINI_UDP_PORT;

    /* 1. Limited broadcast 255.255.255.255:12077 (zero gateway ARP dependency) */
    IPAddress lim_bcast(255, 255, 255, 255);
    g_udp.beginPacket(lim_bcast, MECH_MINI_UDP_PORT);
    g_udp.write(g_rt.scratch_tx, udp_hlen);
    g_udp.endPacket();

    /* 2. Directed subnet broadcast (e.g. 192.168.77.255:12077) */
    uint32_t sub_bcast_be = g_rt.ipv4_be | (~g_rt.subnet_mask_be);
    if (sub_bcast_be != 0UL && sub_bcast_be != 0xFFFFFFFFUL) {
        IPAddress sub_bcast = mmUnpackIp(sub_bcast_be);
        g_udp.beginPacket(sub_bcast, MECH_MINI_UDP_PORT);
        g_udp.write(g_rt.scratch_tx, udp_hlen);
        g_udp.endPacket();
    }

    /* 3. Unicast directly to Dedicated Local I/O coordinator (default 192.168.77.1:12077 or locked master_ipv4) */
    if (g_rt.master_ipv4_be != 0UL) {
        IPAddress master_ip = mmUnpackIp(g_rt.master_ipv4_be);
        g_udp.beginPacket(master_ip, port);
        g_udp.write(g_rt.scratch_tx, udp_hlen);
        g_udp.endPacket();
    }
}

static void cbOnAssignIp(MechMiniMcuRuntime* rt, const MechMiniAssignIp* assign) {
    (void)assign;
    if (!g_eth_up) return;
    IPAddress new_ip   = mmUnpackIp(rt->ipv4_be);
    IPAddress new_mask = mmUnpackIp(rt->subnet_mask_be);
    IPAddress master   = mmUnpackIp(rt->master_ipv4_be);

    Ethernet.setLocalIP(new_ip);
    Ethernet.setSubnetMask(new_mask);
    Ethernet.setGatewayIP(master);
    if (!g_udp_bound) {
        g_udp_bound = (g_udp.begin(MECH_MINI_UDP_PORT) != 0);
    }
}

static void initP1EthernetFieldbus() {
    Ethernet.init(P1AM_ETH_CS_PIN);
    IPAddress boot_ip   = mmUnpackIp(g_rt.ipv4_be);
    IPAddress boot_mask = mmUnpackIp(g_rt.subnet_mask_be);
    IPAddress boot_gw   = mmUnpackIp(g_rt.master_ipv4_be);

    /* Instant (<50 ms, zero DHCP stall) provisional Local I/O Backplane boot */
    Ethernet.begin(g_rt.mac, boot_ip, boot_gw, boot_gw, boot_mask);

    IPAddress cur = Ethernet.localIP();
    if (Ethernet.hardwareStatus() != EthernetNoHardware && isReadableLocalIp(cur)) {
        Ethernet.setRetransmissionTimeout(20);
        Ethernet.setRetransmissionCount(1);
        g_rt.ipv4_be    = mm_pack_ipv4_be(cur[0], cur[1], cur[2], cur[3]);
        g_udp_bound     = (g_udp.begin(MECH_MINI_UDP_PORT) != 0);
        g_eth_up        = g_udp_bound;
        g_prev_eth_link = Ethernet.linkStatus();
    }
}

void setup() {
    Serial.begin(115200);

    uint64_t uid = readSamdSiliconUid64();
    mm_mcu_init(&g_rt, uid, detectP1BoardModel(), 1, 3, 0x50U, millis());
    g_rt.hw.on_assign_ip       = cbOnAssignIp;
    g_rt.hw.on_pin_config      = cbOnPinConfig;
    g_rt.hw.apply_safe_outputs = cbApplySafeOutputs;
    g_rt.hw.sync_io            = cbSyncIo;
    g_rt.hw.stepper_step_pulse = cbStepperStepPulse;

    discoverP1000Backplane();
    hwApplyHdrModes();
    mm_mcu_enter_safe_off(&g_rt, 0U);

    initP1EthernetFieldbus();
    uint32_t boot_now     = millis();
    g_rt.last_hello_tx_ms = boot_now;
    g_last_link_poll_ms   = boot_now;
    g_last_usb_hello_ms   = boot_now;
    if (Ethernet.linkStatus() != LinkOFF) {
        emitUdpHelloBeacon(MECH_MINI_UDP_PORT);
    }
}

void loop() {
    uint32_t now_ms = millis();
    uint32_t now_us = micros();

    /* 1. Enforce 250 ms comm-lease watchdog */
    mm_mcu_check_lease(&g_rt, now_ms);

    /* 2. Stepper ramp + microsecond pulse accumulator */
    mm_mcu_stepper_ramp_tick(&g_rt, now_ms);
    mm_mcu_stepper_soft_pulse_tick(&g_rt, now_us);

    /* 3. Stateless W5500 UDP (:12077) RX/TX */
    if (g_eth_up && g_udp_bound) {
        int pkt_sz = g_udp.parsePacket();
        if (pkt_sz > 0) {
            IPAddress remote_ip   = g_udp.remoteIP();
            uint16_t  remote_port = g_udp.remotePort();
            int cap = (int)sizeof(g_rt.scratch_rx);
            int rd  = g_udp.read(g_rt.scratch_rx, (pkt_sz > cap) ? cap : pkt_sz);
            if (pkt_sz > cap || g_udp.available() > 0) {
                uint8_t discard[32];
                uint8_t guard = 0;
                while (g_udp.available() > 0 && guard++ < 64U) {
                    if (g_udp.read(discard, sizeof(discard)) <= 0) {
                        g_udp.stop();
                        g_udp_bound = (g_udp.begin(MECH_MINI_UDP_PORT) != 0);
                        break;
                    }
                }
            }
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
                        if (g_udp.beginPacket(master_ip, dst_port)) {
                            g_udp.write(g_rt.scratch_tx, tx_len);
                            if (g_udp.endPacket() == 0) {
                                g_udp.beginPacket(lim_bcast, MECH_MINI_UDP_PORT);
                                g_udp.write(g_rt.scratch_tx, tx_len);
                                g_udp.endPacket();
                            }
                        }

                        size_t hlen = mm_mcu_build_hello_frame(
                            &g_rt, MM_OP_MECH_HELLO, MM_TRANSPORT_ETHERNET_UDP,
                            g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
                        );
                        if (hlen > 0) {
                            g_udp.beginPacket(lim_bcast, MECH_MINI_UDP_PORT);
                            g_udp.write(g_rt.scratch_tx, hlen);
                            g_udp.endPacket();

                            g_udp.beginPacket(master_ip, dst_port);
                            g_udp.write(g_rt.scratch_tx, hlen);
                            g_udp.endPacket();
                        }
                    } else {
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
                    }
                }
            }
        }

        /* 3b. Fast W5500 PHY LinkON transition beacon (<= 50 ms of cable plug-in) */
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

    /* 4. Native USB CDC COBS RX/TX */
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

    /* 5b. Emit USB COBS MECH_HELLO every 1000 ms when board has no active comm lease */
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
