/*
 * Mech-Mini Stateless Universal Local I/O Firmware — Controllino Maxi (ATmega2560 + W5100 + USB)
 *
 * Zero-Edit Universal Image (flash identical .ino to every Controllino Maxi):
 *   - Permanent 64-bit hardware identity (write-once EEPROM UID seed at addr 0..11; zero config/IP in EEPROM)
 *   - Unique locally-administered MAC derived from uid64: 02:4D:<b3>:<b2>:<b1>:<b0> (zero DIN-rail L2 collisions)
 *   - Instant (<50 ms, zero DHCP stall) provisional boot onto 192.168.77.(180 + uid64 % 70)/24 (gw 192.168.77.1)
 *   - Dynamic Coordinator Lease (MM_PKT_ASSIGN_IP): updates W5100 IP/mask/gw in-place to staging (.100..179)
 *     or deterministic Slot IP (.11..74) and immediately unicasts MECH_HELLO + WHOAMI_ACK to master_ipv4:12077
 *   - Dual transport: Stateless Ethernet UDP (:12077) + USB Serial COBS (115200 8N1, ~HUPCL / zero DTR reset)
 *   - Full 34-terminal Controllino Maxi manifest: D0..D11 (DO/PWM/STEP), R0..R9 (Relays), A0..A9 (AI/DI), IN0..IN1 (DI)
 *   - Hardware Timer1 CTC ISR PUL/DIR stepper pulse generator + Interrupt-Mode AVR Watchdog + 250 ms comm-lease SAFE_OFF
 */

#include <Arduino.h>
#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <EEPROM.h>
#include <stdio.h>
#include <avr/wdt.h>
#include <avr/boot.h>
#include <avr/interrupt.h>

#if !defined(NUM_DIGITAL_PINS) || (NUM_DIGITAL_PINS <= 72)
  #error "Select CONTROLLINO Boards -> CONTROLLINO MAXI (CONTROLLINO_Boards:avr:controllino_maxi) so W5100 CS (PJ3/pin 70) and RTC CS (PJ2/pin 72) are mapped."
#endif

#if defined(__has_include)
  #if __has_include(<Controllino.h>)
    #include <Controllino.h>
    #define MM_HAS_CONTROLLINO_LIB 1
  #endif
#endif

#ifndef MM_HAS_CONTROLLINO_LIB
  /* Controllino Maxi terminal pin definitions (requires CONTROLLINO_Boards:avr:controllino_maxi variant) */
  #define CONTROLLINO_D0  2
  #define CONTROLLINO_D1  3
  #define CONTROLLINO_D2  4
  #define CONTROLLINO_D3  5
  #define CONTROLLINO_D4  6
  #define CONTROLLINO_D5  7
  #define CONTROLLINO_D6  8
  #define CONTROLLINO_D7  9
  #define CONTROLLINO_D8  10
  #define CONTROLLINO_D9  11
  #define CONTROLLINO_D10 12
  #define CONTROLLINO_D11 13
  #define CONTROLLINO_R0  22
  #define CONTROLLINO_R1  23
  #define CONTROLLINO_R2  24
  #define CONTROLLINO_R3  25
  #define CONTROLLINO_R4  26
  #define CONTROLLINO_R5  27
  #define CONTROLLINO_R6  28
  #define CONTROLLINO_R7  29
  #define CONTROLLINO_R8  30
  #define CONTROLLINO_R9  31
  #define CONTROLLINO_A0  54
  #define CONTROLLINO_A1  55
  #define CONTROLLINO_A2  56
  #define CONTROLLINO_A3  57
  #define CONTROLLINO_A4  58
  #define CONTROLLINO_A5  59
  #define CONTROLLINO_A6  60
  #define CONTROLLINO_A7  61
  #define CONTROLLINO_A8  62
  #define CONTROLLINO_A9  63
  #define CONTROLLINO_IN0 18
  #define CONTROLLINO_IN1 19
#endif

/*
 * Verified CONTROLLINO_Boards:avr:controllino_maxi (v3.1.3) variant pin map:
 *   - Pin 53 (PB0): ATmega2560 hardware SPI master /SS (must stay OUTPUT HIGH)
 *   - Pin 70 (PJ3): CONTROLLINO_ETHERNET_CHIP_SELECT / PIN_SPI_SS_ETHERNET_LIB (W5100 active-LOW /CS)
 *   - Pin 71 (PE6): CONTROLLINO_ETHERNET_INTERRUPT (W5100 /INT output -> MCU input)
 *   - Pin 72 (PJ2): CONTROLLINO_RTC_CHIP_SELECT (RV-2123 active-HIGH CE; must stay OUTPUT LOW)
 *   - Pin 73 (PJ7): CONTROLLINO_RTC_INTERRUPT (RV-2123 /INT output -> MCU input)
 *   - Pin 74 (PE7): CONTROLLINO_OVERLOAD (/OVL high-side thermal fault input; note PE4 is Pin 2 = CONTROLLINO_D0)
 *   - Pin 75 (PJ6): CONTROLLINO_RS485_DE  (RS485 driver enable, active-HIGH -> OUTPUT LOW)
 *   - Pin 76 (PJ5): CONTROLLINO_RS485_nRE (RS485 receiver enable, active-LOW -> OUTPUT HIGH idle)
 */
#ifndef CONTROLLINO_ETHERNET_CHIP_SELECT
  #define CONTROLLINO_ETHERNET_CHIP_SELECT 70
#endif
#ifndef CONTROLLINO_ETHERNET_INTERRUPT
  #define CONTROLLINO_ETHERNET_INTERRUPT   71
#endif
#ifndef CONTROLLINO_RTC_CHIP_SELECT
  #define CONTROLLINO_RTC_CHIP_SELECT      72
#endif
#ifndef CONTROLLINO_RTC_INTERRUPT
  #define CONTROLLINO_RTC_INTERRUPT        73
#endif
#ifndef CONTROLLINO_OVERLOAD
  #define CONTROLLINO_OVERLOAD             74
#endif
#ifndef CONTROLLINO_RS485_DE
  #define CONTROLLINO_RS485_DE             75
#endif
#ifndef CONTROLLINO_RS485_nRE
  #define CONTROLLINO_RS485_nRE            76
#endif

#include <mech_mini_mcu_core.h>

#define EEPROM_UID_MAGIC_ADDR  0
#define EEPROM_UID_VAL_ADDR    4
#define EEPROM_UID_MAGIC       0x4D4D3101UL

static const uint8_t kDOutPins[12] = {
    CONTROLLINO_D0, CONTROLLINO_D1, CONTROLLINO_D2,  CONTROLLINO_D3,
    CONTROLLINO_D4, CONTROLLINO_D5, CONTROLLINO_D6,  CONTROLLINO_D7,
    CONTROLLINO_D8, CONTROLLINO_D9, CONTROLLINO_D10, CONTROLLINO_D11
};

static const uint8_t kRelayPins[10] = {
    CONTROLLINO_R0, CONTROLLINO_R1, CONTROLLINO_R2, CONTROLLINO_R3, CONTROLLINO_R4,
    CONTROLLINO_R5, CONTROLLINO_R6, CONTROLLINO_R7, CONTROLLINO_R8, CONTROLLINO_R9
};

static const uint8_t kAnalogPins[10] = {
    CONTROLLINO_A0, CONTROLLINO_A1, CONTROLLINO_A2, CONTROLLINO_A3, CONTROLLINO_A4,
    CONTROLLINO_A5, CONTROLLINO_A6, CONTROLLINO_A7, CONTROLLINO_A8, CONTROLLINO_A9
};

static const uint8_t kIntPins[2] = {
    CONTROLLINO_IN0, CONTROLLINO_IN1
};

static uint8_t            g_chan_pin[34];
static MechMiniMcuRuntime g_rt;
static uint8_t            g_cobs_tx[MECH_MINI_MCU_MAX_COBS_FRAME];
static EthernetUDP        g_udp;
static bool               g_eth_up             = false;
static bool               g_udp_bound          = false;
static EthernetLinkStatus g_prev_eth_link      = Unknown;
static uint32_t           g_last_link_poll_ms  = 0;
static uint32_t           g_last_fast_bcast_ms = 0;
static uint32_t           g_last_eth_retry_ms  = 0;
static uint32_t           g_last_usb_hello_ms  = 0;
static uint8_t            g_adc_rr_chan        = 0;

/* Clear MCUSR.WDRF and WDTCSR in .init3 (cycle-exact 2-cycle STS) before C++ constructors execute */
void mmAvrEarlyWdtDisable(void) __attribute__((used, naked, section(".init3")));
void mmAvrEarlyWdtDisable(void) {
    MCUSR = 0;
    wdt_disable();
}

/* Fast AVR direct port state for Timer1 CTC stepper ISR */
static volatile uint8_t* g_pul_out_reg = NULL;
static uint8_t           g_pul_bit_mask = 0;
static volatile uint8_t* g_dir_out_reg = NULL;
static uint8_t           g_dir_bit_mask = 0;
static volatile uint8_t  g_pul_phase    = 0;
static volatile int8_t   g_isr_dir_sign = 1;

static uint64_t loadOrCreateAvrUid64() {
    uint32_t magic = 0;
    EEPROM.get(EEPROM_UID_MAGIC_ADDR, magic);
    if (magic == EEPROM_UID_MAGIC) {
        uint64_t stored = 0;
        EEPROM.get(EEPROM_UID_VAL_ADDR, stored);
        if (stored != 0ULL && stored != ~0ULL) {
            return stored;
        }
    }

    /* Fold ATmega2560 boot signature row + floating ADC jitter into a persistent 64-bit UID */
    uint64_t uid = 0x4354524C4D415849ULL; /* "CTRLMAXI" seed */
    for (uint8_t addr = 0x0E; addr <= 0x1D; addr++) {
        uint8_t sig = boot_signature_byte_get(addr);
        uid = (uid * 1099511628211ULL) ^ (uint64_t)sig;
    }
    for (uint8_t i = 0; i < 8; i++) {
        uint16_t noise = (uint16_t)analogRead(kAnalogPins[i % 10]) ^ (uint16_t)micros();
        uid = (uid * 1099511628211ULL) ^ (uint64_t)noise;
        delayMicroseconds(37);
    }
    if (uid == 0ULL || uid == ~0ULL) {
        uid = 0x4354524C00000001ULL;
    }

    magic = EEPROM_UID_MAGIC;
    EEPROM.put(EEPROM_UID_MAGIC_ADDR, magic);
    EEPROM.put(EEPROM_UID_VAL_ADDR, uid);
    return uid;
}

static void configureStepperTimerPins() {
    cli();
    TIMSK1 &= ~(1 << OCIE1A);
    g_pul_phase = 0;

    if (g_rt.stepper_enable_cfg &&
        g_rt.stepper_pul_chan < g_rt.channel_count &&
        g_rt.stepper_dir_chan < g_rt.channel_count) {
        uint8_t pul_pin = g_chan_pin[g_rt.stepper_pul_chan];
        uint8_t dir_pin = g_chan_pin[g_rt.stepper_dir_chan];
        pinMode(pul_pin, OUTPUT);
        pinMode(dir_pin, OUTPUT);
        digitalWrite(pul_pin, LOW);
        digitalWrite(dir_pin, LOW);

        g_pul_out_reg  = portOutputRegister(digitalPinToPort(pul_pin));
        g_pul_bit_mask = digitalPinToBitMask(pul_pin);
        g_dir_out_reg  = portOutputRegister(digitalPinToPort(dir_pin));
        g_dir_bit_mask = digitalPinToBitMask(dir_pin);

        /* Timer1 CTC mode 4, prescaler /8 -> 2 MHz tick on 16 MHz ATmega2560 */
        TCCR1A = 0;
        TCCR1B = (1 << WGM12) | (1 << CS11);
        TCNT1  = 0;
        OCR1A  = 2000;
    } else {
        g_pul_out_reg = NULL;
        g_dir_out_reg = NULL;
    }
    sei();
}

ISR(TIMER1_COMPA_vect) {
    if (!g_pul_out_reg || !g_rt.stepper_cmd_enabled) {
        if (g_pul_out_reg) *g_pul_out_reg &= (uint8_t)~g_pul_bit_mask;
        g_pul_phase = 0;
        TIMSK1 &= ~(1 << OCIE1A);
        return;
    }
    if (g_rt.stepper_actual == g_rt.stepper_target) {
        *g_pul_out_reg &= (uint8_t)~g_pul_bit_mask;
        g_pul_phase = 0;
        g_rt.stepper_vel_sps = 0;
        TIMSK1 &= ~(1 << OCIE1A);
        return;
    }

    if (g_pul_phase == 0) {
        int8_t dir = (g_rt.stepper_target > g_rt.stepper_actual) ? 1 : -1;
        g_isr_dir_sign = dir;
        if (g_dir_out_reg) {
            if (dir > 0) *g_dir_out_reg |= g_dir_bit_mask;
            else         *g_dir_out_reg &= (uint8_t)~g_dir_bit_mask;
        }
        *g_pul_out_reg |= g_pul_bit_mask;
        g_pul_phase = 1;
    } else {
        *g_pul_out_reg &= (uint8_t)~g_pul_bit_mask;
        g_pul_phase = 0;
        g_rt.stepper_actual += g_isr_dir_sign;
        if (g_rt.stepper_actual == g_rt.stepper_target) {
            g_rt.stepper_vel_sps = 0;
            TIMSK1 &= ~(1 << OCIE1A);
        }
    }
}

static void updateTimer1RateFromVelocity() {
    if (!g_rt.stepper_enable_cfg || !g_pul_out_reg) return;
    int32_t v = g_rt.stepper_vel_sps;
    if (!g_rt.stepper_cmd_enabled || v == 0 || g_rt.stepper_actual == g_rt.stepper_target) {
        cli();
        TIMSK1 &= ~(1 << OCIE1A);
        if (g_pul_out_reg) *g_pul_out_reg &= (uint8_t)~g_pul_bit_mask;
        g_pul_phase = 0;
        sei();
        return;
    }
    uint32_t abs_hz = (uint32_t)(v > 0 ? v : -v);
    if (abs_hz < 20U)    abs_hz = 20U;
    if (abs_hz > 25000U) abs_hz = 25000U;
    /* Two ISR half-cycles per step pulse @ 2,000,000 Hz timer clock -> OCR1A = (1,000,000 / abs_hz) - 1 */
    uint32_t ocr = (1000000UL / abs_hz);
    if (ocr < 39UL)    ocr = 39UL;
    if (ocr > 65534UL) ocr = 65534UL;

    cli();
    OCR1A = (uint16_t)ocr;
    if (TCNT1 >= OCR1A) TCNT1 = 0;
    TIMSK1 |= (1 << OCIE1A);
    sei();
}

static void hwApplyPinModes() {
    for (uint8_t ch = 0; ch < g_rt.channel_count; ch++) {
        uint8_t pin  = g_chan_pin[ch];
        uint8_t mode = g_rt.chans[ch].cur_mode;
        if (mode == MM_MODE_DO || mode == MM_MODE_PWM_OUT || mode == MM_MODE_STEPPER_PUL_DIR) {
            digitalWrite(pin, LOW);
            pinMode(pin, OUTPUT);
        } else {
            pinMode(pin, INPUT);
        }
    }
    configureStepperTimerPins();
}

static void hwApplyOutputsFromRuntime(MechMiniMcuRuntime* rt, bool force_safe) {
    uint64_t actual_do = 0ULL;
    for (uint8_t ch = 0; ch < rt->channel_count; ch++) {
        if (rt->stepper_enable_cfg && (ch == rt->stepper_pul_chan || ch == rt->stepper_dir_chan)) {
            continue;
        }
        uint8_t pin  = g_chan_pin[ch];
        uint8_t mode = rt->chans[ch].cur_mode;
        if (mode == MM_MODE_DO) {
            bool on = force_safe
                ? (rt->chan_safe_val[ch] != 0)
                : (((rt->do_cmd_mask >> ch) & 1ULL) != 0ULL);
            digitalWrite(pin, on ? HIGH : LOW);
            if (on) actual_do |= (1ULL << ch);
        } else if (mode == MM_MODE_PWM_OUT) {
            uint16_t permille = force_safe ? rt->chan_safe_val[ch] : rt->chan_ao_val[ch];
            if (permille > 1000U) permille = 1000U;
            uint8_t pwm8 = (uint8_t)(((uint32_t)permille * 255UL) / 1000UL);
            analogWrite(pin, pwm8);
        }
    }
    rt->do_actual_mask = actual_do;
}

static void cbApplySafeOutputs(MechMiniMcuRuntime* rt) {
    cli();
    TIMSK1 &= ~(1 << OCIE1A);
    if (g_pul_out_reg) *g_pul_out_reg &= (uint8_t)~g_pul_bit_mask;
    g_pul_phase = 0;
    sei();
    hwApplyOutputsFromRuntime(rt, true);
}

static void sampleAllAnalogChannelsNow() {
    for (uint8_t ch = 0; ch < g_rt.channel_count; ch++) {
        if (g_rt.chans[ch].cur_mode == MM_MODE_AI) {
            uint16_t raw10 = (uint16_t)analogRead(g_chan_pin[ch]);
            g_rt.chan_ai_val[ch] = (uint16_t)((raw10 << 2) | (raw10 >> 8));
        }
    }
}

static void sampleNextAnalogChannel() {
    if (g_rt.channel_count == 0) return;
    for (uint8_t step = 0; step < g_rt.channel_count; step++) {
        uint8_t ch = g_adc_rr_chan++;
        if (g_adc_rr_chan >= g_rt.channel_count) g_adc_rr_chan = 0;
        if (g_rt.chans[ch].cur_mode == MM_MODE_AI) {
            uint16_t raw10 = (uint16_t)analogRead(g_chan_pin[ch]);
            g_rt.chan_ai_val[ch] = (uint16_t)((raw10 << 2) | (raw10 >> 8));
            return;
        }
    }
}

static void cbSyncIo(MechMiniMcuRuntime* rt) {
    hwApplyOutputsFromRuntime(rt, false);
    uint64_t di = 0ULL;
    for (uint8_t ch = 0; ch < rt->channel_count; ch++) {
        uint8_t pin  = g_chan_pin[ch];
        uint8_t mode = rt->chans[ch].cur_mode;
        if (mode == MM_MODE_DI) {
            if (digitalRead(pin) == HIGH) di |= (1ULL << ch);
        }
    }
    rt->di_mask = di;
}

static void cbOnPinConfig(MechMiniMcuRuntime* rt, const MechMiniPinConfigFixed* cfg) {
    (void)rt;
    (void)cfg;
    hwApplyPinModes();
    sampleAllAnalogChannelsNow();
}

static void buildControllinoManifest() {
    mm_mcu_add_slot(&g_rt, 0, MM_SLOT_BASE, 12, 22, 10, 0, "CTRL-MAXI");
    char lbl[6];

    /* Channels 0..11: D0..D11 (DO + PWM_OUT + STEPPER_PUL_DIR on D0..D3) */
    for (uint8_t i = 0; i < 12; i++) {
        snprintf(lbl, sizeof(lbl), "D%u", (unsigned)i);
        uint8_t caps  = MM_CAP_DO | MM_CAP_PWM_OUT | ((i < 4) ? MM_CAP_STEPPER_PUL_DIR : 0U);
        uint8_t flags = MM_CHFLAG_PWM | ((i < 4) ? MM_CHFLAG_STEP_CAP : 0U);
        int ch = mm_mcu_add_channel(&g_rt, 0, i, caps, MM_MODE_DO, flags, 0, lbl);
        if (ch >= 0) g_chan_pin[ch] = kDOutPins[i];
    }

    /* Channels 12..21: R0..R9 (Relays) */
    for (uint8_t i = 0; i < 10; i++) {
        snprintf(lbl, sizeof(lbl), "R%u", (unsigned)i);
        int ch = mm_mcu_add_channel(&g_rt, 0, 12U + i, MM_CAP_DO, MM_MODE_DO, MM_CHFLAG_RELAY, 0, lbl);
        if (ch >= 0) g_chan_pin[ch] = kRelayPins[i];
    }

    /* Channels 22..31: A0..A9 (Configurable AI / DI) */
    for (uint8_t i = 0; i < 10; i++) {
        snprintf(lbl, sizeof(lbl), "A%u", (unsigned)i);
        int ch = mm_mcu_add_channel(&g_rt, 0, 22U + i, MM_CAP_AI | MM_CAP_DI, MM_MODE_AI, 0, 0, lbl);
        if (ch >= 0) g_chan_pin[ch] = kAnalogPins[i];
    }

    /* Channels 32..33: IN0..IN1 (Dedicated interrupt-capable DI) */
    for (uint8_t i = 0; i < 2; i++) {
        snprintf(lbl, sizeof(lbl), "IN%u", (unsigned)i);
        int ch = mm_mcu_add_channel(&g_rt, 0, 32U + i, MM_CAP_DI, MM_MODE_DI, 0, 0, lbl);
        if (ch >= 0) g_chan_pin[ch] = kIntPins[i];
    }

    g_rt.stepper_count    = 1;
    g_rt.stepper_pul_chan = 0; /* Default PUL = D0 when enabled */
    g_rt.stepper_dir_chan = 1; /* Default DIR = D1 when enabled */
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

static void emitUdpHelloBeacon(uint16_t dst_port, bool include_unicast) {
    if (!g_eth_up || !g_udp_bound) return;
    size_t udp_hlen = mm_mcu_build_hello_frame(
        &g_rt, MM_OP_MECH_HELLO, MM_TRANSPORT_ETHERNET_UDP,
        g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
    );
    if (udp_hlen == 0) return;

    uint16_t port = (dst_port != 0U) ? dst_port : MECH_MINI_UDP_PORT;

    /* 1. Limited broadcast 255.255.255.255:12077 (zero gateway/ARP dependency, instant L2 broadcast) */
    wdt_reset();
    IPAddress lim_bcast(255, 255, 255, 255);
    g_udp.beginPacket(lim_bcast, MECH_MINI_UDP_PORT);
    g_udp.write(g_rt.scratch_tx, udp_hlen);
    g_udp.endPacket();
    wdt_reset();

    /* 2. Directed subnet broadcast (e.g. 192.168.77.255:12077, zero ARP) */
    uint32_t sub_bcast_be = g_rt.ipv4_be | (~g_rt.subnet_mask_be);
    if (sub_bcast_be != 0UL && sub_bcast_be != 0xFFFFFFFFUL) {
        IPAddress sub_bcast = mmUnpackIp(sub_bcast_be);
        g_udp.beginPacket(sub_bcast, MECH_MINI_UDP_PORT);
        g_udp.write(g_rt.scratch_tx, udp_hlen);
        g_udp.endPacket();
        wdt_reset();
    }

    /* 3. Unicast directly to Dedicated Local I/O coordinator (default 192.168.77.1:12077 or locked master_ipv4) */
    if (include_unicast && g_rt.master_ipv4_be != 0UL) {
        IPAddress master_ip = mmUnpackIp(g_rt.master_ipv4_be);
        g_udp.beginPacket(master_ip, port);
        g_udp.write(g_rt.scratch_tx, udp_hlen);
        g_udp.endPacket();
        wdt_reset();
    }
}

static void cbOnAssignIp(MechMiniMcuRuntime* rt, const MechMiniAssignIp* assign) {
    (void)assign;
    if (!g_eth_up) return;
    IPAddress new_ip   = mmUnpackIp(rt->ipv4_be);
    IPAddress new_mask = mmUnpackIp(rt->subnet_mask_be);
    IPAddress master   = mmUnpackIp(rt->master_ipv4_be);

    /* Update Wiznet SIPR / SUBR / GAR in-place without closing socket 0 or dropping queued UDP :12077 frames */
    Ethernet.setLocalIP(new_ip);
    Ethernet.setSubnetMask(new_mask);
    Ethernet.setGatewayIP(master);
    if (!g_udp_bound) {
        g_udp_bound = (g_udp.begin(MECH_MINI_UDP_PORT) != 0);
    }
}

static void prepareControllinoSpiBusPins() {
    /* Force ATmega2560 hardware SPI master /SS (PB0 / pin 53) OUTPUT HIGH so SPI never enters slave mode */
    pinMode(53, OUTPUT);
    digitalWrite(53, HIGH);

    /* Deselect RV-2123 RTC (PJ2 active-HIGH -> LOW) and Wiznet W5100 (PJ3 active-LOW -> HIGH) */
    pinMode(CONTROLLINO_RTC_CHIP_SELECT, OUTPUT);
    digitalWrite(CONTROLLINO_RTC_CHIP_SELECT, LOW);
    pinMode(CONTROLLINO_ETHERNET_CHIP_SELECT, OUTPUT);
    digitalWrite(CONTROLLINO_ETHERNET_CHIP_SELECT, HIGH);

    /* Idle RS485 transceiver (DE LOW, /RE HIGH) and configure status inputs */
    pinMode(CONTROLLINO_RS485_DE, OUTPUT);
    digitalWrite(CONTROLLINO_RS485_DE, LOW);
    pinMode(CONTROLLINO_RS485_nRE, OUTPUT);
    digitalWrite(CONTROLLINO_RS485_nRE, HIGH);

    pinMode(CONTROLLINO_ETHERNET_INTERRUPT, INPUT_PULLUP);
    pinMode(CONTROLLINO_RTC_INTERRUPT, INPUT_PULLUP);
    pinMode(CONTROLLINO_OVERLOAD, INPUT);
}

/*
 * Stock vendor Controllino Maxi + Arduino Ethernet 2.0.x initialization:
 *   1. Controllino_RTC_init() + Controllino_RS485Init() initialize shared SPI bus & deselect RV-2123 (PJ2 LOW)
 *   2. Ethernet.init(CONTROLLINO_ETHERNET_CHIP_SELECT) binds W5100 /CS (PJ3 / pin 70)
 *   3. Ethernet.begin(mac, ip, dns, gw, mask) configures W5100 and verifies hardwareStatus() + localIP()
 */
static bool tryInitStockEthernet() {
    prepareControllinoSpiBusPins();
#ifdef MM_HAS_CONTROLLINO_LIB
    (void)Controllino_RTC_init();
    (void)Controllino_RS485Init();
#else
    SPI.begin();
#endif

    IPAddress boot_ip   = mmUnpackIp(g_rt.ipv4_be);
    IPAddress boot_mask = mmUnpackIp(g_rt.subnet_mask_be);
    IPAddress boot_gw   = mmUnpackIp(g_rt.master_ipv4_be);

    Ethernet.init(CONTROLLINO_ETHERNET_CHIP_SELECT);
    Ethernet.begin(g_rt.mac, boot_ip, boot_gw, boot_gw, boot_mask);

    IPAddress cur = Ethernet.localIP();
    if (Ethernet.hardwareStatus() != EthernetNoHardware && isReadableLocalIp(cur)) {
        /* 20 ms x 2 tries (~40 ms max cold ARP wait) keeps loop() well inside 250 ms lease & 2 s WDT */
        Ethernet.setRetransmissionTimeout(20);
        Ethernet.setRetransmissionCount(1);
        g_rt.ipv4_be = mm_pack_ipv4_be(cur[0], cur[1], cur[2], cur[3]);
        if (g_udp_bound) {
            g_udp.stop();
        }
        g_udp_bound     = (g_udp.begin(MECH_MINI_UDP_PORT) != 0);
        g_eth_up        = g_udp_bound;
        g_prev_eth_link = Ethernet.linkStatus();
        return g_eth_up;
    }
    return false;
}

static void initEthernetFieldbus() {
    if (tryInitStockEthernet()) {
        return;
    }
    /* Retry once after 250 ms in case cold 12V/24V power-on supervisor is still releasing W5100 /RESET */
    delay(250);
    (void)tryInitStockEthernet();
}

/*
 * ATmega2560 Interrupt-Mode Hardware Watchdog (WDIE=1, WDE=0, 2.0 s prescaler):
 * Avoids latching MCUSR.WDRF so Controllino Maxi's factory STK500v2 bootloader can NEVER
 * get trapped in the 16 ms WDRF reset loop, while guaranteeing hardware safe-off + clean
 * restart if loop() ever stalls. (250 ms comm-lease safe-off runs deterministically in loop().)
 */
static void enableSafeAvrWatchdog() {
    uint8_t unlock_val = (uint8_t)((1U << WDCE) | (1U << WDE));
    uint8_t cfg_val    = (uint8_t)((1U << WDIE) | (1U << WDP2) | (1U << WDP1) | (1U << WDP0));
    cli();
    MCUSR = 0;
    __asm__ __volatile__ (
        "wdr\n\t"
        "sts %0, %1\n\t"
        "sts %0, %2\n\t"
        :
        : "M" (_SFR_MEM_ADDR(WDTCSR)), "r" (unlock_val), "r" (cfg_val)
        : "memory"
    );
    sei();
}

ISR(WDT_vect) {
    TIMSK1 &= ~(1 << OCIE1A);
    if (g_pul_out_reg) *g_pul_out_reg &= (uint8_t)~g_pul_bit_mask;
    g_pul_phase = 0;
    hwApplyOutputsFromRuntime(&g_rt, true);
    prepareControllinoSpiBusPins();
    MCUSR = 0;
    wdt_disable();
    __asm__ __volatile__ ("jmp 0");
}

static void drainTrailingUdpBytes() {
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

void setup() {
    MCUSR = 0;
    wdt_disable();
    /* Lock SPI /SS, W5100 /CS (PJ3), RTC CE (PJ2), and RS485 DE/nRE immediately at reset */
    prepareControllinoSpiBusPins();
    Serial.begin(115200);

    uint64_t uid = loadOrCreateAvrUid64();
    mm_mcu_init(&g_rt, uid, MM_BOARD_CONTROLLINO_MAXI, 1, 3, 0x4DU, millis());
    g_rt.hw.on_assign_ip       = cbOnAssignIp;
    g_rt.hw.on_pin_config      = cbOnPinConfig;
    g_rt.hw.apply_safe_outputs = cbApplySafeOutputs;
    g_rt.hw.sync_io            = cbSyncIo;

    buildControllinoManifest();
    hwApplyPinModes();
    sampleAllAnalogChannelsNow();
    mm_mcu_enter_safe_off(&g_rt, 0U);

    initEthernetFieldbus();
    uint32_t boot_now        = millis();
    g_rt.last_hello_tx_ms    = boot_now;
    g_last_link_poll_ms      = boot_now;
    g_last_fast_bcast_ms     = boot_now;
    g_last_eth_retry_ms      = boot_now;
    g_last_usb_hello_ms      = boot_now;

    enableSafeAvrWatchdog();
    emitUdpHelloBeacon(MECH_MINI_UDP_PORT, true);
}

void loop() {
    wdt_reset();
    uint32_t now_ms = millis();

    /* 1. Enforce 250 ms comm-lease watchdog */
    mm_mcu_check_lease(&g_rt, now_ms);

    /* 1b. Non-blocking round-robin ADC refresh (keeps IO_EXCHANGE latency < 1.5 ms) */
    sampleNextAnalogChannel();

    /* 2. Update linear stepper velocity ramp + Timer1 pulse generator */
    mm_mcu_stepper_ramp_tick(&g_rt, now_ms);
    updateTimer1RateFromVelocity();

    /* 2b. Unleased delayed-12V/24V stock Ethernet retry (never runs while an active comm lease is held) */
    if (!g_eth_up && !(g_rt.status_flags & MM_STATUS_LEASED) &&
        (uint32_t)(now_ms - g_last_eth_retry_ms) >= 3000UL) {
        wdt_reset();
        bool ok = tryInitStockEthernet();
        wdt_reset();
        now_ms              = millis();
        g_last_eth_retry_ms = now_ms;
        if (ok) {
            g_rt.last_hello_tx_ms = now_ms;
            g_last_fast_bcast_ms  = now_ms;
            emitUdpHelloBeacon(MECH_MINI_UDP_PORT, true);
        }
    }

    /* 3. Process stateless UDP (:12077) frames using off-stack scratch buffers */
    if (g_eth_up && g_udp_bound) {
        int pkt_sz = g_udp.parsePacket();
        if (pkt_sz > 0) {
            IPAddress remote_ip   = g_udp.remoteIP();
            uint16_t  remote_port = g_udp.remotePort();
            int cap = (int)sizeof(g_rt.scratch_rx);
            int rd  = g_udp.read(g_rt.scratch_rx, (pkt_sz > cap) ? cap : pkt_sz);
            if (pkt_sz > cap || g_udp.available() > 0) {
                drainTrailingUdpBytes();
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
                        /* Unicast WHOAMI_ACK + MECH_HELLO to master_ipv4 AND limited broadcast for instant lock */
                        wdt_reset();
                        if (g_udp.beginPacket(master_ip, dst_port)) {
                            g_udp.write(g_rt.scratch_tx, tx_len);
                            if (g_udp.endPacket() == 0) {
                                g_udp.beginPacket(lim_bcast, MECH_MINI_UDP_PORT);
                                g_udp.write(g_rt.scratch_tx, tx_len);
                                g_udp.endPacket();
                            }
                        }
                        wdt_reset();

                        size_t hlen = mm_mcu_build_hello_frame(
                            &g_rt, MM_OP_MECH_HELLO, MM_TRANSPORT_ETHERNET_UDP,
                            g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
                        );
                        if (hlen > 0) {
                            g_udp.beginPacket(lim_bcast, MECH_MINI_UDP_PORT);
                            g_udp.write(g_rt.scratch_tx, hlen);
                            g_udp.endPacket();
                            wdt_reset();

                            g_udp.beginPacket(master_ip, dst_port);
                            g_udp.write(g_rt.scratch_tx, hlen);
                            g_udp.endPacket();
                            wdt_reset();
                        }
                    } else {
                        wdt_reset();
                        int ok = 0;
                        if (g_udp.beginPacket(remote_ip, remote_port)) {
                            g_udp.write(g_rt.scratch_tx, tx_len);
                            ok = g_udp.endPacket();
                        }
                        /* Off-subnet discovery fallback (e.g. secondary 192.168.78.1/24 port before ASSIGN_IP) */
                        if (ok == 0 && g_rt.last_rx_opcode == MM_OP_WHOAMI_REQ) {
                            wdt_reset();
                            IPAddress lim_bcast(255, 255, 255, 255);
                            g_udp.beginPacket(lim_bcast, (remote_port != 0U) ? remote_port : MECH_MINI_UDP_PORT);
                            g_udp.write(g_rt.scratch_tx, tx_len);
                            g_udp.endPacket();
                        }
                        wdt_reset();
                    }
                }
            }
        }

        /* 3b. Fast PHY link-up beacon (< 250 ms of RJ45 plug-in on W5200/W5500 LinkON & W5100 Unknown) */
        if ((uint32_t)(now_ms - g_last_link_poll_ms) >= 50UL) {
            g_last_link_poll_ms = now_ms;
            EthernetLinkStatus ls = Ethernet.linkStatus();
            if (ls == LinkOFF) {
                if (g_prev_eth_link == LinkON) {
                    g_rt.eth_leased    = 0U;
                    g_rt.master_locked = 0U;
                }
                g_prev_eth_link = ls;
            } else if (ls == LinkON) {
                if (g_prev_eth_link != LinkON) {
                    g_prev_eth_link       = ls;
                    g_rt.last_hello_tx_ms = now_ms;
                    g_last_fast_bcast_ms  = now_ms;
                    emitUdpHelloBeacon(MECH_MINI_UDP_PORT, true);
                }
            } else if (!g_rt.eth_leased && (uint32_t)(now_ms - g_last_fast_bcast_ms) >= 200UL) {
                /* W5100 reports Unknown over SPI: zero-ARP 255.255.255.255 beacon every 200 ms while unleased */
                g_last_fast_bcast_ms = now_ms;
                emitUdpHelloBeacon(MECH_MINI_UDP_PORT, false);
            }
        }
    }

    /* 4. Process USB Serial COBS stream */
    uint8_t usb_budget = 64;
    while (Serial.available() > 0 && usb_budget-- > 0) {
        uint8_t b = (uint8_t)Serial.read();
        size_t cobs_len = mm_mcu_usb_feed_byte(&g_rt, b, now_ms, g_cobs_tx, sizeof(g_cobs_tx));
        if (cobs_len > 0) {
            Serial.write(g_cobs_tx, cobs_len);
        }
    }

    /* 5a. Emit Ethernet UDP MECH_HELLO every 1000 ms whenever Ethernet is unleased (even if USB is leased!) */
    if (g_eth_up && !g_rt.eth_leased &&
        (uint32_t)(now_ms - g_rt.last_hello_tx_ms) >= MECH_MINI_HELLO_INTERVAL_MS) {
        g_rt.last_hello_tx_ms = now_ms;
        g_last_fast_bcast_ms  = now_ms;
        if (Ethernet.linkStatus() != LinkOFF) {
            emitUdpHelloBeacon(MECH_MINI_UDP_PORT, true);
        }
    }

    /* 5b. Emit USB COBS MECH_HELLO every 1000 ms only when board has no active comm lease */
    if (!(g_rt.status_flags & MM_STATUS_LEASED) &&
        (uint32_t)(now_ms - g_last_usb_hello_ms) >= MECH_MINI_HELLO_INTERVAL_MS) {
        g_last_usb_hello_ms = now_ms;

        size_t usb_hlen = mm_mcu_build_hello_frame(
            &g_rt, MM_OP_MECH_HELLO, MM_TRANSPORT_USB_COBS,
            g_rt.scratch_tx, sizeof(g_rt.scratch_tx)
        );
        if (usb_hlen > 0) {
            size_t cobs_len = mm_cobs_encode_with_delim(
                g_rt.scratch_tx, usb_hlen, g_cobs_tx, sizeof(g_cobs_tx)
            );
            if (cobs_len > 0 && Serial.availableForWrite() >= 32) {
                Serial.write(g_cobs_tx, cobs_len);
            }
        }
    }
}
