#ifndef MECH_MINI_PROTO_H
#define MECH_MINI_PROTO_H

/*
 * Mech-Mini Shared Binary Wire Contract v1
 * Shared single-source-of-truth protocol between:
 *   - MCU Firmware (Mech-Mini-Firmware/libraries/MechMiniCore/src/)
 *   - Mech-Studio Native HAL (Mech-Studio/dlang/source/hal/hal_mech_mini.d)
 *
 * Transports:
 *   1. Ethernet UDP (:12077) — Raw binary datagram: [Header(16B) | Payload(0..540B) | CRC16-CCITT(2B)]
 *   2. USB CDC / Serial (115200 / 921600 8N1, dtr_reset_on_open=0) — COBS-encoded frame + 0x00 delimiter
 *
 * All multi-byte fields are little-endian and naturally aligned so ARM Cortex-M0+ (SAMD21 P1AM-100),
 * Cortex-M4F (SAMD51 P1AM-200), Cortex-M7 (STM32H747 Opta), AVR (ATmega2560 Controllino Maxi),
 * and x86_64/ARM64 Linux hosts exchange frames with zero heap allocations and zero unaligned traps.
 */

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MECH_MINI_MAGIC               0x4D4DU   /* "MM" little-endian */
#define MECH_MINI_PROTO_VER           1U
#define MECH_MINI_UDP_PORT            12077U
#define MECH_MINI_DEFAULT_LEASE_MS    250U
#define MECH_MINI_MIN_LEASE_MS        50U
#define MECH_MINI_MAX_LEASE_MS        5000U
#define MECH_MINI_HELLO_INTERVAL_MS   1000UL
#define MECH_MINI_MAX_SLOTS           15U
#define MECH_MINI_MAX_CHANNELS        64U
#define MECH_MINI_MAX_RAW_FRAME       600U
#define MECH_MINI_MAX_COBS_FRAME      640U

/* Wire Opcodes */
enum MechMiniOpcode {
    MM_OP_MECH_HELLO      = 0x01, /* MCU -> Host periodic un-leased broadcast beacon (1000 ms) */
    MM_OP_WHOAMI_REQ      = 0x02, /* Host -> MCU unicast/broadcast discovery request */
    MM_OP_WHOAMI_ACK      = 0x03, /* MCU -> Host manifest reply (same payload layout as MECH_HELLO) */
    MM_OP_PIN_CONFIG      = 0x04, /* Host -> MCU live per-channel mode, safe state, & comm_lease_ms */
    MM_OP_PIN_CONFIG_ACK  = 0x05, /* MCU -> Host confirmation with config_crc16 */
    MM_OP_IO_EXCHANGE     = 0x06, /* Host -> MCU cyclic outputs + stepper setpoint */
    MM_OP_IO_EXCHANGE_ACK = 0x07, /* MCU -> Host cyclic inputs + stepper actuals + status flags */
    MM_OP_SAFE_OFF        = 0x08, /* Host -> MCU explicit immediate drop to configured safe states */
    MM_OP_SAFE_OFF_ACK    = 0x09, /* MCU -> Host safe-state drop confirmation */
    MM_OP_ASSIGN_IP       = 0x0A  /* Host -> MCU dynamic coordinator IPv4 lease (staging or slot IP) */
};

#define MM_PKT_ASSIGN_IP MM_OP_ASSIGN_IP

/* Board Models */
enum MechMiniBoardModel {
    MM_BOARD_UNKNOWN          = 0,
    MM_BOARD_CONTROLLINO_MAXI = 1,
    MM_BOARD_P1AM_100         = 2,
    MM_BOARD_P1AM_200         = 3,
    MM_BOARD_ARDUINO_OPTA     = 4
};

/* Transport Identifiers */
enum MechMiniTransport {
    MM_TRANSPORT_ETHERNET_UDP = 1,
    MM_TRANSPORT_USB_COBS     = 2
};

/* Per-Channel Operational Modes */
enum MechMiniChanMode {
    MM_MODE_DISABLED        = 0,
    MM_MODE_DI              = 1,
    MM_MODE_DO              = 2,
    MM_MODE_AI              = 3,
    MM_MODE_AO              = 4,
    MM_MODE_PWM_OUT         = 5,
    MM_MODE_STEPPER_PUL_DIR = 6
};

/* Capability Bitmask (1 << mode) */
#define MM_CAP_DI              (1U << MM_MODE_DI)
#define MM_CAP_DO              (1U << MM_MODE_DO)
#define MM_CAP_AI              (1U << MM_MODE_AI)
#define MM_CAP_AO              (1U << MM_MODE_AO)
#define MM_CAP_PWM_OUT         (1U << MM_MODE_PWM_OUT)
#define MM_CAP_STEPPER_PUL_DIR (1U << MM_MODE_STEPPER_PUL_DIR)

/* Channel Descriptor Flags */
#define MM_CHFLAG_RELAY        0x01U
#define MM_CHFLAG_ANALOG_0_10V 0x02U
#define MM_CHFLAG_PWM          0x04U
#define MM_CHFLAG_STEP_CAP     0x08U

/* Runtime Status Flags (reported in HELLO/WHOAMI_ACK and IO_EXCHANGE_ACK) */
#define MM_STATUS_LEASED           0x01U
#define MM_STATUS_SAFE_OFF_ACTIVE  0x02U
#define MM_STATUS_STEPPER_ENABLED  0x04U
#define MM_STATUS_STEPPER_IN_POS   0x08U
#define MM_STATUS_CONFIGURED       0x10U
#define MM_STATUS_WATCHDOG_TRIPPED 0x20U

/* Stepper Command Flags (sent in IO_EXCHANGE) */
#define MM_STEP_CMD_ENABLE     0x01U
#define MM_STEP_CMD_ZERO_HOME  0x02U
#define MM_STEP_CMD_HALT       0x04U

/* Expansion Slot Types */
enum MechMiniSlotType {
    MM_SLOT_BASE         = 1,
    MM_SLOT_P1000_DI     = 2,
    MM_SLOT_P1000_DO     = 3,
    MM_SLOT_P1000_AI     = 4,
    MM_SLOT_P1000_AO     = 5,
    MM_SLOT_P1000_COMBO  = 6,
    MM_SLOT_OPTA_D1608E  = 7,
    MM_SLOT_OPTA_D1608S  = 8,
    MM_SLOT_OPTA_A0602   = 9
};

#pragma pack(push, 1)

/* 16-byte Common Frame Header (uid64 is naturally 8-byte aligned at offset 8) */
typedef struct MechMiniHeader {
    uint16_t magic;       /* 0x4D4D ("MM") */
    uint8_t  proto_ver;   /* 1 */
    uint8_t  opcode;      /* MechMiniOpcode */
    uint16_t seq;         /* Wrapping sequence number */
    uint16_t payload_len; /* Payload byte length (excludes 16B header and 2B trailing CRC16) */
    uint64_t uid64;       /* Hardware Silicon UID or deterministic EEPROM UID (0 = wildcard req) */
} MechMiniHeader;

/* 24-byte Fixed Prefix of MECH_HELLO / WHOAMI_ACK Payload */
typedef struct MechMiniHelloFixed {
    uint8_t  board_model;   /* MechMiniBoardModel */
    uint8_t  transport;     /* MechMiniTransport */
    uint8_t  fw_major;      /* Firmware major */
    uint8_t  fw_minor;      /* Firmware minor */
    uint8_t  status_flags;  /* MM_STATUS_* */
    uint8_t  slot_count;    /* Number of MechMiniSlotDesc records following */
    uint8_t  channel_count; /* Number of MechMiniChanDesc records following slots */
    uint8_t  stepper_count; /* Number of built-in stepper motion axes (0..1) */
    uint16_t comm_lease_ms; /* Active comm lease timeout in ms (250 default) */
    uint16_t config_crc16;  /* CRC16 of active PIN_CONFIG (0 if unconfigured) */
    uint32_t ipv4_be;       /* Active IPv4 in network byte order (0 on USB) */
    uint8_t  mac[6];        /* Ethernet MAC address */
    uint16_t reserved;      /* 0 */
} MechMiniHelloFixed;

/* 16-byte Slot Manifest Entry */
typedef struct MechMiniSlotDesc {
    uint8_t slot_index;     /* 0 = Base unit, 1..15 = Expansion slot */
    uint8_t slot_type;      /* MechMiniSlotType */
    uint8_t di_count;
    uint8_t do_count;
    uint8_t ai_count;
    uint8_t ao_count;
    char    model_name[10]; /* Null-padded ASCII (e.g., "P1-08TRS", "D1608E") */
} MechMiniSlotDesc;

/* 12-byte Terminal / Channel Manifest Entry */
typedef struct MechMiniChanDesc {
    uint8_t chan_index;     /* 0..63 logical channel index on this unit */
    uint8_t slot_index;     /* 0 = Base terminal, 1..15 = Expansion slot */
    uint8_t sub_index;      /* 0-based channel index within slot/group */
    uint8_t cap_mask;       /* Bitmask of supported MM_CAP_* modes */
    uint8_t cur_mode;       /* Active MechMiniChanMode */
    uint8_t flags;          /* MM_CHFLAG_* */
    char    term_label[6];  /* Null-padded ASCII terminal name (e.g., "R0", "S1_DI1") */
} MechMiniChanDesc;

/* 16-byte Fixed Prefix of PIN_CONFIG Payload */
typedef struct MechMiniPinConfigFixed {
    uint16_t comm_lease_ms;     /* Watchdog lease timeout (ms), default 250 */
    uint8_t  channel_count;     /* Number of MechMiniPinCfgItem entries following */
    uint8_t  stepper_enable;    /* 1 = enable PUL/DIR axis generator */
    uint8_t  stepper_pul_chan;  /* Channel index assigned to PUL */
    uint8_t  stepper_dir_chan;  /* Channel index assigned to DIR */
    uint8_t  static_ip_enable;  /* 1 = store static IPv4 in EEPROM/flash */
    uint8_t  reserved0;
    uint32_t static_ipv4_be;    /* Optional static IPv4 */
    uint32_t static_mask_be;    /* Optional subnet mask */
} MechMiniPinConfigFixed;

/* 4-byte Per-Channel Config Entry in PIN_CONFIG */
typedef struct MechMiniPinCfgItem {
    uint8_t  chan_index; /* 0..63 */
    uint8_t  mode;       /* MechMiniChanMode */
    uint16_t safe_val;   /* Safe state: 0/1 for DO, 0..4095 for AO, 0..255/1000 for PWM */
} MechMiniPinCfgItem;

/* 8-byte PIN_CONFIG_ACK Payload */
typedef struct MechMiniPinConfigAck {
    uint16_t config_crc16;
    uint16_t comm_lease_ms;
    uint8_t  applied_channels;
    uint8_t  status_flags;
    uint16_t reserved;
} MechMiniPinConfigAck;

/* 28-byte Fixed Prefix of IO_EXCHANGE (Host -> MCU) */
typedef struct MechMiniIoReqFixed {
    uint64_t do_mask;            /* Bitmask for channels 0..63 in DO mode */
    int32_t  stepper_target;     /* Signed 32-bit target step position */
    uint32_t stepper_max_hz;     /* Max step frequency (Hz), e.g., 10000 */
    uint32_t stepper_accel_sps2; /* Linear ramp acceleration (steps/s^2) */
    uint16_t comm_lease_ms;      /* Lease refresh (0 = keep configured lease) */
    uint8_t  stepper_cmd_flags;  /* MM_STEP_CMD_* */
    uint8_t  ao_count;           /* Number of MechMiniAoWrite items following (0..32) */
    uint32_t reserved;
} MechMiniIoReqFixed;

/* 4-byte Analog / PWM Output Write Entry */
typedef struct MechMiniAoWrite {
    uint8_t  chan_index;
    uint8_t  mode;     /* MM_MODE_AO or MM_MODE_PWM_OUT */
    uint16_t raw_u16;  /* 0..4095 DAC counts or 0..1000 (0.0..100.0% PWM duty x10) */
} MechMiniAoWrite;

/* 28-byte Fixed Prefix of IO_EXCHANGE_ACK (MCU -> Host) */
typedef struct MechMiniIoAckFixed {
    uint64_t di_mask;            /* Sampled digital inputs across channels 0..63 */
    uint64_t do_actual_mask;     /* Actual physical DO/Relay states across channels 0..63 */
    int32_t  stepper_actual;     /* Live signed 32-bit step accumulator */
    int32_t  stepper_vel_sps;    /* Current ramp velocity (steps/sec) */
    uint8_t  status_flags;       /* MM_STATUS_* (including MM_STATUS_STEPPER_IN_POS) */
    uint8_t  ai_count;           /* Number of MechMiniAiRead items following (0..32) */
    uint16_t uptime_sec;         /* Wrapping MCU uptime in seconds */
} MechMiniIoAckFixed;

/* 4-byte Analog Input Read Entry */
typedef struct MechMiniAiRead {
    uint8_t  chan_index;
    uint8_t  flags;
    uint16_t raw_u16;  /* 12-bit normalized ADC (0..4095) or millivolts */
} MechMiniAiRead;

/* 8-byte SAFE_OFF_ACK Payload */
typedef struct MechMiniSafeOffAck {
    uint64_t do_safe_mask;
} MechMiniSafeOffAck;

/* 16-byte Dynamic Coordinator IP Lease Payload (MM_OP_ASSIGN_IP / MM_PKT_ASSIGN_IP) */
typedef struct MechMiniAssignIp {
    uint32_t assigned_ipv4_be; /* Assigned IPv4 in network byte order (.100..179 staging or .11..74 slot) */
    uint32_t subnet_mask_be;   /* Subnet mask in network byte order (e.g. 255.255.255.0) */
    uint32_t master_ipv4_be;   /* Coordinator IPv4 on Dedicated Local I/O port (e.g. 192.168.77.1) */
    uint8_t  slot_id;          /* 0 = unassigned staging IP, 1..64 = committed slot */
    uint8_t  flags;            /* Reserved (0) */
    uint16_t comm_lease_ms;    /* Watchdog lease ms (250 default) */
} MechMiniAssignIp;

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(MechMiniHeader)         == 16, "MechMiniHeader size mismatch");
static_assert(sizeof(MechMiniHelloFixed)     == 24, "MechMiniHelloFixed size mismatch");
static_assert(sizeof(MechMiniSlotDesc)       == 16, "MechMiniSlotDesc size mismatch");
static_assert(sizeof(MechMiniChanDesc)       == 12, "MechMiniChanDesc size mismatch");
static_assert(sizeof(MechMiniPinConfigFixed) == 16, "MechMiniPinConfigFixed size mismatch");
static_assert(sizeof(MechMiniPinCfgItem)     == 4,  "MechMiniPinCfgItem size mismatch");
static_assert(sizeof(MechMiniPinConfigAck)   == 8,  "MechMiniPinConfigAck size mismatch");
static_assert(sizeof(MechMiniIoReqFixed)     == 28, "MechMiniIoReqFixed size mismatch");
static_assert(sizeof(MechMiniAoWrite)        == 4,  "MechMiniAoWrite size mismatch");
static_assert(sizeof(MechMiniIoAckFixed)     == 28, "MechMiniIoAckFixed size mismatch");
static_assert(sizeof(MechMiniAiRead)         == 4,  "MechMiniAiRead size mismatch");
static_assert(sizeof(MechMiniSafeOffAck)     == 8,  "MechMiniSafeOffAck size mismatch");
static_assert(sizeof(MechMiniAssignIp)       == 16, "MechMiniAssignIp size mismatch");
#endif

/* CRC-16-CCITT (poly 0x1021, init 0xFFFF, no final XOR) */
static inline uint16_t mm_crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* Finalize header + trailing CRC16 in-place when payload is already written at out_buf + sizeof(MechMiniHeader). */
static inline size_t mm_finalize_frame_inplace(
    uint8_t* out_buf,
    size_t out_cap,
    uint8_t opcode,
    uint16_t seq,
    uint64_t uid64,
    uint16_t payload_len
) {
    size_t total = sizeof(MechMiniHeader) + (size_t)payload_len + 2U;
    if (!out_buf || total > out_cap) return 0;

    MechMiniHeader hdr;
    hdr.magic       = MECH_MINI_MAGIC;
    hdr.proto_ver   = MECH_MINI_PROTO_VER;
    hdr.opcode      = opcode;
    hdr.seq         = seq;
    hdr.payload_len = payload_len;
    hdr.uid64       = uid64;

    memcpy(out_buf, &hdr, sizeof(MechMiniHeader));
    uint16_t crc = mm_crc16_ccitt(out_buf, sizeof(MechMiniHeader) + (size_t)payload_len);
    out_buf[sizeof(MechMiniHeader) + (size_t)payload_len]      = (uint8_t)(crc & 0xFFU);
    out_buf[sizeof(MechMiniHeader) + (size_t)payload_len + 1U] = (uint8_t)((crc >> 8) & 0xFFU);
    return total;
}

/* Build complete raw frame [Header(16B) | Payload | CRC16(2B)] into out_buf. Returns total bytes or 0 on overflow. */
static inline size_t mm_build_frame(
    uint8_t* out_buf,
    size_t out_cap,
    uint8_t opcode,
    uint16_t seq,
    uint64_t uid64,
    const void* payload,
    uint16_t payload_len
) {
    size_t total = sizeof(MechMiniHeader) + (size_t)payload_len + 2U;
    if (!out_buf || total > out_cap) return 0;
    if (payload_len > 0 && payload != NULL) {
        memcpy(out_buf + sizeof(MechMiniHeader), payload, payload_len);
    }
    return mm_finalize_frame_inplace(out_buf, out_cap, opcode, seq, uid64, payload_len);
}

/* Validate raw frame and copy aligned header out. Returns 1 if valid, 0 otherwise. */
static inline int mm_validate_frame(
    const uint8_t* buf,
    size_t len,
    MechMiniHeader* out_hdr,
    const uint8_t** out_payload
) {
    if (!buf || len < sizeof(MechMiniHeader) + 2U) return 0;
    MechMiniHeader hdr;
    memcpy(&hdr, buf, sizeof(MechMiniHeader));
    if (hdr.magic != MECH_MINI_MAGIC || hdr.proto_ver != MECH_MINI_PROTO_VER) return 0;
    size_t expected = sizeof(MechMiniHeader) + (size_t)hdr.payload_len + 2U;
    if (len != expected) return 0;

    uint16_t rx_crc = (uint16_t)buf[len - 2U] | ((uint16_t)buf[len - 1U] << 8);
    uint16_t calc   = mm_crc16_ccitt(buf, len - 2U);
    if (rx_crc != calc) return 0;

    if (out_hdr) *out_hdr = hdr;
    if (out_payload) *out_payload = (hdr.payload_len > 0) ? (buf + sizeof(MechMiniHeader)) : NULL;
    return 1;
}

/* COBS encode raw frame + append trailing 0x00 frame delimiter. Returns encoded length including 0x00, or 0 on overflow. */
static inline size_t mm_cobs_encode_with_delim(
    const uint8_t* input,
    size_t length,
    uint8_t* output,
    size_t out_cap
) {
    if (!input || !output || out_cap < length + (length / 254U) + 3U) return 0;
    size_t read_idx  = 0;
    size_t write_idx = 1;
    size_t code_idx  = 0;
    uint8_t code     = 1;

    while (read_idx < length) {
        if (input[read_idx] == 0) {
            output[code_idx] = code;
            code = 1;
            code_idx = write_idx++;
            if (write_idx >= out_cap) return 0;
            read_idx++;
        } else {
            if (write_idx >= out_cap) return 0;
            output[write_idx++] = input[read_idx++];
            code++;
            if (code == 0xFFU) {
                output[code_idx] = code;
                code = 1;
                code_idx = write_idx++;
                if (write_idx >= out_cap && read_idx < length) return 0;
            }
        }
    }
    output[code_idx] = code;
    if (write_idx >= out_cap) return 0;
    output[write_idx++] = 0x00U; /* Frame delimiter */
    return write_idx;
}

/* COBS decode frame (without trailing 0x00). Returns decoded length, or 0 on malformed input. */
static inline size_t mm_cobs_decode(
    const uint8_t* input,
    size_t length,
    uint8_t* output,
    size_t out_cap
) {
    if (!input || !output || length == 0) return 0;
    size_t read_idx  = 0;
    size_t write_idx = 0;

    while (read_idx < length) {
        uint8_t code = input[read_idx];
        if (code == 0 || (read_idx + code > length && code != 1)) return 0;
        read_idx++;
        for (uint8_t i = 1; i < code; i++) {
            if (read_idx >= length || write_idx >= out_cap) return 0;
            output[write_idx++] = input[read_idx++];
        }
        if (code != 0xFFU && read_idx < length) {
            if (write_idx >= out_cap) return 0;
            output[write_idx++] = 0x00U;
        }
    }
    return write_idx;
}

/* Copy ASCII label safely with zero-padding */
static inline void mm_copy_fixed_str(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return;
    memset(dst, 0, cap);
    if (!src) return;
    for (size_t i = 0; i < cap && src[i] != '\0'; i++) {
        dst[i] = src[i];
    }
}

/* Pack 4 IPv4 octets into network-byte-order uint32_t on little-endian MCUs */
static inline uint32_t mm_pack_ipv4_be(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
    return ((uint32_t)a) | ((uint32_t)b << 8) | ((uint32_t)c << 16) | ((uint32_t)d << 24);
}

/* Deterministic provisional boot host octet [180..249] derived from hardware uid64 */
static inline uint8_t mm_provisional_boot_octet(uint64_t uid64) {
    return (uint8_t)(180U + (uint8_t)(uid64 % 70ULL));
}

/* Derive unique locally-administered unicast MAC [02:4D:<b3>:<b2>:<b1>:<b0>] directly from 64-bit UID */
static inline void mm_derive_mac_uid64(uint64_t uid64, uint8_t out_mac[6]) {
    out_mac[0] = 0x02U; /* Locally administered, unicast */
    out_mac[1] = 0x4DU; /* 'M' */
    out_mac[2] = (uint8_t)((uid64 >> 24) & 0xFFU);
    out_mac[3] = (uint8_t)((uid64 >> 16) & 0xFFU);
    out_mac[4] = (uint8_t)((uid64 >> 8)  & 0xFFU);
    out_mac[5] = (uint8_t)(uid64 & 0xFFU);
    if (out_mac[5] == 0x00U || out_mac[5] == 0xFFU) {
        out_mac[5] ^= 0x55U;
    }
}

/* Backwards-compatible wrapper deriving [02:4D:<b3>:<b2>:<b1>:<b0>] from uid64 */
static inline void mm_derive_mac(uint64_t uid64, uint8_t prefix_b1, uint8_t out_mac[6]) {
    (void)prefix_b1;
    mm_derive_mac_uid64(uid64, out_mac);
}

#ifdef __cplusplus
}
#endif

#endif /* MECH_MINI_PROTO_H */
