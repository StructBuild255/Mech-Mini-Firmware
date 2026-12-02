# Mech-Mini-Firmware

Zero-edit, 100% stateless industrial Local I/O Backplane firmware for **Mech-Studio** (`UDP :12077` & `USB COBS`).

Flash the **exact same unmodified sketch** onto 1 or 20 PLCs:
- **Zero sketch edits:** No static IP, MAC, or node ID `#define` edits required before clicking **Upload** in Arduino IDE 2.x.
- **100% Stateless MCU:** Zero pin configurations, slot assignments, or IP addresses stored in EEPROM/SD. All outputs boot in `SAFE_OFF` and drop to `SAFE_OFF` within `250 ms` of comm-lease loss.
- **Unique Silicon Identity & MAC:** Permanent `uid64` (128-bit SAMD21/51 Silicon UID on `P1AM`, 96-bit STM32H747 UID on `Opta`, write-once 64-bit EEPROM UID seed on `Controllino Maxi`) derives a collision-free locally-administered MAC `02:4D:<b3>:<b2>:<b1>:<b0>`.
- **Instant (`< 50 ms`) Provisional Boot + Coordinator Lease (`MM_PKT_ASSIGN_IP`):** Boots immediately (zero DHCP stall) onto provisional `192.168.77.(180 + uid64 % 70)/24` (`gw 192.168.77.1`). When connected to a `Mech-Studio` Ethernet port assigned the **`Dedicated Local I/O`** role (`192.168.77.1/24` or `192.168.78.1/24`), the host coordinator assigns a non-colliding staging IP (`.100..179`) or deterministic **Slot IP** (`Slot N` -> `.10 + N`), pushes the SQLite `PIN_CONFIG` table, and enters cyclic `/dev/shm/mech_gvl` (`g.<alias>.*`) exchange automatically (`< 500 ms` power-cycle recovery).

---

## Supported Industrial MCU Hardware

| Sketch Directory | Supported Hardware | MCU & Transport | Exposed Terminals & Expansion |
| :--- | :--- | :--- | :--- |
| `controllino_maxi/` | **Controllino Maxi** | `ATmega2560` + `W5100` Ethernet + USB | `34` terminals (`D0..D11` DO/PWM/Stepper, `R0..R9` Relays, `A0..A9` AI/DI, `IN0..IN1` INT DI) + `Timer1` ISR `PUL`/`DIR` Stepper |
| `p1am_universal/` | **ProductivityOpen P1AM-100 & P1AM-200** | `SAMD21` / `SAMD51` + `P1AM-ETH` (`W5500`) + USB | Auto-discovers snapped-on `P1000` backplane modules (`Slots 1..15` DI/DO/Relay/AI/AO) via `P1.init()` + `HDR0..HDR3` GPIO/PWM/Stepper |
| `arduino_opta/` | **Arduino Opta** | `STM32H747` + Ethernet + USB-C + `OptaBlue` | `I1..I8` (`0–10V` AI / `0–24V` DI), `O1..O4` `10A` Relays + auto-discovered `OptaBlue` slices (`D1608E`, `D1608S`, `A0602`) |

---

## Dedicated Local I/O Backplane Addressing (`192.168.77.0/24`)

`Mech-Studio` isolates `Mech-Mini` UDP traffic strictly to physical Ethernet port(s) assigned the **`Dedicated Local I/O`** role via `IP_PKTINFO` socket binding — zero broadcasts or ingress ever cross `WAN_UPLINK` (`192.0.2.0/24`), `MACHINE_LAN`, or `mech0` (`10.77.0.0/24`):

| Role / State | IPv4 Range | MAC Address | Description |
| :--- | :--- | :--- | :--- |
| **Mech-Studio Dedicated I/O Port 1** | `192.168.77.1/24` | Host NIC Factory MAC | Primary Local I/O Backplane Coordinator (`:12077`) |
| **Mech-Studio Dedicated I/O Port 2** | `192.168.78.1/24` | Host NIC Factory MAC | Optional secondary Local I/O Backplane Coordinator |
| **Fresh Boot Provisional** | `192.168.77.(180..249)` | `02:4D:<b3>:<b2>:<b1>:<b0>` | `< 50 ms` power-on address prior to coordinator lease |
| **Unassigned Staging Pool** | `192.168.77.(100..179)` | `02:4D:<b3>:<b2>:<b1>:<b0>` | Collision-free staging IP leased before operator assigns a Slot |
| **Committed Rack `Slot N` (`1..64`)** | `192.168.77.(10 + N)` | `02:4D:<b3>:<b2>:<b1>:<b0>` | Deterministic Slot IP (`Slot 1 = .11`, `Slot 2 = .12`, ...) |

---

## Step-by-Step Commissioning

### 1. Link `MechMiniCore` into Your Arduino Sketchbook (Once)
```bash
ln -s ~/Arduino/Mech-Mini-Firmware/libraries/MechMiniCore ~/Arduino/libraries/MechMiniCore
```

### 2. Install Board Package & Vendor Libraries (Once)
In **Tools -> Board -> Boards Manager** and **Library Manager**:
- **Controllino Maxi:** Board package `CONTROLLINO Boards` (`CONTROLLINO_Boards:avr`) + libraries `CONTROLLINO` and `Ethernet`
- **P1AM-100 / P1AM-200:** Board package `P1AM-100` (`P1AM-100:samd`) + libraries `P1AM` and `Ethernet`
- **Arduino Opta:** Board package `Arduino Mbed OS Opta Boards` (`arduino:mbed_opta`) + library `Arduino_Opta_Blueprint`

### 3. Flash Universal Sketch (Zero Edits)
Open `controllino_maxi/controllino_maxi.ino`, `p1am_universal/p1am_universal.ino`, or `arduino_opta/arduino_opta.ino`, select your board + USB port, and click **Upload** without modifying a single line.

### 4. Assign Ethernet Port Role & Slot in `Mech-Studio`
1. Open **Mech-Studio** (`http://<controller-ip>:12000`) -> **Devices**.
2. In **Ethernet Port Roles**, set your spare physical NIC (e.g. `enp8s0` or `eth1`) to **`Dedicated Local I/O`** (`192.168.77.1/24`) and click **`[ Apply Role ]`**.
3. Plug one or more flashed PLCs into that port (directly or via an unmanaged DIN-rail switch, or via USB).
4. In **Discovered Unassigned Local I/O Hardware**, enter a logical name (e.g. `saw_cell`) and click **`[ + Assign to Slot ]`** (or **`[ ⇄ Replace Offline Slot ]`** when swapping a spare unit onto an existing slot):
   - `Mech-Studio` assigns `Slot 1` (`192.168.77.11`), pushes the pin configuration table, and opens the **Terminal Strip Configurator** where each physical terminal (`R0–R9`, `D0–D11`, `A0–A9`, `IN0–IN1`) can be given a custom **Tag Alias**, **Pin Mode**, **Safe Default**, and live **Force Test**.

---

## Headless CLI Build & Prebuilt Universal Flashing (`arduino-cli` / `avrdude` / `bossac` / `dfu-util`)

### Compile with `arduino-cli`
```bash
arduino-cli compile --warnings all --fqbn CONTROLLINO_Boards:avr:controllino_maxi ./controllino_maxi
arduino-cli compile --warnings all --fqbn P1AM-100:samd:P1AM-100_native ./p1am_universal
arduino-cli compile --warnings all --fqbn arduino:mbed_opta:opta ./arduino_opta
```

### Flash Prebuilt Universal Images
```bash
# Controllino Maxi (ATmega2560)
avrdude -v -patmega2560 -cwiring -P/dev/ttyACM0 -b115200 -D \
  -Uflash:w:prebuilt/controllino_maxi/controllino_maxi.ino.hex:i

# ProductivityOpen P1AM-100 (SAMD21)
stty -F /dev/ttyACM0 1200 && sleep 1
bossac -i -d --port=ttyACM0 -U true -i -e -w -v prebuilt/p1am_100/p1am_universal.ino.bin -R

# Arduino Opta (STM32H747 DFU)
stty -F /dev/ttyACM0 1200 && sleep 2
dfu-util --device ,0x2341:0x0364 -D prebuilt/arduino_opta/arduino_opta.ino.bin -a0 --dfuse-address=0x08040000:leave
```
