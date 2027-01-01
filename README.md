# LoRa-Based Secure Off-Grid Communication Network

A low-cost, encrypted messaging network for places where cellular and Wi-Fi are unavailable (disasters, remote areas). Three handheld nodes and one gateway talk to each other directly over LoRa radio. Nodes send encrypted text, send an SOS with GPS location, relay each other's packets to extend range, and report position and battery health to the gateway.

> **Status:** work in progress. Hardware is built on perfboard and brought up with the component test sketch. The messaging firmware is under development.

## Contents

1. [Features](#features)
2. [System architecture](#system-architecture)
3. [Hardware](#hardware)
4. [Connections](#connections)
5. [Repository layout](#repository-layout)
6. [Getting started](#getting-started)
7. [Software design summary](#software-design-summary)
8. [Testing checklist](#testing-checklist)
9. [Troubleshooting: problems and solutions](#troubleshooting-problems-and-solutions)
10. [Legal and safety notes](#legal-and-safety-notes)
11. [Roadmap](#roadmap)
12. [Team](#team)

## Features

| Feature | Description |
|---|---|
| Encrypted messaging | AES-128-GCM end to end. Passkey is never sent over the air |
| Contacts | Add or delete contacts by address and passkey on the keypad. Mark emergency contacts |
| SOS | Hold key **A** for 2 s. Sends GPS position to the gateway and emergency contacts, repeats until acknowledged |
| Gateway map | Position, battery, signal quality and last-seen time of every node |
| Multi-hop | Every node relays packets (managed flooding, TTL 3) |
| Deep-sleep beacons | Timer wake-ups send position and health. Key **D** held 2 s puts the node to sleep |
| Range profiles | Selectable spreading factor (SF7, SF9, SF10, SF12). Dynamic (adaptive) SF is planned |
| Canned messages | One-key quick messages ("Need water", "Injured", "Safe", "Coming") |
| No push buttons | All inputs come from the 4x4 keypad. SOS and sleep are keypad shortcuts |

## System architecture

```
   Node A ---- LoRa ----> Node B (relay) ---- LoRa ----> Gateway ---- USB ----> Laptop dashboard
      \                                                      ^                   (map, battery, SOS)
       \------------------- LoRa (beacon, SOS) -------------/
   Node C (deep sleep: wakes on a timer to send position + health)
```

Each node: ESP32 + LoRa module + GPS + keypad + OLED + buzzer + battery. The gateway is the same ESP32 + LoRa board powered by USB and connected to a laptop.

## Hardware

One handheld node (build three):

| Part | Purpose |
|---|---|
| ESP32 DevKit, 30-pin (WROOM) | Main controller |
| SX1278 LoRa module, 433 MHz | Long-range radio |
| NEO-6M GPS module with antenna | Position and time |
| INA219 current sensor module | Battery voltage and current |
| OLED 0.96 inch I2C (SSD1306), optional | Display |
| 4x4 matrix keypad | Input |
| PCF8574 I2C LCD backpack | Used as an I/O expander for the keypad |
| Active 3 V buzzer (with BC547 driver, or driver module) | Alerts and SOS |
| 18650 cell (about 3500 mAh) + holder | Battery |
| TP4056 charger module with protection | USB charging |
| XL63020 buck-boost module (TPS63020), set to 3.3 V | Regulated 3.3 V rail |
| Slide switch | Main power |
| BC557 + resistors (optional) | GPS on/off switch for sleep |
| Capacitors 100 uF, 100 nF; resistors 1 k, 10 k | Decoupling and drivers |
| 433 MHz antenna | Required for the LoRa module |

The gateway uses the same ESP32 and LoRa module, powered from USB, and needs no battery parts.

## Connections

All diagrams are in [`docs/`](docs). The printable version is [`docs/Final_Connections.pdf`](docs/Final_Connections.pdf).

![Power wiring](docs/1_power_wiring.png)

### Power

| From | To | Note |
|---|---|---|
| 18650 holder + / - | TP4056 B+ / B- | Use the TP4056 version with protection (6 pads) |
| TP4056 OUT+ | Slide switch in | Load always from OUT, never from B |
| Slide switch out | INA219 VIN+ | A fuse can go here later (jumper wire for now) |
| INA219 VIN- | XL63020 VIN | Thick wire for the whole power path |
| TP4056 OUT- | Ground point | Ground point = XL63020 GND pad |
| XL63020 OUT (3V3 pad bridged) | 3.3 V rail | Measure about 3.3 V with nothing attached first |
| 3.3 V rail | ESP32 3V3, LoRa VCC, GPS VCC, INA219 VCC, OLED VCC, backpack VCC, buzzer + | All grounds to the one ground point |

Capacitors: 100 uF + 100 nF at the LoRa VCC pin, 100 uF at the ESP32 3V3 pin, 100 uF at the XL63020 output, 100 nF at the INA219 VCC pin.

**XL63020 voltage:** the module ships with the **5 V** solder bridge. Remove it and bridge the **3V3** pad. Only one pad may be bridged. Check the output with a multimeter before connecting anything.

### Signals (ESP32 pin map)

![Signal wiring](docs/2_esp32_signal_wiring.png)

| Part | Pin | ESP32 GPIO |
|---|---|---|
| LoRa SX1278 | SCK / MISO / MOSI / NSS | 18 / 19 / 23 / 5 |
| LoRa SX1278 | RESET / DIO0 / DIO1 (optional) | 4 / 35 / 34 |
| INA219, OLED, keypad backpack | SDA / SCL | 21 / 22 (shared bus) |
| NEO-6M GPS | TX (GPS RX stays unconnected) | 16 |
| GPS switch Q1 BC557 (optional) | base via 1 k | 27 |
| Buzzer driver Q2 BC547 (or driver module I/O) | base via 1 k | 13 |
| Keypad column C4 | ribbon pin 8 | 32 |

I2C addresses: INA219 `0x40`, OLED `0x3C`, LCD backpack `0x27` (some boards `0x3F`). Confirm with an I2C scan.

**Unused pins, leave unconnected:** GPIO 12, 14, 15, 17, 25, 26, 33, 36, 39.

**Pin labels on the ESP32 board:** the board prints `VP` = GPIO36, `VN` = GPIO39, `RX2` = GPIO16, `TX2` = GPIO17. Only `RX2` (GPIO16) is used from that group.

![ESP32 pin positions](docs/3_esp32_pin_positions.png)

### Keypad on the PCF8574 LCD backpack

The backpack exposes 7 of the chip's 8 pins. Rows and columns C1 to C3 go through the backpack pads, and column C4 goes straight to GPIO32.

| Keypad ribbon pin | Role | Connects to | Keys |
|---|---|---|---|
| 1 | R1 | Backpack pad RS (chip P0) | 1 2 3 A |
| 2 | R2 | Pad RW (P1) | 4 5 6 B |
| 3 | R3 | Pad E (P2) | 7 8 9 C |
| 4 | R4 | Pad D4 (P4) | * 0 # D |
| 5 | C1 | Pad D5 (P5) | column 1 |
| 6 | C2 | Pad D6 (P6) | column 2 |
| 7 | C3 | Pad D7 (P7) | column 3 |
| 8 | C4 | ESP32 GPIO32 | A B C D |

Backpack: VCC to 3.3 V, GND to ground, SDA / SCL to GPIO21 / 22. Remove the backlight jumper. Chip pin P3 is unused. Pad-to-chip mapping can differ between backpack boards, so check each pad with a multimeter's continuity beeper.

**Idle state and wake:** the firmware writes `0xE0` to the backpack (rows low, columns high). Any key in column 4 (A, B, C, D) pulls GPIO32 low, which wakes the ESP32 from deep sleep (ext0, low level). Keys in columns 1 to 3 cannot wake it from deep sleep.

### Small circuits

![Small circuits](docs/4_small_circuits.png)

- **GPS switch (optional):** BC557 PNP. Emitter to 3.3 V, collector to GPS VCC, base to GPIO27 through 1 k, 10 k from base to emitter. GPIO low = GPS on. Skip it for the first build and wire GPS VCC straight to the rail.
- **Buzzer driver:** BC547 NPN. Base to GPIO13 through 1 k, 10 k from base to ground, emitter to ground, collector to buzzer -. Buzzer + to 3.3 V, and a 1N4148 across the buzzer (stripe on the + side). With a buzzer driver module, connect its I/O pin to GPIO13.
- **BC547 / BC557 pinout:** flat face toward you, legs down: C, B, E (left to right).

## Repository layout

```
.
|-- README.md
|-- docs/
|   |-- 1_power_wiring.png
|   |-- 2_esp32_signal_wiring.png
|   |-- 3_esp32_pin_positions.png
|   |-- 4_small_circuits.png
|   |-- Final_Connections.pdf          printable wiring reference
|   `-- Firmware_Developer_Guide.pdf   rules for the coding team
|-- firmware/
|   `-- component_test/
|       `-- component_test.ino         bring-up test for every component
`-- hardware/
    `-- protoflow_pcb_brief.md         brief for the custom PCB version
```

## Getting started

### 1. Build the hardware

Follow the connection tables above. Suggested order, testing at each step:

1. Solder the XL63020 on its own, set the 3V3 pad and measure the output with nothing attached.
2. Add the battery connection, switch, power rails and capacitors. Check for shorts, then power up.
3. Add the ESP32 socket and run a blink test.
4. Add the I2C devices (INA219, OLED, backpack) and run an I2C scan.
5. Add the LoRa module and send a test packet.
6. Add the GPS (and the BC557 if used), then the buzzer and keypad.
7. Measure sleep current in each mode.

### 2. Install the tools

- Arduino IDE (or PlatformIO) with the **ESP32** board package.
- Libraries: **RadioLib**, **TinyGPSPlus**, **Adafruit INA219**, **Adafruit SSD1306** (this installs Adafruit GFX and BusIO).

PlatformIO `platformio.ini`:

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
lib_deps =
    jgromes/RadioLib
    mikalhart/TinyGPSPlus
    adafruit/Adafruit INA219
    adafruit/Adafruit SSD1306
    adafruit/Adafruit GFX Library
```

### 3. Run the component test

1. Open `firmware/component_test/component_test.ino` in the Arduino IDE. Select the board **ESP32 Dev Module**.
2. At the top of the file set `HAS_OLED` (0 if no OLED), `USE_GPS_SWITCH` (1 only if the BC557 is fitted) and `PCF_ADDR` (use the address the I2C scan shows).
3. Upload, open the Serial Monitor at **115200** baud and send one letter (no line ending needed).

| Key | Test | Expected result |
|---|---|---|
| `a` | Auto test (runs at start-up) | PASS or FAIL line for each part |
| `i` | I2C scan | 0x40 INA219, 0x3C OLED, 0x27 backpack |
| `p` | INA219 | Battery voltage, current and power |
| `o` | OLED | "OLED OK" and an uptime counter |
| `b` | Buzzer | One beep, then the SOS pattern |
| `k` | Keypad | Each pressed key is printed |
| `g` | GPS | Character count, satellites, fix and position |
| `t` / `l` | LoRa send / listen | PING messages with RSSI and SNR (use two nodes) |
| `x` / `h` | Stop / menu | |

Always connect the antenna before transmitting. Switch the battery **off** before plugging in USB.

## Software design summary

Details are in [`docs/Firmware_Developer_Guide.pdf`](docs/Firmware_Developer_Guide.pdf).

**Radio:** 433 MHz, 125 kHz bandwidth, coding rate 4/5, sync word 0x12, SF9 as the home SF. Addresses: gateway = 1, nodes = 11, 12, 13, broadcast = 65535.

**Packet:** header (dst, src, msgId, ttl, type, flags, link, counter, len) + AES-128-GCM ciphertext + 8-byte GCM tag + 4-byte network tag. The ttl byte is left outside the end-to-end authentication, and relays recompute the network tag.

**Security:**
- Contact key = PBKDF2-HMAC-SHA256 of the recipient's passkey, salted with both addresses. Use passkeys of at least 10 characters.
- The message counter is the GCM nonce. It is stored in flash with a reserved ceiling so a reboot never repeats a nonce. Receivers reject counters that are not higher than the last one seen (replay protection).
- A network key lets relays reject foreign packets without decrypting anything.

**Multi-hop:** managed flooding (TTL 3), a duplicate cache of the last 32 packets, channel activity detection with random backoff, and end-to-end ACKs with up to 3 retries.

**Power modes:**

| Mode | ESP32 | Radio | Does |
|---|---|---|---|
| Active | running | RX | Full UI, relaying |
| Standby | light sleep | RX | Relays and receives, screen off |
| Deep sleep | deep sleep | sleep | Timer beacon, wakes on column-4 keys |

**Keypad shortcuts:** `A` hold 2 s = SOS (5 s countdown, `C` cancels). `D` hold 2 s = sleep. Short presses: `A` up, `B` down, `C` back, `D` OK.

**Dynamic SF (planned):** nodes meet on the home SF and switch a pair to a faster SF for a burst, based on SNR reported in ACKs. Beacons, SOS and relayed packets stay on the home SF.

## Testing checklist

- [ ] XL63020 output measures about 3.3 V with no load
- [ ] No shorts between neighbouring pins on any module
- [ ] I2C scan finds INA219, OLED and the backpack
- [ ] LoRa init passes and two nodes exchange PING packets
- [ ] GPS shows NMEA data, then a fix outdoors
- [ ] Every keypad key prints the right character, including column 4
- [ ] Buzzer beeps and plays the SOS pattern
- [ ] Sleep current measured in each mode
- [ ] Range test: RSSI, SNR and packet delivery rate at 10 m, 50 m and beyond

## Troubleshooting: problems and solutions

### Power and battery

| Problem | Likely cause | Solution |
|---|---|---|
| Modules overheat or fail, output is about 5 V | The XL63020 still has its default **5V** solder bridge | Remove the 5V bridge, bridge only the **3V3** pad, and measure the output before connecting anything |
| Weird resets, or parts get damaged when USB is plugged in with the battery on | Two supplies (USB regulator and XL63020) are feeding the same 3.3 V rail | Switch the battery **off** before connecting USB. Never run both together |
| ESP32 resets or "brownout detector" message when LoRa transmits | Supply sags on the TX current spike (about 120 mA): thin wires, missing capacitors or a low cell | Add 100 uF + 100 nF at the LoRa VCC, use thicker power wires, charge the cell, check the XL63020 output under load |
| Battery drains in a day even in "sleep" | Always-on loads: power LEDs on the XL63020, GPS and dev board, the GPS module, INA219 (about 1 mA) or the OLED left on | Remove the power LEDs, switch the GPS off (BC557), put the INA219 in power-down, turn the OLED off, put the radio in sleep, then measure the current in series |
| TP4056 does not charge, or the output is dead | Load connected to B+/B- instead of OUT+/OUT-, the protection has tripped, or polarity is wrong | Take the load from OUT, check cell polarity and voltage, and use the module with the protection chip |
| XL63020 output is noisy or unstable | Cell nearly empty, thin wires or power-save mode ripple | Charge the cell, shorten the wires, add output capacitance and test with the PS pad in normal mode |
| Components get hot | Short circuit or reversed polarity | Disconnect the battery and check with the multimeter beeper |

### ESP32 and uploading

| Problem | Likely cause | Solution |
|---|---|---|
| "Failed to connect to ESP32" | Wrong port, charge-only USB cable, or not in boot mode | Use a data cable, select the right port, hold **BOOT** while the upload starts |
| Boot loop, "flash read err" or "invalid header" | Something pulls GPIO12 high at boot | Leave GPIO12 unconnected (it is unused in this design) |
| Garbage text in the Serial Monitor | Wrong baud rate | Set the monitor to 115200 |
| I cannot find GPIO36, 39 or 16 on my board | The board prints different names | `VP` = GPIO36, `VN` = GPIO39, `RX2` = GPIO16, `TX2` = GPIO17 |
| Nothing works on GPIO34 or 35 as outputs or with pull-ups | Pins 34 to 39 are input-only with no internal pull-up | Use them only as inputs (DIO0 and DIO1 are inputs, so they are fine) |
| GPIO16 or 17 do not work | The module is a WROVER (uses them for PSRAM) | Use a WROOM module, or move those signals to other pins |

### LoRa

| Problem | Likely cause | Solution |
|---|---|---|
| `radio.begin` returns **-2** (chip not found) | SPI wiring, NSS, RESET or 3.3 V problem, or the module pins do not match the perfboard pitch | Recheck SCK 18, MISO 19, MOSI 23, NSS 5, RST 4 and the 3.3 V supply. Use a 2.0 mm to 2.54 mm adapter if needed |
| Transmit works but the other node receives nothing | Different frequency, SF, bandwidth or sync word; antenna missing; DIO0 not connected | Use identical settings on both nodes and connect DIO0 to GPIO35 |
| Very short range | No antenna, wrong antenna, antenna near the battery or metal, or indoors | Fit a proper 433 MHz antenna at the board edge, test outdoors with line of sight, then raise the power or SF |
| Module gets hot or stops working | Transmitting without an antenna | Always connect the antenna first |
| CRC errors | Nodes a few centimetres apart (receiver overload), or noise from the XL63020 | Separate the nodes by a few metres and keep the XL63020 away from the antenna |
| Module is a 433 MHz chip but I need 868 MHz | The SX1278 only works in the 433 MHz band | Use an SX1262 or SX1276 module for 865 to 867 MHz (see [Roadmap](#roadmap)) |

### GPS

| Problem | Likely cause | Solution |
|---|---|---|
| Test `g` says "no GPS data" | GPS TX not connected to GPIO16, wrong baud, no power | GPS TX goes to GPIO16 (RX2). Baud is 9600. Check 3.3 V and ground |
| Data arrives but no fix | Indoors, antenna plug loose, or a cold start | Go outside or to a window, press the antenna plug firmly onto the u.FL socket, and wait a few minutes |
| Fix takes minutes after every wake | The backup battery is disconnected or the GPS was off too long | Keep the module's backup battery and only power the GPS down between beacons |
| GPS works on the rail but not through the BC557 | Voltage drop across the transistor and the module regulator | Measure the voltage at the GPS chip. If it is low, skip the switch and use a P-MOSFET (AO3401) later |

### Keypad, I2C and display

| Problem | Likely cause | Solution |
|---|---|---|
| I2C scan finds nothing | SDA and SCL swapped, no power, or no pull-ups | Check GPIO21 = SDA and GPIO22 = SCL, 3.3 V and ground on every module |
| Backpack not found at 0x20 | LCD backpacks use 0x27 or 0x3F | Use the scan result and set `PCF_ADDR` |
| Keys print the wrong character | Rows and columns swapped on the ribbon | Check ribbon order with the beeper (usually pins 1 to 4 = rows, 5 to 8 = columns) and fix the `keys` table or the wiring |
| Column 4 keys (A, B, C, D) do nothing | Ribbon pin 8 not connected to GPIO32 | Wire it to GPIO32. The sketch enables the internal pull-up |
| All keys seem pressed, or random keys | Pad-to-chip mapping differs on your backpack, or the backlight jumper is fitted | Confirm each pad with the multimeter, remove the backlight jumper |
| Backpack has only 7 usable lines | Chip pin P3 drives the backlight transistor and is not on a header pad | Use the wiring above (C4 on GPIO32), or buy a plain PCF8574 breakout board |
| Keypad cannot wake the node from deep sleep | Only column 4 is wired to a wake pin. The backpack INT pin is not broken out | Wake with keys A to D, or solder a wire from the chip's INT pin (pin 13) to an RTC GPIO |
| OLED stays blank | Wrong address (0x3C vs 0x3D), wiring, or `HAS_OLED` set to 0 | Check the I2C scan and the option at the top of the sketch |
| INA219 not found, or the current reads 0 or negative | Wrong address, wiring, shunt not in series, or VIN+ and VIN- swapped | Check the scan. The shunt must be in the battery line: VIN+ toward the battery, VIN- toward the load |
| Display and keypad glitch when several tasks use the bus | Several tasks call I2C at once | Protect every I2C call with one mutex |

### Buzzer and sleep

| Problem | Likely cause | Solution |
|---|---|---|
| Buzzer silent | Transistor legs wrong (C, B, E), passive buzzer, or a 5 V buzzer on 3.3 V | Check the transistor pinout, use an active 3 V buzzer, and test it directly on the rail |
| Buzzer chirps at boot or in sleep | GPIO floating | Add a 10 k resistor from the transistor base to ground |
| Buzzer is quiet | 5 V buzzer on 3.3 V | Use a buzzer rated for 3 V |
| Deep-sleep current is far above expectations | Dev board LED and USB chip, INA219, GPS or OLED still on | Remove LEDs, power down the INA219, switch the GPS off, turn the OLED off, put the radio to sleep |
| Node never wakes from sleep | The wake source is wrong | Use ext0 on GPIO32 (low level). The classic ESP32 does not support ext1 "any pin low". Set rows low (`0xE0`) and enable the RTC pull-up on GPIO32 before sleeping |
| Messages do not decrypt after a reboot | Counter or key reuse, or a key derivation mismatch | Use the counter reserve scheme, the same salt order (smaller address first) on both sides, and the exact passkey |

### Perfboard assembly

| Problem | Likely cause | Solution |
|---|---|---|
| Random shorts | Solder bridges between 1 mm-apart pads | Use the multimeter beeper between all neighbouring pins before powering, flux well, and clean the joints |
| Intermittent connections | Cold joints or strained wires | Reflow the joint and leave slack in the wires |
| Wiring does not match the diagram | You soldered from the underside (mirror image) | Plan the layout from the underside, and label the wires |
| Module does not fit the board | LoRa module pitch is 2.0 mm | Use a 2.0 mm to 2.54 mm breakout adapter |

## Legal and safety notes

- **Radio:** 433 MHz is used for the prototype only. In India the standard licence-free band is 865 to 867 MHz. Check the current rules for band, power and channel width before real deployment.
- **Antenna:** never transmit without an antenna.
- **Battery:** use a protected charging circuit, wrap exposed cell contacts, and never short an 18650 cell.
- **Privacy and security:** this is a student project and has not been security audited. Do not rely on it for critical communication.

## Roadmap

- [ ] Encrypted messaging firmware (crypto, contacts, router)
- [ ] Gateway dashboard (serial to SQLite to map)
- [ ] Dynamic spreading factor
- [ ] Deep-sleep beacons and full power measurement
- [ ] Custom PCB around the ESP32-WROOM-32E module with an SX1262 868 MHz LoRa module, USB-C charging and the 18650 holder on the back of the board (see [`hardware/protoflow_pcb_brief.md`](hardware/protoflow_pcb_brief.md))
- [ ] Enclosure

## Team

- A. S. Hare Krishna
- G. Pranav Kumar Reddy
- R. Srinesh
- P. Mani Keshava Rao
- G. Revanth

**Guide:** Mrs. Sridevi, Guest Faculty. **Co-guides:** Mrs. M. Sneha (Technical Assistant Grade-1), Mr. B. Bhima (Guest Faculty).

## License

Add a license file before publishing (for example MIT) and state it here.
