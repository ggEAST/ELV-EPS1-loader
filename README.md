# ELV-EPS1-loader
**Win32 Console App: Intel-HEX to binary converter and RS232 uploader for the ELV EPS1 (80C52) EPROM Simulator (especially simulating small EPROMs, like 2716).**

## Overview
This lightweight Windows command-line utility reads standard Intel-HEX (`.hex` / `.ihx`) files, converts them into binary blocks, and transfers them via a serial V24 / RS232 interface (`COMx:`) to the **ELV EPS1 EPROM Simulator** (based on the Philips 80C52/ELV9996 microcontroller).

### Features
* Parses Intel-HEX records of arbitrary block size (up to 64 bytes per record) and non-sequential address order.
* Automatic device wake-up / reset via DTR line handshake (`100 ms` low, `> 200 ms` high) at 9600 baud (odd parity, 8 data bits, 1 stop bit).
* Implements the native EPS1 ASCII-shifted transfer protocol (`SOH`/`EOT`/`DLE` escaping) with **CRC-16 (ITU-T V.41 / `0x1021`)** verification and automatic retry handling.
* Pre-configured for **2716 EPROM emulation** (fixed address offset `0x2800`).
* Automatically switches the EPS1 into power-down mode (releasing reset) after a successful download.

---

## Usage

```cmd
EPS1loader.exe <COMx:> <SrcFile>
```

**Example:**
```cmd
EPS1loader.exe COM1: rom.hex
```
*Press `ESC` during transfer to abort the download.*

---

## Hardware Notes (2716 Adapter Setup)

### EPS1 Base Pinout
* **Pin 1 & Pin 31:** n.c.
* **Pin 30 & Pin 32:** +5V
* **Pin 2 (A16) & Pin 3 (A15):** Each tied to GND via 47kΩ pull-down resistors onboard

### Adapter Wiring for 2716 EPROM Emulation (Offset `0x2800`)
* **Pin 25 (A11):** +5V (`2732.A11` -> `2716.PGM` +5V)
* **Pin 28 (A13):** +5V (connected to Pin 30)
* **Pin 4 (A12) & Pin 29 (A14):** Common external 33kΩ pull-down to GND

---

## Documentation References
* `EPR_SIM.HLP` (topic *Datenübertragungsformat*) – included with the original ELV Win32 software
* Assembly instructions `EPS1_KM_G_020115.pdf`
* *ELVjournal* 2/99 & 4/99 (Part 3 and RAM simulator add-on boards `6264` / `62256` / `62100`)

---

## Author
**GG** (`EAST ;)`) — Originally created in 2013 (derived from `PC1715loader`), English translation & cleanup in 2026.
