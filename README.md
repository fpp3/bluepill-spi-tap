# bluepill-spi-tap

In-circuit SPI NOR Flash programmer (`flashrom` `serprog`) + passive DMA SPI sniffer for **STM32F103C8T6 (Blue Pill)**.

Bare-metal firmware (`libopencm3` + PlatformIO) designed for **hardware retrofitting and rapid firmware iteration on 3.3 V SPI NOR Flash chips (e.g., Winbond W25X40 / W25Qxx)** without repeatedly removing the flash chip from its socket or stressing SMD pads.

Over a single USB cable, one Blue Pill provides:
- **In-circuit `flashrom` (`serprog`) programmer** up to 18 MHz, with automatic target `RESET` control.
- **High-impedance (Hi-Z) passive SPI sniffer** using double-buffered ping-pong DMA with a real-time JEDEC / W25X40 command decoder.
- **Logical bus / MUX controller** (`A` = Target + Sniffer, `B` = Programmer `serprog`, `OFF` = Hi-Z park), plus optional `MUX_SEL` / `/MUX_OE` outputs if you ever want to drive an external bus switch (e.g., `74CB3Q3257`).
- **Persistent Flash configuration** stored in the last 1 KB page (`0x0800FC00`) with CRC32 validation and 32-slot append-only wear leveling.

---

## Architecture (Dual USB CDC ACM)

The Blue Pill enumerates as a **USB Composite Device (IAD) exposing two Virtual COM Ports simultaneously**:

| Linux Device | USB Interface | Function |
| :--- | :---: | :--- |
| **`/dev/ttyACM0`** | `0` | **Control CLI + Live SPI Sniffer** (JEDEC / W25X40 opcode decoder) |
| **`/dev/ttyACM1`** | `2` | **Dedicated `flashrom` (`serprog`) programmer** |

You can keep `/dev/ttyACM0` open continuously to monitor SPI bus activity while running `flashrom` on `/dev/ttyACM1`:
1. When `flashrom` starts, the Blue Pill stops the sniffer, asserts `TARGET_RST_N` (Open-Drain LOW), waits for the configured settle time, and switches `SPI1` to Master mode.
2. It flashes, reads, or verifies the chip using streaming `O_SPIOP` transfers (arbitrary transfer lengths, no RAM size cap).
3. When `flashrom` finishes (or even if aborted with `Ctrl+C`), all SPI pins return to **Hi-Z**, the sniffer is re-armed **before** releasing `RESET`, and the target board boots cleanly—letting you watch the very first boot reads from `0x000000`.

---

## Wiring

### Primary In-Circuit Wiring (No External MUX IC)

```text
                       Winbond W25X40 (SOIC-8, top view)
                              ┌──────────┐
   PA4  (S_CS)   ─────────── 1│/CS    VCC│8 ─── 3.3V (from target board)
   PA6  (S_MISO) ─────────── 2│DO   /HOLD│7 ─── 3.3V (on target board)
                 (on target) 3│/WP    CLK│6 ─────────── PA5 (S_SCK)
   GND  ──────────────────── 4│GND     DI│5 ─────────── PA7 (S_MOSI)
                              └──────────┘

   PB10 (TARGET_RST_N, Open-Drain) ──────► Target MCU/SoC RESET pin
   GND  (Blue Pill)                ──────► Target board common GND
```

> **Important hardware notes:**
> - **3.3 V logic only:** The Blue Pill runs at 3.3 V (directly compatible with 3.3 V chips such as `W25X40` and `W25QxxJV`). Use level shifters for 1.8 V flash parts.
> - **Do NOT tie 3.3 V rails together** between the Blue Pill and the target board—connect **GND** only. Keep the target board powered on during flashing so the flash is powered normally without back-powering the target while `PB10` holds the target MCU in reset.
> - **Keep wires short with a solid GND return:** At multi-MHz SPI speeds, long jumper wires introduce crosstalk and ringing on `CS` and `SCK`.
> - If your target MCU does *not* tri-state its SPI pins while held in reset, insert `330 Ω–470 Ω` series resistors between the target MCU and the flash, or add a fast FET bus switch (`74CB3Q3257`) driven by `PB0` (`MUX_SEL`) and `PB1` (`/MUX_OE`).

### Optional Blue Pill Jumpers (Simultaneous `MISO` Sniffing)

The sniffer uses `SPI1` (`DMA1_Ch2`) to capture `MOSI` (commands and addresses) and `SPI2` (`DMA1_Ch4`) to capture `MISO` (flash responses) simultaneously up to **18 MHz**:

| Short Jumper on Blue Pill | Signal |
| :--- | :--- |
| `PB12` ↔ `PA4` | `S_CS` → `SPI2_NSS` |
| `PB13` ↔ `PA5` | `S_SCK` → `SPI2_SCK` |
| `PB15` ↔ `PA6` | `S_MISO` → `SPI2_MOSI` *(data input in Slave RX-Only mode)* |

*(Without these 3 jumpers, the sniffer still captures and decodes all `MOSI` commands, addresses, and transfer lengths—only `MISO` response bytes are omitted.)*

### Full Pinout

| Blue Pill Pin | Signal | Mode A (Target / Sniffer) | Mode B (Programmer) |
| :--- | :--- | :--- | :--- |
| `PA11`, `PA12` | USB D-, D+ | USB FS Dual CDC (`PA12` re-enumeration pulse on boot) | USB FS Dual CDC |
| `PA13`, `PA14` | SWDIO, SWCLK | Free for ST-Link debug/flash | Free for ST-Link debug/flash |
| `PC13` | Onboard LED | Slow heartbeat / fast blink on SPI activity | Solid ON |
| `PB10` | `TARGET_RST_N` | Open-Drain released (Hi-Z) | Open-Drain pulled LOW (target in Reset) |
| `PA4` | `S_CS` | `SPI1_NSS` + `EXTI4` (Input Float) | GPIO Push-Pull CS |
| `PA5` | `S_SCK` | `SPI1_SCK` (Input Float) | `SPI1_SCK` (AF Push-Pull) |
| `PA6` | `S_MISO` | Input Float | `SPI1_MISO` (Input Float) |
| `PA7` | `S_MOSI` | `SPI1_MOSI` (Input Float) | `SPI1_MOSI` (AF Push-Pull) |
| `PB12/PB13/PB15` | `SPI2` MISO Sniff | Input Float (Slave RX-Only + `DMA1_Ch4`) | Input Float |
| `PB0`, `PB1` | `MUX_SEL`, `/MUX_OE` | `SEL=0`, `/OE=0` *(optional external MUX)* | `SEL=1`, `/OE=0` |

### Status LED (`PC13`)

| Pattern | State |
| :--- | :--- |
| Slow heartbeat (100 ms / 1 s) | Mode A (Target running, sniffer idle) |
| Fast blink (50 ms) | Mode A with recent SPI bus activity |
| Solid ON | Mode B (Programmer `serprog` active, target held in Reset) |
| Double blink / 1 s | Mode OFF (SPI Hi-Z + target held in Reset) |

---

## Building & Flashing the Blue Pill

Requires [PlatformIO](https://platformio.org/) and an ST-Link (or compatible SWD programmer):

```bash
# Build firmware
pio run

# Flash Blue Pill via ST-Link
pio run -t upload
```

Verify that both USB CDC ports enumerated on Linux:

```bash
./tools/spitap.py ports
```

---

## Daily Workflow

### 1. Control Console & Live Sniffer (`/dev/ttyACM0`)

```bash
./tools/spitap.py monitor
# (or any serial terminal: picocom /dev/ttyACM0, tio /dev/ttyACM0, etc.)
```

| Command | Description |
| :--- | :--- |
| `status` | Show active mode, `TARGET_RST` state, SPI frequency, config status, and counters (`txns`, `dropped`, `resync`, `serprog`) |
| `mux a \| b \| off` | Manually switch between Target (`a`), Programmer (`b`), and safe Hi-Z park (`off`) |
| `auto on \| off` | Enable/disable automatic `A ↔ B` switching when `flashrom` runs on `/dev/ttyACM1` (default: `on`) |
| `debug on \| off` | Toggle verbose `[SERPROG]` event notifications on `/dev/ttyACM0` (default: `on`) |
| `flash probe` | Temporarily switch to Mode B, read JEDEC ID + Status Register 1, and return to Mode A |
| `flash id` | Read JEDEC ID + Status Register 1 while in Mode B |
| `rst hold \| release \| pulse [ms]` | Manually control `TARGET_RST` (`PB10`) |
| `rst delay <ms>` | Settle delay after asserting `RESET` before driving the SPI bus (default: `15 ms`) |
| `rst pol low \| high` | Target reset polarity (`low` Open-Drain default; `high` Push-Pull) |
| `sniff on \| off` | Enable or disable the passive SPI sniffer in Mode A |
| `sniff fmt decode \| raw \| quiet` | Output format: decoded JEDEC opcodes, raw hex dump, or counters-only |
| `sniff spi 0 \| 3` | Sniffer SPI clock mode (`0` = CPOL0/CPHA0, `3` = CPOL1/CPHA1) |
| `sniff rdsr on \| off` | Filter out repetitive `0x05 RDSR` status polling noise |
| `sniff stats \| clear` | Print or reset sniffer statistics and queue |
| `freq <hz>` | Set default `SPI1` Master clock (`281250`..`18000000` Hz, default `9000000`) |
| `cfg show \| save \| load \| reset` | View, persist, reload, or factory-reset settings stored in internal Flash (`0x0800FC00`) |
| `cfg boot a \| b \| off` | Choose startup MUX mode applied on power-up (default: `a`) |

### 2. Flashing with `flashrom` (`/dev/ttyACM1`)

Without closing the monitor terminal:

```bash
# Using the zero-dependency Python helper (auto-detects /dev/ttyACM1 by VID:PID):
./tools/spitap.py probe
./tools/spitap.py read backup_w25x40.bin
./tools/spitap.py flash firmware.bin

# Or invoking flashrom directly:
flashrom -p serprog:dev=/dev/ttyACM1:115200,spispeed=9M -c "W25X40" -w firmware.bin
```

---

## Repository Layout

```text
├── platformio.ini          # PlatformIO configuration (bluepill_f103c8 + libopencm3)
├── include/
│   ├── board_pins.h        # Pinout, DMA channels, and EXTI definitions
│   ├── config.h            # Clock constants, buffer sizes, Flash page addr, defaults
│   ├── cfg_store.h         # Wear-leveled CRC32 internal Flash config storage
│   ├── usb_cdc.h           # Dual USB CDC ACM (IAD) driver API
│   ├── mux_ctrl.h          # Mode A/B/OFF state machine & TARGET_RST control
│   ├── spi_master.h        # SPI1 Master driver & JEDEC diagnostic probes
│   ├── spi_sniffer.h       # Dual-SPI passive DMA + EXTI4 sniffer API
│   ├── jedec_decoder.h     # W25X40 / JEDEC SPI NOR Flash decoder
│   ├── serprog.h           # flashrom serprog protocol engine
│   ├── cli.h               # Virtual UART interactive CLI
│   └── systick.h           # 1 ms SysTick timer & PC13 LED helpers
├── src/                    # Bare-metal C implementation
└── tools/
    └── spitap.py           # Zero-dependency Python host helper CLI
```

---

## Troubleshooting

- **`flash probe` returns `FF FF FF` or `00 00 00`:** Check common GND, make sure the target board is powered and held in reset by `PB10`, and try lowering the SPI clock (`freq 2250000`).
- **Bit-shifted or missing frames in the sniffer:** Try `sniff spi 3` (if your target uses SPI Mode 3) and inspect `status`. If `resync` climbs rapidly, the target has ultra-short `CS=HIGH` gaps (< 300 ns) or ringing/crosstalk on `PA4`—shorten jumper wires and strengthen the GND connection.
- **Blue Pill fails to enumerate over USB:** Many generic Blue Pill boards ship with a `10 kΩ` resistor (`R10`) on `PA12` (`USB_DP`) instead of the USB-spec `1.5 kΩ`. Replacing `R10` with `1.5 kΩ` (or paralleling a `1.8 kΩ` resistor) fixes enumeration on strict USB hosts.

---

## AI-Assisted Development

This project—including its firmware architecture, C implementation, Python host helper, and documentation—was built with AI assistance and iterated/verified on real STM32F103C8T6 Blue Pill and Winbond W25X40 hardware.

