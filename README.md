# bluepill-spi-tap

In-circuit SPI Flash programmer (`flashrom serprog`) + passive DMA sniffer para **STM32F103C8T6 (Blue Pill)**.

Firmware bare-metal (`libopencm3` + PlatformIO) para **STM32F103C8T6 (Blue Pill)** pensado para **retrofitting y desarrollo de firmware sobre memorias SPI NOR Flash (ej. Winbond W25X40 / W25Qxx de 3.3 V)** sin tener que sacar el chip del zócalo ni desoldar/desconectar cables en cada iteración.

Combina en una sola Blue Pill y un solo cable USB:
- **Programador `flashrom` (`serprog`) en circuito** hasta 18 MHz, con control automático del pin `RESET` de la placa target.
- **Sniffer SPI pasivo de alta impedancia (Hi-Z)** por DMA (doble buffer ping-pong) con decodificador de comandos JEDEC/W25X40 en tiempo real.
- **Controlador de bus / MUX lógico** (`A` = Target + Sniffer, `B` = Programador `serprog`, `OFF` = parqueo Hi-Z), con salidas opcionales `MUX_SEL`/`/MUX_OE` listas por si se agrega un bus-switch externo (`74CB3Q3257`).

---

## Arquitectura (Dual USB CDC ACM)

La Blue Pill se enumera como un **dispositivo compuesto USB con dos puertos serie virtuales simultáneos** (IAD):

| Puerto Linux | Interfaz USB | Función |
| :--- | :---: | :--- |
| **`/dev/ttyACM0`** | `0` | **Consola CLI + Monitor/Sniffer SPI en vivo** (decodificador JEDEC/W25X40) |
| **`/dev/ttyACM1`** | `2` | **Programador `flashrom` (`serprog`)** binario dedicado |

Podés dejar abierto `/dev/ttyACM0` todo el tiempo monitoreando el bus mientras corrés `flashrom` por `/dev/ttyACM1`:
1. Al iniciar `flashrom`, la Blue Pill detiene el sniffer, mantiene `TARGET_RST_N` en bajo, espera el tiempo de *settle* y toma `SPI1` como Master.
2. Flashea / lee / verifica la flash mediante `O_SPIOP` en streaming (sin límite de tamaño por RAM).
3. Al terminar `flashrom` (o incluso si lo cortás con `Ctrl+C`), pasa todos los pines SPI a **Hi-Z**, rearma el sniffer **antes** de soltar el `RESET`, y libera la placa target para capturar la secuencia de arranque desde `0x000000`.

---

## Cableado

### Conexión principal (sin IC MUX externo)

```text
                       Winbond W25X40 (SOIC-8, vista superior)
                              ┌──────────┐
   PA4  (S_CS)   ─────────── 1│/CS    VCC│8 ─── 3.3V (de la placa target)
   PA6  (S_MISO) ─────────── 2│DO   /HOLD│7 ─── 3.3V (en placa target)
                 (en target) 3│/WP    CLK│6 ─────────── PA5 (S_SCK)
   GND  ──────────────────── 4│GND     DI│5 ─────────── PA7 (S_MOSI)
                              └──────────┘

   PB10 (TARGET_RST_N, Open-Drain) ──────► Pin RESET del MCU/SoC de la placa target
   GND  (Blue Pill)                ──────► GND común de la placa target
```

> **Notas importantes de hardware:**
> - **Solo 3.3 V:** la Blue Pill trabaja a 3.3 V (compatible directo con W25X40 / W25QxxJV). Para memorias de 1.8 V se requieren level shifters.
> - **No unir los 3.3 V** de la Blue Pill con los 3.3 V de la placa target (compartir únicamente **GND**). Mantené la placa target encendida durante el flasheo para que la flash quede alimentada por su propia fuente sin *back-powering*, mientras `PB10` mantiene el MCU target en Reset.
> - **Cables cortos y buen GND:** a varios MHz, cables largos agregan crosstalk/ringing en `CS` y `SCK`.
> - Si tu placa target *no* libera el bus SPI en Reset, podés intercalar resistencias serie de `330 Ω–470 Ω` entre el MCU target y la flash, o agregar un bus-switch rápido (`74CB3Q3257`) controlado por `PB0` (`MUX_SEL`) y `PB1` (`/MUX_OE`).

### Jumpers opcionales en la Blue Pill (captura simultánea de `MISO`)

El sniffer usa `SPI1` (`DMA1_Ch2`) para capturar `MOSI` (comandos y direcciones) y `SPI2` (`DMA1_Ch4`) para capturar `MISO` (datos leídos de la flash) en simultáneo hasta **18 MHz**:

| Puente corto en la Blue Pill | Señal |
| :--- | :--- |
| `PB12` ↔ `PA4` | `S_CS` → `SPI2_NSS` |
| `PB13` ↔ `PA5` | `S_SCK` → `SPI2_SCK` |
| `PB15` ↔ `PA6` | `S_MISO` → `SPI2_MOSI` *(entrada de datos en modo Slave RX-Only)* |

*(Sin estos 3 puentes el sniffer sigue funcionando y decodifica todos los opcodes/direcciones en `MOSI`, simplemente sin mostrar el payload de respuesta en `MISO`.)*

### Mapa completo de pines

| Pin Blue Pill | Señal | Modo A (Target / Sniffer) | Modo B (Programador) |
| :--- | :--- | :--- | :--- |
| `PA11`, `PA12` | USB D-, D+ | USB FS Dual CDC (pulso de re-enumeración en `PA12`) | USB FS Dual CDC |
| `PA13`, `PA14` | SWDIO, SWCLK | Libres para ST-Link | Libres para ST-Link |
| `PC13` | LED onboard | Latido lento / parpadeo rápido con tráfico SPI | Encendido fijo |
| `PB10` | `TARGET_RST_N` | Open-Drain liberado (Hi-Z) | Open-Drain a GND (target en Reset) |
| `PA4` | `S_CS` | `SPI1_NSS` + `EXTI4` (Input Float) | GPIO Push-Pull CS |
| `PA5` | `S_SCK` | `SPI1_SCK` (Input Float) | `SPI1_SCK` (AF Push-Pull) |
| `PA6` | `S_MISO` | Input Float | `SPI1_MISO` (Input Float) |
| `PA7` | `S_MOSI` | `SPI1_MOSI` (Input Float) | `SPI1_MOSI` (AF Push-Pull) |
| `PB12/PB13/PB15` | `SPI2` Sniff MISO | Input Float (Slave RX-Only + `DMA1_Ch4`) | Input Float |
| `PB0`, `PB1` | `MUX_SEL`, `/MUX_OE` | `SEL=0`, `/OE=0` *(opcional para IC externo)* | `SEL=1`, `/OE=0` |

### Indicador LED (`PC13`)

| Patrón | Estado |
| :--- | :--- |
| Latido lento (100 ms / 1 s) | Modo A (Target corriendo, sniffer en espera) |
| Parpadeo rápido (50 ms) | Modo A con actividad SPI reciente |
| Encendido fijo | Modo B (Programador `serprog` activo, target en Reset) |
| Doble destello / 1 s | Modo OFF (bus Hi-Z + target en Reset) |

---

## Compilación y flasheo de la Blue Pill

Requiere [PlatformIO](https://platformio.org/) y un ST-Link (o adaptador compatible):

```bash
# Compilar
pio run

# Flashear por ST-Link
pio run -t upload
```

Verificá que Linux haya enumerado ambos puertos:

```bash
./tools/spitap.py ports
```

---

## Uso diario

### 1. Monitor y consola de control (`/dev/ttyACM0`)

```bash
./tools/spitap.py monitor
# (o cualquier terminal serie: picocom /dev/ttyACM0, tio /dev/ttyACM0, etc.)
```

| Comando | Descripción |
| :--- | :--- |
| `status` | Muestra modo activo, estado de `TARGET_RST`, frecuencia SPI y estadísticas (`txns`, `dropped`, `resync`, `serprog`) |
| `mux a \| b \| off` | Conmutación manual entre Target (`a`), Programador (`b`) y parqueo Hi-Z (`off`) |
| `auto on \| off` | Activa/desactiva cambio automático `A ↔ B` cuando corre `flashrom` en `/dev/ttyACM1` (default: `on`) |
| `flash probe` | Toma temporalmente Bus B, lee JEDEC ID + Status Register 1 y vuelve a A (ideal para chequear cableado) |
| `flash id` | Lee JEDEC ID + Status Register 1 estando en Modo B |
| `rst hold \| release \| pulse [ms]` | Control manual de `TARGET_RST` (`PB10`) |
| `rst delay <ms>` | Tiempo de espera tras bajar `RESET` antes de tomar el bus SPI (default: `15 ms`) |
| `rst pol low \| high` | Polaridad del pin de reset (`low` Open-Drain por defecto; `high` Push-Pull) |
| `sniff on \| off` | Habilita o deshabilita el sniffer pasivo en Modo A |
| `sniff fmt decode \| raw \| quiet` | Formato de salida: decodificado JEDEC, hexdump crudo, o solo contadores |
| `sniff spi 0 \| 3` | Modo SPI del sniffer (`0` = CPOL0/CPHA0, `3` = CPOL1/CPHA1) |
| `sniff rdsr on \| off` | Oculta el polling repetitivo `0x05 RDSR` para limpiar el log |
| `sniff stats \| clear` | Muestra o resetea contadores y cola del sniffer |
| `freq <hz>` | Frecuencia por defecto de `SPI1` Master (`281250`..`18000000` Hz, default `9000000`) |

### 2. Flashear con `flashrom` (`/dev/ttyACM1`)

Sin cerrar el monitor de la otra terminal:

```bash
# Usando el helper Python (autodetecta /dev/ttyACM1 por VID:PID):
./tools/spitap.py probe
./tools/spitap.py read backup_w25x40.bin
./tools/spitap.py flash nuevo_firmware.bin

# O directo con flashrom:
flashrom -p serprog:dev=/dev/ttyACM1:115200,spispeed=9M -c "W25X40" -w nuevo_firmware.bin
```

---

## Estructura del repositorio

```text
├── platformio.ini          # Configuración PlatformIO (bluepill_f103c8 + libopencm3)
├── include/
│   ├── board_pins.h        # Mapa de pines, DMA y EXTI
│   ├── config.h            # Constantes de reloj, buffers y defaults
│   ├── usb_cdc.h           # Driver Dual USB CDC ACM (IAD)
│   ├── mux_ctrl.h          # Máquina de estados A/B/OFF y control de TARGET_RST
│   ├── spi_master.h        # Driver SPI1 Master + sondas JEDEC
│   ├── spi_sniffer.h       # Sniffer pasivo dual-SPI por DMA + EXTI4
│   ├── jedec_decoder.h     # Decodificador de comandos W25X40 / JEDEC NOR Flash
│   ├── serprog.h           # Protocolo flashrom serprog
│   ├── cli.h               # Consola interactiva Virtual UART
│   └── systick.h           # Timer 1 ms y control LED PC13
├── src/                    # Implementaciones C bare-metal
└── tools/
    └── spitap.py           # Helper CLI en Python (sin dependencias externas)
```

---

## Solución de problemas

- **`flash probe` devuelve `FF FF FF` o `00 00 00`:** revisá GND común, alimentación de la placa target, que `PB10` esté manteniendo al target en Reset y probá bajar la velocidad (`freq 2250000`).
- **Tramas raras o desplazadas en el sniffer:** probá `sniff spi 3` (si tu target usa SPI Modo 3) y mirá `status`: si `resync` sube rápido, hay pulsos `CS=HIGH` muy cortos (< 300 ns) o ringing/crosstalk en `PA4` (acortá los cables y reforzá el GND).
- **La Blue Pill no enumera por USB:** algunas placas Blue Pill genéricas traen una resistencia `R10` de `10 kΩ` en `PA12` (`USB_DP`) en lugar de `1.5 kΩ`; reemplazarla (o poner una `1.8 kΩ` en paralelo) suele resolver problemas de enumeración en PCs exigentes.
