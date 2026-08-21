# ESP-NOW Receiver (ESP32-C3)

A low-latency RC receiver built on **ESP-NOW**. It pairs with the [EdgeTX](https://github.com/EdgeTX/EdgeTX) `openx1` transmitter: receives channel data over ESP-NOW, validates it with CRC-16, and outputs standard 1–2 ms servo pulses via the LEDC PWM peripheral.

Target board: **WeAct Studio ESP32-C3 Core Board** (ESP32-C3-MINI-1 module, or any ESP32-C3 with 6 LEDC channels).

## Features

- **ESP-NOW based link** — no Wi-Fi association required; works on a fixed channel
- **Bind memory (4 slots)** — remember up to 4 transmitters in NVS and restore them on reboot; the receiver auto-connects to whichever bound TX is active
- **32 input channels** protocol, mapped to **6 servo PWM outputs** (ESP32-C3 LEDC limit)
- **CRC-16/ARC validation** on every frame, corrupted packets are dropped
- **ACK replies** echoing the sequence index + CRC so the TX can detect link quality
- **RSSI reporting**
- **Link-loss failsafe** (HOLD last values or SET preset values) after 500 ms without valid data
- **CLI + BOOT button** controls
- Built with PlatformIO / ESP-IDF

## Hardware

- WeAct Studio ESP32-C3 Core Board (ESP32-C3-MINI-1 module, 4 MB flash)
- Servo / ESC outputs on GPIO **0 – 5** (LEDC channels 0–5, 50 Hz, 1000–2000 µs)
- BOOT button on GPIO **9** (used for binding, active low)

## Build & Flash

Requires [PlatformIO Core](https://platformio.org/install).

```bash
# Build
platformio run --environment esp32c3_mini

# Flash
platformio run -t upload --environment esp32c3_mini

# Serial monitor
platformio device monitor --environment esp32c3_mini
```

The project also builds with the standalone ESP-IDF toolchain:

```bash
idf.py set-target esp32c3
idf.py build
idf.py -p PORT flash monitor
```

## Usage

### Bind

1. Power the receiver; it starts listening for a bind broadcast on **channel 1** (`RX_BINDING`).
2. Start bind on the TX (EdgeTX openx1 bind). The TX broadcasts a `BIND` packet whose `idx` field carries the working channel.
3. The receiver replies with a `BIND` ack, remembers the TX (up to **4 slots**), and switches to the working channel (`RX_BOUND`).
4. On reboot the remembered pairings are restored; the receiver sweeps the stored channels and auto-connects to whichever bound TX is active.

When the 4 slots are full, binding a new TX forgets the oldest remembered one.

To re-bind:

- **Short press** the BOOT button, or send `b` over the CLI.

To erase the saved pairing:

- **Long press** (2 s) the BOOT button, or send `r` over the CLI. All remembered bindings are erased and the receiver waits for a new bind.

### CLI

Available on the default console (UART0 / native USB):

```
'b' bind          'r' erase bind
's' status        'h' help
```

`status` prints the link state, remembered bindings, packet/CRC/ACK counters, RSSI, and the current servo pulse widths.

## How It Works

```
 TX (openx1)                      RX (this project)
     |  BIND broadcast (ch 1)          |
     | ------------------------------->|  validate, reply BIND, save NVS
     | <-------------------------------|  switch to working channel
     |  DATA @ 20 ms (idx, crc16, ch)  |
     | ------------------------------->|  validate CRC -> update PWM outputs
     | <-------------------------------|  ACK (echo idx + crc)
     |  (no DATA for 500 ms)            |
     |                                 |>  RX_LINK_LOST -> apply failsafe
```

- **Bind** — a `BIND` packet on channel 1 with the working channel in `idx`.
- **Data** — a `DATA` packet on the working channel, sent roughly every 20 ms, carrying up to 32 EdgeTX channel outputs (`-1024..1024`) which are mapped to 1000–2000 µs servo pulses.
- **Link loss** — if no valid `DATA` frame arrives within `LINK_LOSS_MS` (500 ms), the receiver enters `RX_LINK_LOST` and applies the failsafe.

### Protocol (shared with EdgeTX openx1)

Packet layout, bitfields and CRC-16/ARC (`0xA001`) must match the TX exactly (see `src/esprc_protocol.h`, mirroring EdgeTX `esprc_packet.h`):

| Type | Direction | Payload |
|------|-----------|---------|
| `DATA` (0) | TX → RX | `type:4, idx:4, crc16, ch[32]` |
| `TELE` (1) | RX → TX | telemetry (reserved) |
| `BIND` (2) | TX → RX / RX → TX | bind request / reply (`idx` = working channel) |
| `FSAFE` (3) | TX → RX | failsafe preset (reserved) |
| `ACK` (4) | RX → TX | echoes the DATA `idx` + `crc` |

## Configuration

Compile-time options (see the header files):

| Macro | Default | Description |
|-------|---------|-------------|
| `PWM_CHANNEL_COUNT` | `6` | Number of servo outputs (≤ 6 on ESP32-C3) |
| `PWM_CHANNEL_PINS` | `{GPIO0..GPIO5}` | Servo pin list |
| `BIND_BUTTON_GPIO` | `GPIO_NUM_9` | Bind button GPIO |
| `BIND_CH` | `1` | Channel used for bind broadcasts |
| `LINK_LOSS_MS` | `500` | Time without valid data before failsafe |

Pass overrides via `build_flags` in `platformio.ini`, e.g.:

```ini
build_flags =
    -DPWM_CHANNEL_PINS={GPIO_NUM_3, GPIO_NUM_4, GPIO_NUM_5}
```

## Project Structure

```
src/
  main.c             app entry, CLI task, BOOT button task
  espnow_rx.c/.h     ESP-NOW link core: bind, data, ACK, failsafe, state
  esprc_protocol.h   shared packet format + CRC (mirrors EdgeTX openx1)
  pwm_out.c/.h       servo PWM output via LEDC
  storage.c/.h       NVS persistence (bind + failsafe)
```

## License

See repository license.
