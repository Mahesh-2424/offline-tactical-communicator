# Offline Tactical Communicator

Text, SOS and live voice messaging over a private 2.4 GHz radio link, with **no internet and no mobile network**.

A handheld **field unit** (ESP32-S3) and a **base station** (Arduino Uno + PC dashboard) talk to each other using nRF24L01+ radio modules.

> Student project for Embedded Systems, by Mahesh Singh,2026.

<!-- Add a photo or a short demo GIF of the project here:  ![Field unit](images/field_unit.jpg) -->

## Features

- Text messages typed on a 4x4 keypad (phone-style multi-tap), shown on a 2.8" TFT
- Delivery confirmation: acknowledgements, automatic resending (3 retries), duplicate rejection
- One-button **SOS** alert (hold for 1 s) that the base station flashes until acknowledged
- Message priorities: routine, priority, flash
- Presence tracking: a beacon every 5 s; a unit not heard for 16 s shows as OFFLINE; roll call from the base
- **Voice memo** (up to 5 s) and **live push-to-talk** (walkie-talkie), 8 kHz mu-law (64 kbit/s)
- Message history stored in flash (LittleFS), so it survives power loss
- Battery level indicator (18650 cell, voltage divider on the ADC)
- PC dashboard (Python / Tkinter) with message log, SOS alert, node status and voice

## How it works

```
 PC dashboard  <--USB serial-->  Arduino Uno  <--nRF24L01+-->  nRF24L01+  <-->  ESP32-S3 field unit
 (Python)        250 kbaud        (gateway)      2.4 GHz, ch 76                  TFT, keypad, mic, speaker
```

- Every text/control packet is 32 bytes: `NET | TYPE | SRC | DST | SEQ | FLAGS | LEN | payload (0-23) | CRC-16`
- CRC-16/CCITT-FALSE, stop-and-wait ARQ (400 ms timeout, 3 retries)
- Voice packets start with a different marker byte (0xA8 memo, 0xA9 live) and carry 28 bytes of mu-law audio
- Both firmwares use the same `protocol.h`

## Hardware

**Field unit**

| Part | Role |
|---|---|
| ESP32-S3 DevKitC-1 (N16R8) | Controller |
| nRF24L01+ PA/LNA with 5 V adapter | Radio |
| ILI9341 2.8" SPI TFT (14-pin) | Display |
| 4x4 keypad + PCF8574 I2C expander | Input |
| INMP441 I2S microphone | Voice in |
| MAX98357A I2S amplifier + speaker | Voice out |
| 18650 Li-ion cell + MT3608 boost (set to 5.0 V) | Power |
| SOS and PTT buttons, LED + 330 ohm, 2 x 100 k divider + 100 nF | Controls, battery sense |

**Base station:** Arduino Uno, nRF24L01+ PA/LNA with 5 V adapter, USB cable to a PC.

**Pin map (field unit)**

| Function | GPIO |
|---|---|
| TFT CS / DC / RST | 5 / 16 / 17 |
| nRF24 CSN / CE | 4 / 15 |
| SPI MOSI / SCK / MISO (shared) | 11 / 12 / 13 |
| I2C SDA / SCL (PCF8574, 0x20) | 8 / 9 |
| I2S BCLK / WS / mic data / amp data | 40 / 41 / 42 / 14 |
| PTT / SOS / LED / battery sense | 38 / 21 / 47 / 1 |

Base station (Uno): SCK 13, MISO 12, MOSI 11, CSN 10, CE 9, IRQ 2.

Wiring diagrams and the perfboard layout are in [`docs/`](docs/).

**Power notes:** the radio adapter and the amplifier run from 5 V; the TFT, PCF8574 and microphone run from 3.3 V (never connect the microphone to 5 V). Put a 100-470 uF capacitor across the radio adapter supply. Set the MT3608 to 5.0 V with a multimeter **before** connecting the ESP32.

## Build and flash

### Field unit (ESP32-S3)
1. Arduino IDE, board package **esp32 by Espressif 3.x**.
2. Libraries: **RF24** (TMRh20), **Adafruit GFX Library**, **Adafruit ILI9341**.
3. Tools menu: Board *ESP32S3 Dev Module*, Flash Size *16MB*, PSRAM *OPI PSRAM*, Partition Scheme *16M Flash (3MB APP/9.9MB FATFS)*.
4. Open `esp32_field_unit/esp32_field_unit.ino` and upload.
5. First start formats the flash storage. Hold SOS while switching on for 2 s to erase the history.

### Base station (Arduino Uno)
1. Library: **RF24** (TMRh20).
2. Open `base_station/base_station.ino`, select *Arduino Uno*, upload.
3. Do not print anything else to the serial port; the PC expects frames only.

### PC dashboard
```
pip install pyserial numpy sounddevice
python base_gui.py            # choose the Uno's COM port, then Connect
python base_gui.py --demo     # fake data, no hardware needed
```
(`numpy` and `sounddevice` are only needed for voice.)

## Using the field unit

| Key | Action |
|---|---|
| 0-9 | Type (multi-tap) |
| # | Send |
| * | Toggle routine / priority |
| A | Quick messages (ACK, MOVING, HOLD POSITION, NEED HELP, ALL CLEAR, RETURNING) |
| B | Replay the last voice memo |
| C / D | Clear / delete a character |
| SOS (hold 1 s) | Send an SOS alert |
| PTT (hold) | Talk (walkie-talkie); release to listen |

## Tests (no hardware needed)

```
g++ -std=c++17 test_protocol_host.cpp -o tph && ./tph
python test_gui_parser.py
python test_voice_pc.py
python test_delivery_logic.py
```
Run them from the folder that contains the files. They test the protocol, the serial frame parser, the voice codec and the delivery logic on the PC.

## Repository layout

```
esp32_field_unit/   field unit firmware (+ protocol.h)
base_station/       Arduino Uno gateway firmware (+ protocol.h)
base_gui.py         PC dashboard
voice_pc.py         voice helpers (mu-law, record, play)
protocol.h          shared protocol (identical copies in both sketch folders)
test_*, nrf_ping, test_audio, register_demos   test and demo sketches / scripts
docs/               report, connection diagrams, perfboard layout
```

## Status and limitations

- [ ] Radio link tested (text both ways)
- [ ] SOS, roll call, offline detection tested
- [ ] Voice memo and walkie-talkie tested
- [ ] History survives power-off tested
- [ ] Range measured: `[__ m, conditions]`
- [ ] Battery life measured: `[__ h, cell capacity]`

Tick the boxes you have actually tested. Known limits:

- One base station and one field unit
- The radio is half-duplex: the two sides take turns
- **Messages are not encrypted** (AES is planned)
- The nRF24 has no real signal-strength reading (only a strong/weaker flag)
- Range and battery life depend on the antenna, surroundings and supply

## Future work

AES encryption, several field units with time slots or relaying, GPS position reports, microSD storage, a LoRa link for long-range text, sleep modes, a PCB and an enclosure.

## Libraries and credits

[RF24](https://github.com/nRF24/RF24) by TMRh20, [Adafruit GFX](https://github.com/adafruit/Adafruit-GFX-Library) and [Adafruit ILI9341](https://github.com/adafruit/Adafruit_ILI9341), Python `pyserial`, `numpy`, `sounddevice`. Each library keeps its own licence.

## Licence

MIT (see `LICENSE`).

## Author

**[Mahesh Singh]** - [[LinkedIn profile link](https://www.linkedin.com/in/mahesh-singh-994b86327/)]
