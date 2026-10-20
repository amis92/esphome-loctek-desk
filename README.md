# ESPHome LoctekMotion desk

An [ESPHome](https://esphome.io) external component that drives a LoctekMotion
standing-desk control box through its RJ45 serial port: smooth moves to any
height, the handset's presets, the box's height limits, and a set of safety
guards. Built for and tested on an ELZAP desk with a **CB80M2B(IB)-1** control
box and an **HS13B-1** handset (▲ ▼ M 1 2 stand sit), with an ESP32-C6.
Other LoctekMotion boxes (FlexiSpot E5/E7 and friends) use the same protocol.

It grew out of [iMicknl/LoctekMotion_IoT](https://github.com/iMicknl/LoctekMotion_IoT),
whose research made it possible. That package moves the desk until the display
reads the target. This component instead releases the key early by a learned
coast distance, so the box's own soft stop lands on the target.

## What you get

- **Move to any height**, smoothly, in one press: the box ramps up and down by
  itself; the firmware releases the key early so the ramp-down lands on target
  (within ±0.3 cm below 100 cm on the tested desk). Short moves and
  corrections are timed presses from a learned curve; corrections never ping-pong.
- **Cover entity** (0–100 % of the allowed range), **height number** (shows the
  target while moving, the height otherwise), **height sensor**.
- **Presets** 1–4 and **saving** the current height into them; the firmware
  learns where each preset goes.
- **The box's own height limits**: set the lower or upper limit at the current
  height, clear them (HS13B-1 procedures; confirmed by the box's beep).
- **Safety**:
  - never drives outside `min_value`/`max_value`, whatever the box allows;
  - a **guard** stops anyone else's motion (handset, preset) that goes past the
    range, and goes strict ("limits suspect") when the box's limits may be
    gone (after a reset, after clearing them, or after the guard fired);
  - lets go at once when the box's **anti-collision** backs off;
  - a **motor-heat budget** (the box is rated 2 min on / 18 min off) that
    survives reboots and power cuts, and refuses moves that would not fit;
  - refuses moves while the box shows an error (E01...);
  - stops when height readings go stale, the desk stalls or a move takes too long.
- **Diagnostics**: display text, status, last result, learned coast factors,
  frame statistics, optional frame logging.

## Hardware

The box's spare RJ45 port (T-568B colours) to the ESP:

| RJ45 pin | Signal | ESP32-C6 (example) |
|---|---|---|
| 8 | +5 V | 5 V in |
| 7 | GND | GND |
| 6 | box TX | GPIO17 (UART RX) |
| 5 | box RX | GPIO16 (UART TX) |
| 4 | PIN 20 (wake) | GPIO20 |

The tested box idles its TX line at 3.3 V. Check yours: ESP32 pins are not 5 V
tolerant.

The handset and the spare port are separate lines on the CB80M2B: the ESP does
not see the handset's keys, only the box's polls and display frames, which the
box sends to both ports.

## Configuration

```yaml
external_components:
  - source: github://amis92/esphome-loctek-desk@v1.0.0
    components: [loctek_desk]

uart:
  # Optional second UART that listens on the TX pin (counts echoes, shows
  # anything else on that line). Declare it first: the desk UART then becomes
  # UART1 and routes GPIO16 through the GPIO matrix, which keeps working
  # when the pin is shared.
  - id: sense_uart
    baud_rate: 9600
    rx_pin: {number: GPIO16, allow_other_uses: true}
  - id: desk_uart
    baud_rate: 9600
    tx_pin: {number: GPIO16, allow_other_uses: true}
    rx_pin: GPIO17

loctek_desk:
  id: desk
  uart_id: desk_uart
  sense_uart_id: sense_uart   # optional
  wake_pin: GPIO20
  min_value: 70               # the firmware's own range, in cm
  max_value: 115
  duty_limit: 110s            # motor heat budget
  time_id: ha_time            # optional; counts cooling while the ESP was off
  # wake_mode: always         # PIN 20 held high (default) or on_demand
  # tx_mode: answer_polls     # answer each poll like a handset (default) or interval
  # log_frames: false
```

If the sense UART shares the TX pin, enable the pin's input once both UARTs are
set up:

```yaml
esphome:
  on_boot:
    - priority: 600
      then:
        - lambda: gpio_input_enable(GPIO_NUM_16);
```

Entities (all optional):

```yaml
cover:
  - platform: loctek_desk
    name: Desk
number:
  - platform: loctek_desk
    name: Height            # set it to move; step defaults to 0.1
button:
  - platform: loctek_desk
    stop: {name: Stop}
    preset_1: {name: Preset 1}
    preset_2: {name: Preset 2}
    preset_3: {name: Stand}
    preset_4: {name: Sit}
    save_preset_1: {name: Save preset 1}   # ... save_preset_2..4
    wake: {name: Wake display}
    set_lower_limit: {name: Set lower limit here}   # within 5 cm above min_value
    set_upper_limit: {name: Set upper limit here}   # within 5 cm below max_value
    clear_limits: {name: Clear limits}
    trust_limits: {name: Limits checked}            # leave the strict guard mode
sensor:
  - platform: loctek_desk
    height: {name: Height}
    motor_time: {name: Motor heat}          # seconds against duty_limit
    coast_up: {name: Coast up}              # learned factors (diagnostic)
    coast_down: {name: Coast down}
    preset_1_height: {name: Preset 1 height}   # ... preset_2..4_height
binary_sensor:
  - platform: loctek_desk
    moving: {name: Moving}
    limits_suspect: {name: Desk limits suspect}
    duty_cycle: {name: Duty cycle exceeded}
text_sensor:
  - platform: loctek_desk
    display: {name: Display}
    status: {name: Status}   # idle, moving_up, moving_down, to_target, keys, limits_suspect, error
    result: {name: Last move} # reached, near, stopped, limit, stalled, no_height,
                              # timeout, guard, collision, duty_cycle, box_error
```

Lambdas and API actions can call `id(desk).go_to(cm)`, `creep_to(cm)` (small
steps until the display reaches `cm`, for setting limits precisely), `stop()`,
`move_up()`, `move_down()` and `run_action(...)`.

[examples/desk.yaml](examples/desk.yaml) is a complete device config.

## How it works

### Protocol (9600 8N1)

Frames are `9B <len> <type> <payload...> <crc_hi> <crc_lo> 9D`; `len` counts the
bytes after it including `9D`, and the CRC is CRC-16/MODBUS over `len`, `type`
and the payload, sent high byte first. The parser checks length, end byte and
CRC and resyncs on garbage.

| Type | From | Meaning |
|---|---|---|
| `0x02` | handset/ESP | keys held, a 16-bit mask: ▲ `0x0001`, ▼ `0x0002`, 1 `0x0004`, 2 `0x0008`, 3/stand `0x0010`, M `0x0020`, alarm `0x0040`, 4/sit `0x0100` |
| `0x11` | box | poll, ~25/s; a handset answers each with its keys |
| `0x12` | box | the display: three 7-segment bytes, bit 7 = decimal point (0.1 cm below 100 cm, rounded whole cm from 100) |
| `0x13` | box | display off |
| `0x14` | box | beep (e.g. a limit was stored) |
| `0x15` | box | answers our key frames |

### Behaviour measured on the CB80M2B

- Pressing a key: ~0.2 s before it moves, ~1.2 s soft start to ~7.4 cm/s.
- Releasing with "no key" frames (`00 00`): it keeps its speed ~0.2 s, then
  ramps down over a roughly fixed time, so the coast grows about linearly with
  speed (2.4 cm from full speed, 1.3 cm from 3.3 cm/s). Going silent instead
  keeps it driving ~1.2 s longer (the old way of stopping, and its overshoot).
- A key pressed during a preset run cancels it within ~1 cm, and the box then
  ignores that key until it is released.
- Anti-collision: the box stops, backs off a few cm, and ignores the held key.
- Approaching its own limit it brakes over the last ~2.5 cm.
- Driving into the frame's mechanical end stalls the motor: E01.
- The HS13B-1 child lock (hold M 5 s) lives in the handset: the box never sees
  it, and it does not block the ESP.
- Limits (HS13B-1): hold M+1 (lower) / M+2 (upper) ~3 s at the height, M+▼
  clears both; the box beeps (frame `0x14`).

### Motion control

The [motion controller](components/loctek_desk/motion.cpp) holds the key and
releases it when the estimated height plus the predicted coast reaches the
target. The estimate dead-reckons between display steps (with a least-squares
speed over the last 0.4 s and the expected ramp speed during the soft start).
The coast model is scaled by a factor learned per direction from every move.
Moves under 2 cm (4 cm on the whole-cm display) and corrections are presses
timed from a learned curve, distance ≈ gain·(T − 0.15 s)². It never reverses
at speed: a new target the other way first lets the desk stop.

### Tests

The protocol layer, the motion controller and the heat budget have no ESPHome
dependencies and are tested on a PC, the motion controller against a
simulated desk tuned to the measurements above:

```bash
bash tests/run.sh
```

## License

MIT. See [LICENSE](LICENSE).
