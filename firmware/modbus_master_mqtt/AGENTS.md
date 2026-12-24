# AGENTS.md — modbus_master_mqtt

> Context file for AI coding agents (opencode, Cursor, Claude Code, etc.).
> Read this before editing. Keep it short; prefer references to code over copies.
>
> **Last verified:** 2026-12-15
> **Scope:** this folder only (`firmware/modbus_master_mqtt`). Other firmware
> variants in the repo are out of scope.

---

## 1. What this project is

ESP32 firmware that reads a three-phase power meter over **Modbus RTU** and
publishes measurements as **Sparkplug B** messages over **MQTT** (protobuf via
**nanopb**).

```
Modbus RTU (RS485, Serial2)  ->  MeasureFrame  ->  queue  ->  Sparkplug B  ->  MQTT broker
```

- Board: `ttgo-lora32-v21` (ESP32, 4 MB flash). The LoRa radio is **not used**.
- Framework: Arduino on ESP-IDF (`framework = arduino`).
- Modbus library: eModbus (`ModbusClientRTU`), pinned to tag `v1.7.4.stable`.
- Protobuf: nanopb 0.4.92. Generated files are committed; do not edit them.
- Toolchain: `platform = espressif32@7.1.3` (pinned).
- Current build size: ~942 KB (`firmware.bin` = 942,189 bytes), fits the default partition.

Source of truth for configuration is the `include/*Config.h` headers, not this
file. If a value here disagrees with code, the code wins — and this file is stale.

---

## 2. Read / ignore

**Read first (small, high-signal):**

1. `platformio.ini` — target, libraries, monitor speed.
2. `include/DeviceProfile.h` + `include/devices/*.h` — active device profile,
   Modbus blocks/signals, Sparkplug metrics. `include/DevicesConfig.h` selects
   the active profile and builds `kDevices[]`.
3. `include/ModbusConfig.h` — RS485 bus params, decode helpers, poll interval.
4. `include/SparkplugConfig.h` — datatypes, aliases, limits.
5. `src/main.cpp` — tasks, state machine, queue, publish flow.
6. `src/SparkplugB.cpp` — topics, bdSeq, birth/death/data encode/decode.
7. For Modbus register maps or device specs: `docs/modbus-devices/README.md`
   (shared across subprojects; for the active profile start with
   `docs/modbus-devices/sdm630mct/modbus-rtu.md` and `notas-fuente.md`).

**Ignore unless the task requires it:**

- `.pio/`, `.venv/`, `__pycache__/`, `*.pyc`
- `tools/sparkplug/python/sparkplug_b_pb2.py` (generated)
- `docs/` at repo root (large Doxygen dump), **except** `docs/modbus-devices/`
  (shared Modbus device references; read when working on Modbus devices/profiles)
- `archive/` at repo root (legacy versions)
- `PRESENTACION_SPARKPLUG.md` was removed; do not look for it
- `src/sparkplug_b.pb.c` and `include/sparkplug_b.pb.h` (nanopb-generated)

---

## 3. Build / flash / monitor

`pio` is **not on PATH** on this machine. Use the full path:

```powershell
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"

& $pio run                 # build
& $pio run -t upload       # flash
& $pio device monitor      # serial monitor
& $pio run -t clean        # clean
& $pio test -e native      # host tests (Unity)
```

`Serial.begin(115200)` and `monitor_speed = 115200` are aligned. The build uses
`-Wall -Wextra` on project sources (`build_src_flags`) and
`monitor_filters = esp32_exception_decoder, time`.

Native host tests cover the Modbus decode helpers. On this machine the host
`gcc`/`g++` live in `C:\msys64\mingw64\bin`; add that folder to `PATH` if the
test command cannot find them. There is no CI.

First-time setup: copy `include/netconfig.example.h` to `include/netconfig.h`
and fill in the local WiFi/MQTT values. `netconfig.h` is gitignored.

---

## 4. Architecture and task ownership

### Tasks

| Task | Core | Priority | Stack | Responsibility |
|---|---:|---:|---:|---|
| `mainPollingTask` (`"MainPoll"`) | 0 | 3 | 8192 | Modbus polling, decoding, `MeasureFrame` production |
| `tareaRed` (`"NetTask"`) | 1 | 5 | 12288 | WiFi/MQTT lifecycle, Sparkplug birth/data, queue consumer |
| Arduino `loopTask` | 1 | 1 | default | Only `vTaskDelay(1000)`; does nothing |
| esp-mqtt event task | IDF | IDF | 8192 | Runs MQTT callbacks (`onConnect`, `onMessage`, ...) |

Both application tasks are subscribed to the framework TWDT (5 s, panic).
`MainPoll` feeds after every Modbus block and during the chunked 30 s wait;
`NetTask` feeds every loop and around MQTT API calls. MQTT
`network_timeout_ms` is 2 s to stay below the TWDT.

WiFi reconnection is owned only by the Arduino/ESP32 stack
(`WiFi.setAutoReconnect(true)`); `tareaRed` observes `g_wifiReady` and never
calls `WiFi.begin()` again.

### Resource ownership (do not violate)

| Resource | Owner | Notes |
|---|---|---|
| Modbus bus / `ModbusClientRTU` | `mainPollingTask` only | `syncRequest` is blocking; no mutex because only this task reads |
| MQTT client (`publish`, `subscribe`, `connect`, `setWill`) | `tareaRed` only | Callbacks run in the esp-mqtt task |
| Sparkplug encode state (`g_payload`, `g_txBuf`, `g_seq`) | `tareaRed` only | Never encode from another task |
| NCMD decode (`g_cmdPayload`) | esp-mqtt task | Only `handleCommand` |
| `bdSeq` + NVS | `tareaRed` (`prepareDeath` + persist after NBIRTH) | One NVS write per successful session |
| WiFi/MQTT state flags | event/callback tasks write, `tareaRed` reads | `std::atomic` |
| `queueMqtt` | producer `MainPoll`, consumer `NetTask` | 16 frames (`2 * kMaxDevices`); on overflow, normal frames are dropped and `cycleEnd` evicts the oldest |
| Device birth state (`deviceBirthDone`, `deviceOnline`) | `tareaRed` only | Per-device; reset on new session/rebirth |
| Serial log (`logPrintf`) | any task | Serialized by mutex; not ISR-safe |
| Actuators | none | Telemetry only; no control loop |

### Data flow

1. `setup()` initializes Serial, Modbus UART, queue, Sparkplug topics/NTP, WiFi,
   MQTT transport, then creates both tasks.
2. `mainPollingTask` iterates devices -> blocks -> `modbus_api_read_registers()`.
   Each `ModbusSignal::decode()` writes into a per-device `SensorAcc`.
3. It builds one `MeasureFrame` per device, marks the last one `cycleEnd`, and
   sends it to `queueMqtt` without blocking. If full, normal frames are dropped;
   a `cycleEnd` frame evicts the oldest frame.
4. `tareaRed` drives WiFi/MQTT reconnection with backoff, waits for NTP before
   connecting, subscribes NCMD, publishes NBIRTH once, then publishes each
   DBIRTH independently (failed DBIRTHs retry every 2 s without a new NBIRTH).
5. Per frame: DDEATH after `SPB_DEVICE_DEATH_CYCLES`, DBIRTH on recovery, DDATA
   when online, NDATA on `cycleEnd`.
6. NCMD `Node Control/Rebirth` is decoded in the MQTT task, debounced, and sets
   an atomic flag; `tareaRed` republishes birth.

```
mainPollingTask (core 0)                       tareaRed (core 1)
  for each device                                WiFi / MQTT state machine
    for each block: syncRequest()                subscribe NCMD
    decode signals -> SensorAcc                  wait NTP -> NBIRTH + DBIRTH
    build MeasureFrame --xQueueSend--> [queue] --xQueueReceive--> DDEATH/DBIRTH
                                                                 DDATA + NDATA
```

---

## 5. Modbus model

Types live in `include/DevicesTypes.h`; each test-device profile keeps its
blocks/signals/metrics in `include/devices/<Nombre>.h`, selected by
`ACTIVE_DEVICE_PROFILE` in `include/DeviceProfile.h`. `include/DevicesConfig.h`
builds `kDevices[]` from the active profile (`SDM630` is active right now;
`TRIFASICO` profile remains available in `include/devices/MedidorTrifasico.h`):

- `ModbusBlock` = one contiguous register read (function code + start + count).
- `ModbusSignal` = one decoded value (sensor type + channel + block index +
  decode function pointer).
- `SpbMetricDef` = one Sparkplug metric (sensor type + channel + datatype +
  alias offset + name).
- `DeviceConfig` = one slave: id, slave address, alias base, timeout, arrays.
- `kDevices[]` is the active device table. Adding a meter = adding an entry (or
  another profile header).

Bus parameters (`include/ModbusConfig.h`):

| Parameter | Value |
|---|---|
| UART | `Serial2`, RX `13`, TX `12` |
| Baud / mode | 9600, `SERIAL_8N1` |
| Default timeout | 500 ms (`MODBUS_DEFAULT_TIMEOUT_MS`) |
| Block gap | 10 ms (`MODBUS_BLOCK_GAP_MS`) |
| Poll interval | 30000 ms (`POLL_INTERVAL_MS`) |
| DE/RE pin | `-1` (auto-direction transceiver) |

Worst-case scan: TRIFASICO one 4-block device = 4\*500 + 3\*10 = **~2.03 s**
(8 devices ~16.3 s); SDM630 one 7-block device = 7\*500 + 6\*10 = **~3.56 s**
(8 devices ~28.5 s). Both below `POLL_INTERVAL_MS`.

Decode helpers: `mb_u16`, `mb_i32`, `mb_byte`, `mb_f32_be`
(`include/ModbusDecode.h`, pure C++ and host-tested). TRIFASICO sends **pure
little-endian** scaled integers (low byte / low word first). SDM630MCT sends
**big-endian IEEE-754 floats** (MSB register first, high byte first). Bounds
guards return 0 instead of reading out of range.

Modbus exception responses are reported with `err=3` (`ERROR_EXCEPTION`) and
`exception_code` set to the raw Modbus code (0x01..0x0B). eModbus `getError()`
already strips the 0x80 bit from the function code.

Current active device (profile `SDM630`, `include/devices/Sdm630Mct.h`, selected
in `include/DeviceProfile.h`): `sdm630_1`, slave `1`, alias base `10`, 7 blocks,
12 Sparkplug metrics, big-endian floats via `mb_f32_be`. Profile `TRIFASICO`
(`include/devices/MedidorTrifasico.h`): `medidor_trifasico_1`, slave `1`, alias
base `10`, 4 blocks, 17 Sparkplug metrics.

> **Hardware note:** the RS485 transceiver is auto-direction; `deRePin = -1` and
> no DE/RE GPIO is driven. TX is GPIO12 (MTDI strapping): verify reliable cold
> boot. RX is GPIO13, which is `SD_CS` on `ttgo-lora32-v21new`: do not use an SD
> card. P1-04 stays open until the cold-boot and 24 h bus tests are done.

---

## 6. Sparkplug B invariants

Topics: `spBv1.0/{group}/{message}/{edgeNode}[/{device}]`.

| Message | QoS | Retain | Notes |
|---|---:|---|---|
| NBIRTH | 1 | no | `seq = 0`, must include `bdSeq` and `Node Control/Rebirth=false` |
| DBIRTH | 1 | no | name + alias + datatype + timestamp + value |
| NDATA | 0 | no | alias + timestamp + value only (no name/datatype) |
| DDATA | 0 | no | alias + timestamp + value only |
| NDEATH | 1 (LWT) | no | `bdSeq` only, **no** `seq` |
| DDEATH | 0 | no | no metrics, includes `seq` |

QoS policy constants live in `include/SparkplugConfig.h` (`SPB_QOS_BIRTH=1`,
`SPB_QOS_DATA=0`, `SPB_QOS_DDEATH=0`, `SPB_QOS_NDEATH=1`). QoS 1 is broker-level
at-least-once delivery: the broker sends PUBACK and esp-mqtt retries while the
connection is active. Duplicates are possible; consumers dedupe by
`bdSeq`/`seq`. The firmware marks birth as done when queued, not on PUBACK; a
reconnect republishes birth. To observe QoS 1, subscribe with QoS 1; a QoS 0
subscription receives the message downgraded to QoS 0.

Rules enforced by the code:

- Aliases are **unique across the whole edge node**: node aliases `1..6`,
  device aliases start at `aliasBase` (`10..26` today).
- `bdSeq` increments on every new MQTT CONNECT in RAM; it is persisted in NVS
  namespace `spb`, key `bdseq`, only after a successful NBIRTH.
- `seq` is shared by the whole edge node and resets to 0 on NBIRTH.
- Timestamps are **UTC epoch ms**; nothing is published until NTP is ready
  (`time(nullptr) > 1700000000`).
- MQTT CONNECT is gated on `spb::timeReady()`, so the LWT/NDEATH is always built
  with a valid timestamp. Without NTP the node logs the wait and never connects.
- NBIRTH is published once per MQTT session. Each DBIRTH is tracked per device;
  a failed DBIRTH is retried without re-sending NBIRTH. Rebirth and reconnect
  reset all device birth state.
- A DBIRTH timestamp is `spb::nowMs()` (publishing time, never older than
  NBIRTH). The retry passes `lastFrames[d]` only when the device is healthy
  (`failStreak == 0`); otherwise DBIRTH carries null metrics and leaves
  `deviceOnline = false`.
- Node health (`Modbus_ScanOK`) starts as `false` until the first polling cycle
  completes; `g_lastCycleOk` is written by `mainPollingTask` and read by `tareaRed`.
- `SPB_MAX_METRICS = 24` **must** match `tools/sparkplug/sparkplug_b.options`.
- `SPB_MAX_PAYLOAD_BYTES = 1536`; MQTT buffers are 2048.

Identity is in `include/netconfig.h` (local, gitignored; copy it from
`include/netconfig.example.h`). The LAN profile is MQTT anonymous, plain TCP
1883, **no TLS**, which is acceptable only on a trusted LAN. Outside it, use
MQTT over TLS (typically 8883) with credentials and ACLs. `MqttTransport`
supports TLS via `TlsConfig`, but `mqtt_setup()` does not wire it yet. Never
commit real credentials or the local broker address.

---

## 7. How to extend

**Switch test device:** edit `ACTIVE_DEVICE_PROFILE` in `include/DeviceProfile.h`;
all profile headers in `include/devices/` are kept in-tree.

**Add a block:** append to the active profile's blocks array and bump `blockCount`.

**Add a signal:** append to the profile's signals array; set `blockIndex`,
`sensorType`, `channel`, and a decode lambda. Reuse
`mb_u16`/`mb_i32`/`mb_byte`/`mb_f32_be`.

**Add a published metric:** append to the profile's metrics array with a unique
`offset`; `alias = device.aliasBase + offset`. Reserve contiguous alias ranges
per device.

**Add a device:** add a profile header in `include/devices/` with a unique
`deviceId`, `slaveId`, and an `aliasBase` above the previous device's range,
then select/include it from `DevicesConfig.h`. Keep
`static_assert(kDeviceCount <= kMaxDevices)`.

**Change poll rate:** `POLL_INTERVAL_MS` in `include/ModbusConfig.h`.

After changing any of the above, update this file if the invariants changed.

---

## 8. Conventions

- C++11/Arduino style, 4-space indentation, `camelCase` functions,
  `PascalCase` types, `g_` prefix for globals, `k` prefix for constants.
- Logging: use `LOG_E/W/I/D` from `include/Log.h` (`LOG_LEVEL` 0..4). `logPrintf()`
  serializes complete lines across tasks with a mutex and one `Serial.write()`.
  Do not add raw `Serial.printf` for logs, and never log from an ISR.
- User-facing documentation and code comments are mostly **Spanish**; this
  context file and `AUDIT.md` are **English** for agent efficiency.
- Configuration is declarative in headers; avoid hardcoding pins/addresses in
  `.cpp`.
- Do not add dynamic allocation (`new`/`malloc`) in tasks without a documented
  bound. Prefer static buffers.
- Keep ISR-free design: no work belongs in interrupts here.
- Do not edit generated files: `src/sparkplug_b.pb.c`, `include/sparkplug_b.pb.h`,
  `tools/sparkplug/python/sparkplug_b_pb2.py`.

---

## 9. Known limitations / gotchas

See `AUDIT.md` for evidence, priority, and acceptance criteria. Highlights:

- MQTT is plain TCP 1883, anonymous, no TLS; only acceptable on a trusted LAN.
- NBIRTH requires valid UTC time. On an isolated LAN, set `SPB_NTP1`/`SPB_NTP2`
  in `netconfig.h` to a local NTP server (UDP 123); without NTP the node does
  not connect or publish.
- Modbus reads are synchronous with a 500 ms timeout -> up to ~2 s per offline
  device per cycle (8 devices ~16.3 s, still below the 30 s poll interval).
- Both tasks are subscribed to the 5 s TWDT; stack high-water is logged every
  60 s (`STACK_LOG_INTERVAL_MS`).
- Auto-direction transceiver (`deRePin = -1`); GPIO12 strapping and GPIO13
  (`SD_CS`) still need the P1-04 cold-boot/24 h bus verification.


---

## 10. Troubleshooting

| Symptom | Likely cause |
|---|---|
| No Sparkplug messages at all | NTP not synced (node does not connect until NTP), or MQTT not connected, or birth not done |
| Garbage on serial monitor | Wrong `monitor_speed` (must be 115200) |
| Device never appears | Wrong slave id / wiring / DE-RE / timeout too short |
| DDEATH every ~90 s | Device offline for 3 consecutive cycles |
| Rebirth ignored | NCMD not subscribed yet, wrong alias/name, or debounce window |
| Broker rejects connection | Wrong host/port, client id collision, anonymous auth disabled |
| Node reboots when bus is noisy | GPIO12 strapping, brownout, or missing watchdog/recovery |
| Reboot every ~5 s, `Reset reason: 6` | A task stopped feeding the TWDT; check blocking calls |

---

## 11. Verification before finishing a change

- Build with the full `pio.exe` path; fix warnings you introduce.
- Run `& $pio test -e native` after changing `include/ModbusDecode.h` or its tests.
- If you touch Sparkplug payloads, do a quick topic/QoS/retain check in MQTT
  Viewer (subscribe at QoS 1) and run the full decoder/validator:
  `python tools/sparkplug/sparkplug_decode.py --host <broker>`. No `[WARN]`.
- MQTT Viewer must subscribe at QoS 1 to observe QoS 1; a QoS 0 subscription
  shows those messages as QoS 0.
- Check that a new metric has a unique alias and a matching `SpbMetricDef`.
- Check that `SPB_MAX_METRICS` still matches `sparkplug_b.options`.
- Update `AUDIT.md` checkboxes and this file if the change invalidates a section.

---

## 12. How to keep this file useful

`AGENTS.md` is a **static** context file. Agents do not regenerate it
automatically; it only stays correct if it is updated with the code.

- Update it in the **same change** that modifies tasks/cores/priorities, queue
  sizes, config structs, Sparkplug invariants, build commands, or workflows.
- Bump **Last verified** after re-reading the key files.
- Keep it short and point to `file:line` instead of pasting code.
- Put open work in `AUDIT.md`, not here. This file describes *what is*;
  `AUDIT.md` describes *what to change*.
- If a fact conflicts with code, trust code and fix the file immediately.
