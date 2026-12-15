# AUDIT & CHANGE BACKLOG — modbus_master_mqtt

> Living document: findings plus the concrete changes to execute.
> **Status:** Fase 0 + P0-01/P0-02/P0-03/P0-04/P0-05/P0-06/P1-03/P1-05/P1-06/P1-07/P1-11/P1-12/P2-01/P2-02/P2-03/P2-04/P2-05/P2-07/P2-08/P2-09/P2-10 implementados; resto pendiente.
> **Date:** 2026-11-03 (actualizado 2026-11-04)
> **Scope:** `firmware/modbus_master_mqtt` only.
> **Baseline:** `firmware.bin` = 941,689 bytes (default partition, fits).
>
> This file describes *what to change*. `AGENTS.md` describes *what is*.
> When an item is implemented, tick it and add the commit/PR reference. Move the
> rationale to the "Done" section instead of deleting it.

---

## 1. How to use this file

- Pick items top-down by priority; do not mix unrelated fixes in one change.
- Every item has **evidence** (file:line), a **proposed change**, and
  **acceptance criteria**.
- Re-verify the evidence before starting: line numbers drift.
- After a change, update `AGENTS.md` if an invariant, task, or config changed.
- Keep the "Correct as-is" section in mind: several things that look odd are
  intentional for Sparkplug compliance.

### Priority legend

| Tag | Meaning |
|---|---|
| **P0** | Can stop field operation or cause silent data loss |
| **P1** | Reliability / maintainability risk; fix in the next iteration |
| **P2** | Quality, reproducibility, documentation, tooling |

---

## 2. Change backlog

### P0 — Correctness / field reliability

- [x] **P0-01 — Reduce Modbus timeout and bound the poll cycle.**
  - Evidence: `src/ModbusAPI.cpp:67` (`syncRequest` blocks), `include/ModbusConfig.h:24`
    (2000 ms), `include/DevicesConfig.h:129` (2000 ms), `src/main.cpp:100-130`.
  - Problem: 4 blocks x 2 s = up to ~8 s per offline device; more devices/blocks
    push the cycle past the 30 s interval and fill `queueMqtt`.
  - Change: lower per-device timeout to 300–500 ms (measure on real bus), or move
    to eModbus async callbacks + result queue. Document the worst-case cycle.
  - Accept: worst-case scan for all offline devices is measured and < poll
    interval; no `queueMqtt` overflows in a 10-minute offline test.

- [x] **P0-02 — Make NTP a documented, configurable dependency.**
  - Evidence: `src/SparkplugB.cpp:261-268`, `src/SparkplugB.cpp:362-364`,
    `src/main.cpp:49-54` (NTP servers), `src/SparkplugB.cpp:342` (`configTime`).
  - Problem: no NBIRTH (and therefore no data) until `time() > 1700000000`; an
    isolated LAN with no internet leaves the node silent.
  - Change: allow configuring a local NTP server in `netconfig.h` or document
    the requirement and the failure mode. Optionally publish a diagnostic after
    a timeout without time.
  - Accept: README/AGENTS note the requirement; test case on LAN without internet
    is described (expected behavior, not a hang).

- [x] **P0-03 — Add a task watchdog and recovery policy.**
  - Evidence: no `esp_task_wdt` / `configASSERT` anywhere in `src/` or `include/`.
  - Problem: a stuck task (NVS, MQTT, Modbus) leaves the node mute forever.
  - Change: initialize TWDT, subscribe `mainPollingTask` and `tareaRed`, feed in
    their loops; define panic/reboot behavior. Log stack high-water marks in
    debug builds.
  - Accept: unplugging the broker/bus does not trip the watchdog; a simulated
    hang reboots within the configured timeout.

- [x] **P0-04 — Stop writing NVS on every connect attempt.**
  - Evidence: `src/SparkplugB.cpp:374-383` (`prepareDeath` writes `bdSeq`),
    `src/main.cpp:339`.
  - Problem: with 30 s backoff this is ~2.9 k flash writes/day; unnecessary wear.
  - Change: increment `bdSeq` in RAM on each CONNECT and persist only when
    NBIRTH is published successfully, or rate-limit persistence.
  - Accept: only one NVS write per successful session; `bdSeq` still increments
    per CONNECT and matches NDEATH/NBIRTH.

- [x] **P0-05 — Replace cross-core `volatile` flags with atomics.**
  - Evidence: `src/main.cpp:37-45` (flags), `src/main.cpp:189-232` (callbacks).
  - Problem: `volatile` gives no atomicity or ordering guarantee between cores.
  - Change: use `std::atomic<bool>`/`std::atomic<uint8_t>` for `g_mqttReady`,
    `g_mqttConnecting`, `g_needBirth`, `g_birthDone`, `g_ncmdSubscribed`,
    `g_wifiReady`, `g_wifiReason`.
  - Accept: same behavior; no `volatile` left for cross-core state.

- [x] **P0-06 — Guarantee `cycleEnd` is not dropped.**
  - Evidence: `src/main.cpp:161-163` (drop on full queue), `src/main.cpp:383`
    (`g_lastCycleOk` updated only on `cycleEnd`), `src/SparkplugB.cpp:476-478`.
  - Problem: a dropped final frame suppresses NDATA and leaves `g_lastCycleOk`
    stale.
  - Change: explicit queue policy (e.g., keep the latest `cycleEnd` frame,
    overwrite oldest, or a dedicated single-slot for node status).
  - Accept: forced queue-full test still publishes exactly one NDATA per cycle.

### P1 — Reliability / maintainability

- [x] **P1-01 — Fix serial monitor baud mismatch.**
  - Evidence: `src/main.cpp:417` (`Serial.begin(115200)`), `platformio.ini:5`
    (`monitor_speed = 921600`).
  - Change: align both (prefer `115200` unless boot logs need faster).
  - Accept: monitor shows readable text at the configured speed.

- [x] **P1-02 — Remove or implement the dead poll-notification path.**
  - Evidence: `src/main.cpp:33` (`g_pollTaskHandle`), `src/main.cpp:167`
    (`ulTaskNotifyTake`), `src/main.cpp:451` (handle stored); no
    `xTaskNotifyGive` in the project.
  - Change: either delete the handle/notify and use `vTaskDelay`, or expose
    `requestPollNow()` that calls `xTaskNotifyGive`.
  - Accept: no dead code; behavior unchanged if removed.

- [x] **P1-03 — Make birth retry per-device, not all-or-nothing.**
  - Evidence: `src/SparkplugB.cpp:439-445` (returns false if any DBIRTH fails),
    `src/main.cpp:272-280` (retries the whole birth).
  - Problem: a single failed DBIRTH forces a new NBIRTH with the same `bdSeq`,
    which is not a clean retry.
  - Change: track per-device birth state; retry only missing DBIRTHs; only
    re-send NBIRTH after a real reconnect.
  - Accept: inject one publish failure and observe only that DBIRTH retried.

- [ ] **P1-04 — Verify RS485 direction control (DE/RE) and GPIO12.**
  - Evidence: `src/ModbusAPI.cpp:38-46` (`de_re_pin = -1`), `src/main.cpp:426`,
    `include/ModbusConfig.h:22-23` (TX on GPIO12).
  - Problem: if the transceiver is not auto-direction, no field communication;
    GPIO12 (MTDI strapping) can affect boot.
  - Change: confirm the schematic (`hardware/modbus_master_MQTT/`), pass the real
    DE/RE pin if needed, and document the pinout.
  - Accept: cold-boot test + 24 h bus test with the documented pins.
  - Note 2026-11-04: transceiver confirmed auto-direction; `deRePin = -1` is now
    explicit in `ModbusBusConfig`. Pending: cold-boot stress and 24 h bus test.

- [x] **P1-05 — Determine QoS policy for birth messages.**
  - Evidence: `src/SparkplugB.cpp:279` (DBIRTH), `:433` (NBIRTH), `:300`
    (NDATA), `:471` (DDATA); LWT already QoS 1 (`src/main.cpp:340`).
  - Change: decide QoS 1 for NBIRTH/DBIRTH (recommended for reliability) and
    document the choice; keep DATA at QoS 0 if bandwidth matters.
  - Accept: decoder shows expected QoS for each message type.

- [x] **P1-06 — Security posture for MQTT.**
  - Evidence: `src/MqttTransport.cpp:139-149` (plain TCP when `tls == nullptr`),
    `include/netconfig.h:12-15` (anonymous, no TLS).
  - Change: document that TLS is required outside a trusted LAN; add a
    `netconfig.example.h` with placeholders. Do not commit real credentials.
  - Accept: `netconfig.h` stays gitignored; example file has no secrets.

- [x] **P1-07 — Initialize node health as unknown.**
  - Evidence: `src/main.cpp:60` (`g_lastCycleOk = true`), used at
    `src/main.cpp:270`.
  - Problem: the first NBIRTH may report `Modbus_ScanOK = true` before any scan.
  - Change: start `false` or add an explicit "unknown" state.
  - Accept: NBIRTH before the first cycle reports a non-successful scan.

- [x] **P1-08 — Check task creation results.**
  - Evidence: `src/main.cpp:451-452`.
  - Change: assert/log if `xTaskCreatePinnedToCore` fails; define fallback.
  - Accept: failure path is logged and does not boot half-configured.

- [x] **P1-09 — Pin toolchain and libraries for reproducibility.**
  - Evidence: `platformio.ini:2` (`platform = espressif32`, no version),
    `platformio.ini:7` (eModbus from `master`).
  - Change: pin the platform version and an eModbus tag/commit; add
    `build_flags` for `-Wall -Wextra` and `LOG_LEVEL`; add `monitor_filters`.
  - Accept: two clean builds on different days produce the same dependency set.

- [x] **P1-10 — Remove unused `SPI.begin()`.**
  - Evidence: `src/main.cpp:424`; the LoRa radio is not used.
  - Change: delete it (or justify if it is needed for the board).
  - Accept: build + boot + Modbus unaffected.

- [x] **P1-11 — De-duplicate WiFi reconnection strategy.**
  - Evidence: `src/main.cpp:441` (`setAutoReconnect(true)`) and
    `src/main.cpp:316-319` (manual `begin()` every 10 s).
  - Change: pick one strategy; if manual, disable auto-reconnect and keep the
    backoff.
  - Accept: reconnect behavior is predictable and logged once.

- [x] **P1-12 — Verify `exception_code` mapping.**
  - Evidence: `src/ModbusAPI.cpp:31`
    (`exception_code = static_cast<uint8_t>(e)`).
  - Change: check the eModbus `Error` enum values against the Modbus exception
    codes you expect (e.g., 0x01 vs 0x81); map explicitly if needed.
  - Accept: a forced illegal-address response logs the expected exception code.

### P2 — Quality, tooling, documentation

- [x] **P2-01 — Add host-side tests for decode helpers.**
  - Evidence: `include/ModbusConfig.h:32-50`; no tests in the repo.
  - Change: PlatformIO `[env:native]` + Unity tests for `mb_u16`, `mb_i32`,
    `mb_byte` (bounds, endianness, sign).
  - Accept: `pio test -e native` runs in CI or locally.

- [x] **P2-02 — Add a Sparkplug conformance check to the workflow.**
  - Evidence: `tools/sparkplug/sparkplug_decode.py` already validates seq,
    timestamps, alias/name rules.
  - Change: document the exact command in `AGENTS.md`; optionally add a
    make/ps1 target that starts the decoder against the broker.
  - Accept: a birth/data cycle produces no `[WARN]` output.

- [x] **P2-03 — Fix documentation drift.**
  - Evidence: `TUTORIAL_MODBUS.md:3-9` (still describes `kBlocks`, JSON,
    `tareaMqtt`), `include/SensorRegistry.h:10-11` and `:47-49` (LoRa payload /
    Activate Byte comments).
  - Change: update the tutorial to the current `DevicesConfig` + Sparkplug flow;
    clarify that `SensorRegistry` IDs are only logical IDs in this firmware.
  - Accept: docs match code names; no stale JSON references.

- [x] **P2-04 — Guard node-metric builders against overflow.**
  - Evidence: `src/SparkplugB.cpp:158-218` (`addBdSeqMetric`,
    `addRebirthMetric`, `addNodeHealthMetrics` do not check
    `metrics_count < SPB_MAX_METRICS`).
  - Change: add bounds checks or `static_assert` on the worst case.
  - Accept: no behavioral change; overflow impossible by construction.

- [x] **P2-05 — Consolidate duplicated metric setters.**
  - Evidence: `src/SparkplugB.cpp:103-129` (Int32/UInt32 and Int64/UInt64 are
    identical).
  - Change: keep distinct names but document that the protobuf field is unsigned
    and the datatype carries the sign, or merge into one helper.
  - Accept: same wire output.

- [x] **P2-06 — Remove unused/undocumented knobs.**
  - Evidence: `src/main.cpp:32` (`g_pollIntervalMs` is never written).
  - Change: delete or expose a documented API to change the interval.
  - Accept: no unused global.

- [x] **P2-07 — Document/measure stack usage.**
  - Evidence: stacks 8192/12288 (`src/main.cpp:451-452`).
  - Change: log `uxTaskGetStackHighWaterMark` in a debug build; record values
    here.
  - Accept: measured headroom documented; adjust stacks if needed.

- [x] **P2-08 — Serialize logging across cores.**
  - Evidence: `include/Log.h:17-24` writes to `Serial` from both cores.
  - Change: optional mutex around `LOG_PRINT` or a small log queue.
  - Accept: no interleaved lines under load.

- [x] **P2-09 — Add `netconfig.example.h`.**
  - Evidence: `include/netconfig.h` is gitignored (`.gitignore:25` at repo root).
  - Change: commit an example with placeholders and document the setup step.
  - Accept: a fresh clone knows what to create; no secrets committed.

- [x] **P2-10 — Document NDEATH timestamp edge case.**
  - Evidence: `src/SparkplugB.cpp:385-390` (`prepareDeath` may build NDEATH with
    `has_timestamp = false` if NTP is not ready).
  - Change: decide whether to delay CONNECT until `timeReady()` or document the
    non-compliant window.
  - Accept: documented behavior for the first connect before NTP.

---

## 3. Correct as-is — do not "fix" without a spec reason

- Alias uniqueness across the edge node; device aliases start at 10 and node
  aliases at 1. `src/SparkplugB.cpp:344-356`.
- DATA messages send alias + timestamp + value only (no name/datatype).
  `src/SparkplugB.cpp:469`.
- BIRTH messages send name + alias + datatype + timestamp + value.
  `src/SparkplugB.cpp:243-248`.
- NDEATH has no `seq`; DDEATH has no metrics. `src/SparkplugB.cpp:390`,
  `:499`.
- `seq` is shared by node and devices and resets to 0 on NBIRTH.
- Clean session enabled (`disable_clean_session = 0`), NCMD re-subscribed before
  birth. `src/MqttTransport.cpp:131`, `src/main.cpp:250-258`.
- LWT is QoS 1. `src/main.cpp:340`.
- `SPB_MAX_METRICS = 24` matches `sparkplug_b.options`.
- Static asserts on device count and alias base.

---

## 4. Verification plan (after changes)

1. `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run` — build clean,
   fix new warnings.
2. Monitor at the corrected baud rate.
3. Broker + `python tools/sparkplug/sparkplug_decode.py --host <broker>` —
   expect NBIRTH, DBIRTH, DDATA, NDATA with no `[WARN]`.
4. Force failures: unplug RS485 (DDEATH after 3 cycles), stop broker
   (reconnect/backoff), send NCMD rebirth.
5. Offline-bus test for 10 minutes: no queue overflow, no watchdog reset.

---

## 5. Decisions pending

- [ ] Timeout value for Modbus (300 / 500 / 1000 ms) based on real bus timing.
- [ ] Async eModbus vs. shorter synchronous timeout.
- [ ] QoS 1 for NBIRTH/DBIRTH or keep QoS 0.
- [ ] Local NTP server address, or require internet.
- [ ] Whether OTA is in scope (needs a dual-app partition table).

---

## 6. Done

### 2026-12-15 — DBIRTH con timestamp actual y sin valores viejos

- `publishDeviceBirthInternal` usa `spb::nowMs()` para el timestamp del DBIRTH (ya no `frame->tsMs`); el birth nunca queda anterior al NBIRTH.
- El retry de DBIRTH pasa `lastFrames[d]` solo si el Device esta sano (`failStreak == 0`); si no, publica metricas `null` y deja `deviceOnline = false`.
- `AGENTS.md` actualizado.
- Build: `firmware.bin` = 940,513 bytes (perfil SDM630 activo); tests nativos 15/15.

### 2026-12-15 — Perfiles de dispositivo en headers

- `DevicesConfig.h` se dividio en `DevicesTypes.h` (structs), `DeviceProfile.h` (selector) y `devices/MedidorTrifasico.h` (tablas actuales renombradas `kTrifasico*`).
- `DevicesConfig.h` arma `kDevices[]` desde el perfil activo; el resto del firmware no cambia.
- Perfil activo por defecto: `DEVICE_PROFILE_TRIFASICO`.
- `AGENTS.md`, `TUTORIAL_MODBUS.md` y `GUIA_SPARKPLUG.md` actualizados.
- Build: `firmware.bin` = 941,689 bytes; tests nativos 10/10.

### 2026-12-15 — Perfil SDM630MCT + helper de float big-endian

- `mb_f32_be` en `include/ModbusDecode.h` (IEEE-754 binary32 big-endian, registro MSB primero) + 5 tests nativos.
- `include/devices/Sdm630Mct.h`: esclavo 1 (direccion del medidor de pruebas), FC `0x04`, 7 bloques, 12 senales, 12 metricas; perfil activo en `include/DeviceProfile.h`.
- Decodificacion de voltajes linea-linea y potencia reactiva/PF desde los registros contiguos; potencias y frecuencia en bloques separados para no cruzar direcciones no documentadas.
- `AGENTS.md`, `TUTORIAL_MODBUS.md` y `GUIA_SPARKPLUG.md` actualizados.
- Build: `firmware.bin` = 940,457 bytes (perfil SDM630 activo); tests nativos 15/15.

### 2026-11-04 — P2-02 + P2-03 (`docs: update Modbus tutorial and Sparkplug verification workflow`)

- `TUTORIAL_MODBUS.md` reescrito para `DevicesConfig.h` + Sparkplug B; sin JSON/LoRa/`tareaMqtt`/`kBlocks`.
- `SensorRegistry.h` documenta IDs lógicos, no Activate Byte/LoRa.
- `AGENTS.md` documenta el chequeo rápido con MQTT Viewer (QoS 1) y la conformidad completa con el decoder (sin `[WARN]`).
- No hay cambios de firmware; build 941,689 bytes.

### 2026-11-04 — P2-05 (`refactor: deduplicate metric value setters`)

- `metricSetInt32`/`metricSetInt64` ahora son envoltorios de las versiones unsigned.
- Una sola implementación por ancho (32/64); mismos nombres públicos y mismo wire output.
- Documentado que nanopb guarda los valores como unsigned y el datatype lleva el signo.
- Build limpio, 941,689 bytes; tests nativos 10/10.

### 2026-11-04 — P1-06 + P2-09 (`docs: add netconfig example and document MQTT security`)

- Se agregó `include/netconfig.example.h` con placeholders, sin credenciales ni IPs reales.
- `AGENTS.md` documenta copiar el ejemplo, la postura TCP/anónimo solo para LAN de confianza y TLS fuera de ella.
- `netconfig.h` sigue gitignored; el ejemplo no.
- Se reemplazó la IP real del broker en `GUIA_SPARKPLUG.md` por un placeholder.
- No hay cambios de firmware; `firmware.bin` = 941,689 bytes.

### 2026-11-04 — P1-05 (`fix: use QoS 1 for birth messages`)

- NBIRTH/DBIRTH en QoS 1; NDEATH (LWT) en QoS 1.
- NDATA/DDATA/DDEATH en QoS 0.
- Política centralizada en `include/SparkplugConfig.h` (`SPB_QOS_*`).
- Verificado con `mosquitto_sub -q 1`: NBIRTH/DBIRTH/NDEATH QoS 1; NDATA/DDATA/DDEATH QoS 0; retain 0.
- Documentado que un suscriptor QoS 0 verá los QoS 1 degradados a 0.
- `firmware.bin` final: 941,689 bytes.

### 2026-11-04 — P2-01 (`test: add native tests for Modbus decode helpers`)

- Extraídos `mb_u16`, `mb_i32`, `mb_byte` a `include/ModbusDecode.h` (C++ puro).
- `[env:native]` con Unity; `default_envs` evita compilar native en `pio run`.
- 10 tests: endianness, offset, signo, `INT32_MIN`/`INT32_MAX` y bounds de u16/i32/byte.
- `pio test -e native`: 10/10 PASSED.
- `pio run`: firmware sin cambios, 941,677 bytes.

### 2026-11-04 — P2-04 (`fix: guard node metric builders against overflow`)

- Se agregó `nextMetric()` con chequeo de `SPB_MAX_METRICS` y log de overflow.
- `addBdSeqMetric`, `addRebirthMetric` y `addNodeHealthMetrics` ahora usan el helper.
- `static_assert` para el peor caso de NBIRTH (6 métricas de nodo).
- Probado en operación normal: NBIRTH/NDATA/DDATA sin cambios, sin overflow ni reinicios.
- `firmware.bin` final: 941,677 bytes.

### 2026-11-04 — P1-12 (`fix: map Modbus exception codes explicitly`)

- Se verificó que eModbus `getError()` devuelve el código de excepción crudo (0x01..0x0B), sin el bit 0x80.
- `map_error()` ahora clasifica por rango cualquier código 0x01..0x0B como `ERROR_EXCEPTION`, preservando códigos no enumerados.
- Prueba con dirección ilegal (`0xFFFF`): `err=3 exc=0x02` (`ERROR_EXCEPTION`, `ILLEGAL_DATA_ADDRESS`).
- Timeout sigue como `err=1 exc=0x00`; operación normal sin regresiones.
- `firmware.bin` final: 941,761 bytes.

### 2026-11-04 — P2-08 (`fix: serialize logging across cores`)

- `logPrintf()` formatea la línea completa en un buffer local y la escribe con un solo `Serial.write()` bajo mutex.
- Timeout de 100 ms: si no se consigue el mutex, se descarta la línea en vez de bloquear la tarea.
- `logInit()` se llama antes del primer log; los `Serial.println/printf` de `setup()` pasaron a `LOG_I`.
- Probado con bus desconectado y MQTT inalcanzable durante varios minutos: sin líneas intercaladas, sin reinicios ni Guru Meditation; stack estable.
- `firmware.bin` final: 941,777 bytes.

### 2026-11-04 — P1-11 (`fix: deduplicate WiFi reconnection strategy`)

- La reconexión WiFi queda solo en `WiFi.setAutoReconnect(true)`; se eliminó el `WiFi.begin()` manual cada 10 s.
- `tareaRed` usa `g_wifiReady` como fuente de estado.
- Probado con un AP de prueba apagado/encendido varias veces: WiFi reconecta solo, sin `re-lanzando begin()`, MQTT reintenta con backoff y publica NBIRTH/DBIRTH al volver; sin reinicios por watchdog.
- `firmware.bin` final: 943,813 bytes.

### 2026-11-04 — P1-03 (`fix: retry device births per device`)

- NBIRTH se publica una sola vez por sesión; cada DBIRTH se publica y rastrea por dispositivo.
- Si un DBIRTH falla, se reintenta solo ese DBIRTH cada 2 s, sin reenviar NBIRTH.
- Los demás devices y el NDATA siguen funcionando aunque falte un DBIRTH.
- Rebirth y reconexión resetean el estado de birth por device y reenvían NBIRTH + DBIRTHs.
- Probado: operación normal, fallo forzado de DBIRTH, desconexión MQTT y desconexión de bus; sin regresiones.
- `firmware.bin` final: 944,029 bytes.

### 2026-11-04 — P0-02 + P2-10 (`fix: require NTP before MQTT connect`)

- MQTT CONNECT se retrasa hasta `spb::timeReady()`; el LWT/NDEATH se arma solo con timestamp válido.
- Se loguean los servidores NTP al arrancar y el estado de espera cada 10 s.
- Sin NTP: el nodo no conecta MQTT ni publica birth; solo loguea la espera (probado 30 s).
- Con NTP: espera → sincroniza → conecta → NBIRTH + DBIRTH; NDEATH preparado con timestamp (29 bytes).
- Documentado que en LAN aislada se configura `SPB_NTP1`/`SPB_NTP2` con un NTP local (UDP 123).
- `firmware.bin` final: 943,757 bytes.

### 2026-11-04 — P0-03 + P2-07 (`fix: add task watchdog and stack diagnostics`)

- `MainPoll` y `NetTask` suscritas al TWDT de 5 s; se alimentan por bloque Modbus, en la espera troceada de 30 s y alrededor de las llamadas MQTT.
- `network_timeout_ms` reducido a 2000 ms para acotar bloqueos por debajo del TWDT.
- Log de `Reset reason` al arrancar y stack high-water cada 60 s.
- Pruebas 10 min con bus desconectado y con broker caído: sin reinicios.
- Cuelgue simulado: `task_wdt: Aborting` y reinicio por software (`rst:0xc`).
- Stack medido: `MainPoll` 5956 bytes libres de 8192; `NetTask` 9064 bytes libres de 12288.
- `firmware.bin` final: 943,225 bytes.

### 2026-11-04 — P0-06 + P1-07 (`fix: guarantee cycle-end NDATA and node health`)

- `g_lastCycleOk` es `std::atomic<bool>` y arranca en `false` (P1-07).
- `mainPollingTask` actualiza la salud al cerrar cada ciclo, sin depender de la cola.
- Cola no bloqueante: frames normales se descartan si está llena; `cycleEnd` descarta el más viejo y entra.
- Probado con bus desconectado: `ok=0`, un NDATA por ciclo, métricas de device `is_null` antes del DDEATH y NBIRTH con `Modbus_ScanOK=false`.
- Probado con bus conectado: `ok=1`, DDATA/NDATA normales y sin reinicios.

### 2026-11-04 — P0-01 (`fix: lower Modbus timeout and bound poll cycle`)

- Timeout por bloque: 500 ms (`MODBUS_DEFAULT_TIMEOUT_MS`).
- Gap entre bloques: `MODBUS_BLOCK_GAP_MS` (10 ms).
- Log por ciclo con duración real (`Ciclo N: X ms`).
- Presupuesto: 1 device ~2.03 s; 8 devices ~16.3 s < 30 s.

### 2026-11-04 — Fase 0 + P0-04/P0-05 (`fix: harden Sparkplug session and build reproducibility`)

- **P1-01:** `monitor_speed` alineado a 115200.
- **P1-09:** platform `espressif32@7.1.3` y eModbus `v1.7.4.stable` pineados;
  `-Wall -Wextra` y `monitor_filters` agregados.
- **P1-10:** eliminado `SPI.begin()` no usado.
- **P1-02 / P2-06:** eliminado el camino de notificación muerto (`g_pollTaskHandle`,
  `ulTaskNotifyTake`, `g_pollIntervalMs`); ahora `vTaskDelay(POLL_INTERVAL_MS)`.
- **P1-08:** se verifican `xQueueCreate` y `xTaskCreatePinnedToCore`.
- **P0-05:** flags cross-core migrados a `std::atomic`.
- **P0-04:** `bdSeq` se persiste en NVS solo tras un NBIRTH exitoso.
- Build limpio (solo warnings de librerías externas): `firmware.bin` = 942,189 bytes.
