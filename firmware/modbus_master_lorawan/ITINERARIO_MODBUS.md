# Itinerario Modbus — `modbus_master_lorawan` (DSE6120)

Master Modbus RTU sobre LoRaWAN (ESP32 / TTGO LoRa32 v2.1).
Arquitectura **table-driven**: una tabla estática de lecturas y una sola tarea de polling.

- **Dispositivo**: controlador de planta **DSE6120** (GenComm) leído a través del **DSE857**
  en modo Modbus Passthrough. **Slave 11**, función **0x03**, **19200 8N1**, **big-endian**
  (byte alto por registro, palabra alta primero en 32 bits).
- **Stack LoRaWAN**: **RadioLib**, activación **ABP**, **Class A** (sin cambios).

---

## 1. Configuración del bus RS485 (`kBusCfg`)

| Parámetro | Valor |
|---|---|
| Baud rate | `19200` |
| UART config | `SERIAL_8N1` |
| RX pin | `13` |
| TX pin | `12` |
| Timeout por defecto | `1500 ms` |

Archivo: `include/ModbusConfig.h`.

## 2. Configuración por dispositivo (`kDeviceCfg`)

| Slave | Function code | `swapWords` | Timeout |
|---|---|---|---|
| `DEV_DSE6120` = **11** | `0x03` (holding registers) | `false` (byte/word alto primero) | `1500 ms` |

Los helpers `lookupFunctionCode()`, `lookupTimeout()` y `lookupSwapWords()` resuelven
estos valores por `slaveID`; si no hay entrada, se usa `0x03`, `kBusCfg.defaultTimeoutMs` y `false`.

## 3. Itinerario de instrucciones (`kRequests[]`)

El orden de la tabla = orden en que los valores se concatenan dentro de cada grupo (bit).
`signed16` indica que el valor de 16 bits debe llevar extensión de signo.

| # | Grupo (bit) | Dirección | #regs | Tipo | `signed16` | Descripción |
|---|---|---|---|---|---|---|
| 1 | 0 energy | `0x0708` | 2 | u32 ×0.1 kWh | no | gen_kwh |
| 2 | 0 energy | `0x0706` | 2 | u32 s | no | run_seconds |
| 3 | 0 energy | `0x0710` | 2 | u32 | no | num_starts |
| 4 | 1 voltage | `0x0408` | 2 | u32 ×0.1 V | no | gen_v_l1n |
| 5 | 1 voltage | `0x040A` | 2 | u32 ×0.1 V | no | gen_v_l2n |
| 6 | 1 voltage | `0x040C` | 2 | u32 ×0.1 V | no | gen_v_l3n |
| 7 | 2 current | `0x0414` | 2 | u32 ×0.1 A | no | gen_i_l1 |
| 8 | 2 current | `0x0416` | 2 | u32 ×0.1 A | no | gen_i_l2 |
| 9 | 2 current | `0x0418` | 2 | u32 ×0.1 A | no | gen_i_l3 |
| 10 | 3 power | `0x0600` | 2 | s32 W | no | gen_w_total |
| 11 | 3 power | `0x0608` | 2 | u32 VA | no | gen_va_total |
| 12 | 3 power | `0x0610` | 2 | s32 var | no | gen_var_total |
| 13 | 3 power | `0x0612` | 1 | **s16** ×0.01 | **sí** | gen_pf |
| 14 | 4 engine | `0x0406` | 1 | u16 rpm | no | rotation_speed |
| 15 | 4 engine | `0x0401` | 1 | **s16** C | **sí** | temperature |
| 16 | 4 engine | `0x0400` | 1 | u16 kPa (codec -> psi) | no | oil_pressure |
| 17 | 5 battery | `0x0405` | 1 | u16 ×0.1 V | no | batt_volts |
| 18 | 5 battery | `0x0404` | 1 | u16 ×0.1 V | no | charge_alt_v |
| 19 | 5 battery | `0x0403` | 1 | u16 % | no | fuel_level |
| 20 | 6 status | `0x0306` | 1 | u16 bits | no | status_word |
| 21 | 6 status | `0x0423` | 1 | u16 ×0.1 Hz | no | mains_freq |
| 22 | 7 frequency | `0x0407` | 1 | u16 ×0.1 Hz | no | gen_freq |

Total: **22 requests**. `frequency` va aislada en su propio bit para no perderse si falla el motor.

## 4. Cómo las toma (`mainPollingTask`, `src/main.cpp`)

Cada `POLL_INTERVAL_MS` (30 s) se ejecuta un ciclo completo:

1. **Resolver parámetros**: `fnCode`, `timeout`, `swapWords` desde `kDeviceCfg`.
2. **Lectura**: `modbus_api_read_registers(slaveID, fnCode, startAddr, numRegs, timeout)`.
3. **Orden de bytes** del registro: `swapWords=false` → `hi,lo` (big-endian).
4. **Padding** de cada request a 4 bytes. Para `signed16` negativo se rellena con `FF`
   (extensión de signo); si no, con `00`. Resultado: cada valor es un int32 BE válido.
5. **`swapWordOrder`**: `false` en todos (el DSE ya entrega palabra alta primero).
6. **Retardo inter-frame**: `vTaskDelay(10 ms)` entre lecturas (margen RS485).
7. **Agrupación** por `sensorType` concatenando los bloques en el orden de la tabla.
8. **Fallo parcial**: si un request falla, se marca `failedTypes[sensorType]` y ese tipo
   completo se descarta del payload.
9. **Cierre de grupo**: se rellena a múltiplo de 4; `regsPerChannel = size / 4`.
10. **Payload**: `construirPayloadUnificado(msgId, payloads)`.
11. **Envío**: `xQueueSend(queueFragmentos, ...)` → tarea LoRa
    (`node.sendReceive(..., FPORT_DATA, ...)` de RadioLib).
12. **Downlink**: si `sendReceive` devuelve ventana > 0, se procesan los comandos en `FPORT_CMD`.
13. **Espera**: `ulTaskNotifyTake` con `g_pollIntervalMs` (mutable por downlink).

## 5. Formato del payload LoRa

```
[ msgId(1B) ][ timestamp(4B BE / UNIX) ][ activateByte(1B) ][ lenBytes(1B c/u) ][ dataBlocks ]
```

- `activateByte`: un bit por grupo (definidos en `include/SensorRegistry.h`).
- `lenBytes`: un byte por bit activo, en orden LSB→MSB; valor = nº de valores de 4 bytes del grupo.
- `dataBlocks`: bloques de 4 bytes (int32 BE) en el mismo orden. Los valores de 16 bits se
  entregan extensión de signo o cero según corresponda.

Payload típico (8 grupos): 6 B cabecera + 8 len + 22×4 datos = **102 B**.

## 6. Build (`platformio.ini`)

```
[env:ttgo-lora32-v21]
platform = espressif32
board = ttgo-lora32-v21
framework = arduino
monitor_speed = 921600
lib_deps =
  ModbusClient=https://github.com/eModbus/eModbus.git
  jgromes/RadioLib@^7.0.0
```

### Pinout de radio (TTGO LoRa32 v2.1)

| Señal | GPIO |
|---|---|
| NSS/CS | 18 |
| DIO0/IRQ | 26 |
| RST | 23 |
| DIO1 | 33 |

### Subbanda US915

`LoRaWANNode node(&radio, &US915, LORAWAN_SUB_BAND);` con `LORAWAN_SUB_BAND = 8`
(subbanda 8 = canales 56-63). Debe coincidir con el gateway.

## 7. Requisito local NO versionado: `include/loraconfig.h`

Contiene las credenciales LoRaWAN (ABP: `DEVADDR`, `NWKSKEY`, `APPSKEY`). Está en `.gitignore`,
hay que colocarlo manualmente para compilar.

## 8. Diferencias con la versión del medidor trifásico

| Aspecto | Esta versión (DSE6120) | Medidor trifásico (anterior) |
|---|---|---|
| Slave ID | 11 | 1 |
| Function code | 0x03 | 0x04 |
| Baud | 19200 | 9600 |
| Orden de bytes | big-endian (sin swap) | little-endian (`swapWords=true`) |
| Formato | u16/s16 + u32/s32 big-word-first | u16 + int32 low-word-first |
| Contenido | generador + motor + batería + red | solo eléctrico |
| Grupos/valores | 8 / 22 | 8 / 12 |

## 9. Downlink / control (`FPORT_CMD` = 2, Class A)

| Comando | Bytes | Acción |
|---|---|---|
| `0x01` SET_POLL_INTERVAL | `[1..4]` uint32 BE (ms) | Cambia `g_pollIntervalMs` (mín. 1000) |
| `0x02` FORCE_POLL | — | Despierta el ciclo de polling ya |
| `0x03` SET_TX_POWER | `[1]` int8 (dBm) | `node.setTxPower()` |
| `0x04` SET_DATARATE | `[1]` uint8 DR | `node.setDatarate()` (ADR off) |
| `0x05` REBOOT | — | `ESP.restart()` |
| `0x06` REJOIN | — | No aplica en ABP (ignorado) |
| `0x07` SET_ADR | `[1]` 0/1 | `node.setADR()` |

Uplinks en `FPORT_DATA` = 1.

## 10. Modo simulación (demo)

Entorno que **no realiza lecturas Modbus reales** y transmite datos simulados por LoRaWAN
con el mismo formato de payload:

```
pio run -e ttgo-lora32-v21-sim -t upload
```

- Definido en `platformio.ini` con `-DSIMULATION_MODE=1` y `-DSIM_POLL_INTERVAL_MS=30000`.
- El modelo (`include/SensorSimulator.h`, `src/SensorSimulator.cpp`) emite los **mismos 22
  registros DSE** (big-endian, s16 correctos): ~127 V L-N, 60 Hz, 1800 rpm, refrigerante,
  aceite, batería, combustible y energía, con inyección de fallas.
- `codecs/dse6120.js` decodifica el mismo payload: mantiene las claves legacy (`energy`, `voltage`,
  `current`, `real_power`, `apparent_power`, `reactive_power`, `power_factor`, `frequency`)
  y agrega las nuevas (`run_seconds`, `num_starts`, `rotation_speed`, `temperature`, `oil_pressure`,
  `battery`, `charge_alt_v`, `fuel_level`, `status_word`, `mains_freq`). Las sentinelas
  (`0xFFFF`/`0x7FFF`/`0xFFFFFFFF`) se entregan como `null`.
