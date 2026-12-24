---
device: "SDM630MCT"
manufacturer: "Eastron"
document: "protocolo Modbus RTU V1.7"
protocol: "Modbus RTU sobre RS485"
source: "SDM630MCT_MODBUS.pdf"
pages: 24
default_serial: "9600 bps, 8N1"
default_address: 1
---

# Eastron SDM630MCT — Protocolo Modbus RTU V1.7

> Fuente: `SDM630MCT_MODBUS.pdf`, «Eastron SDM630MCT Smart Meter Modbus Protocol Implementation V1.7» (24 páginas). Las referencias `[p. N]` corresponden a ese PDF. Las tablas de registros se extrajeron de las páginas 2–9 con PyMuPDF y se normalizaron; las celdas dudosas se señalan en [notas-fuente.md](notas-fuente.md).

## 1. Resumen del protocolo

| Aspecto | Especificación |
| --- | --- |
| Interfaz física | RS485 de 2 hilos, 2 terminales de tornillo; medio dúplex |
| Topología | Daisy-chain (lineal); sin estrella ni derivaciones; hasta 32 nodos eléctricos, 1200 m |
| Terminación | 120 Ω, 0,25 W mínimo, en ambos extremos |
| Protocolo | Modbus RTU; no soporta ASCII `[p. 14–15]` |
| Dirección de esclavo | 1–247; broadcast (0) no soportado `[p. 1, p. 12]` |
| Funciones | `03`, `04`, `08` (solo subfunción 0), `16` (`0x10`) `[p. 18]` |
| Datos | 32 bits IEEE 754 (float) en **dos registros consecutivos** (4 bytes) `[p. 1, p. 18]` |
| Orden de registros | Por defecto: registro más significativo primero; reversible con «Register Order» `[p. 1, p. 9]` |
| Escalado | Los valores se usan directamente en sus unidades (V, A, W, kWh, etc.); no requieren escala `[p. 18]` |
| Límite de lectura | Máximo 30 valores / 60 registros por transacción `[p. 2]` (la fuente también menciona 40 parámetros; ver notas) |
| Trama | 1 bit de inicio + 8 bits de datos (LSB primero) + paridad opcional + 1 o 2 bits de parada + CRC-16 `[p. 1]` |
| Tiempo entre tramas | Silencio mínimo de 3,5 caracteres; la fuente menciona 60 ms para Eastron 1000/2000 `[p. 15]` |

### Direccionamiento

- **Input registers (3X)**: función `04`; direcciones `30001…`; el offset hexadecimal empieza en `0x0000` para 30001. Cada parámetro ocupa dos registros (`Dirección`, `Dirección + 1`).
- **Holding registers (4X)**: función `03` para leer y `16` para escribir; direcciones `40001…`. Cada parámetro ocupa dos registros, salvo excepciones indicadas (Reset, Meter code, Software version, Serial number).
- En el rango extendido, la fuente usa direcciones de 6 dígitos: la dirección mostrada cumple `400001 + offset` (por ejemplo `0xF010` → `461457`; `0xFC00` → `464513`).
- Las peticiones de lectura/escritura de floats deben usar dirección inicial y cantidad de registros **pares**. La fuente indica que una lectura de un solo registro devuelve un valor específico del instrumento por compatibilidad, pero una dirección o cantidad impar en una petición normal produce una excepción `[p. 1–2, p. 20–22]`.

### Límite de transacción — discrepancia de la fuente

- Sección 1: «máximo 30 valores en una sola transacción; máximo 60 registros» `[p. 2]`.
- Sección 1.2 y sección 2.4: «cada petición debe restringirse a 40 parámetros o menos» `[p. 2, p. 12]`.
- Para implementar, usar el límite más conservador (**30 valores / 60 registros**) y verificar con el equipo.

## 2. Registros de entrada (3X) — función `04`

Los registros de entrada representan valores medidos y calculados. Cada parámetro ocupa 2 registros (float de 4 bytes). La columna «Sistemas» indica en qué sistema de cableado es válido el parámetro: `sí` = aplica; `—` = devuelve cero según la fuente. `[p. 2–6]`

| Dir. 3xxxx | Inicio hex | Parámetro | Bytes | Formato | Unidades | 3P4W | 3P3W | 1P2W |
| --- | --- | --- | ---: | --- | --- | :---: | :---: | :---: |
| 30001 | `0x0000` | Phase 1 line to neutral volts | 4 | Float | V | sí | — | sí |
| 30003 | `0x0002` | Phase 2 line to neutral volts | 4 | Float | V | sí | — | — |
| 30005 | `0x0004` | Phase 3 line to neutral volts | 4 | Float | V | sí | — | — |
| 30007 | `0x0006` | Phase 1 current | 4 | Float | A | sí | sí | sí |
| 30009 | `0x0008` | Phase 2 current | 4 | Float | A | sí | sí | — |
| 30011 | `0x000A` | Phase 3 current | 4 | Float | A | sí | sí | — |
| 30013 | `0x000C` | Phase 1 active power | 4 | Float | W | sí | — | sí |
| 30015 | `0x000E` | Phase 2 active power | 4 | Float | W | sí | — | — |
| 30017 | `0x0010` | Phase 3 active power | 4 | Float | W | sí | — | — |
| 30019 | `0x0012` | Phase 1 apparent power | 4 | Float | VA | sí | — | sí |
| 30021 | `0x0014` | Phase 2 apparent power | 4 | Float | VA | sí | — | — |
| 30023 | `0x0016` | Phase 3 apparent power | 4 | Float | VA | sí | — | — |
| 30025 | `0x0018` | Phase 1 reactive power | 4 | Float | VAr | sí | — | sí |
| 30027 | `0x001A` | Phase 2 reactive power | 4 | Float | VAr | sí | — | — |
| 30029 | `0x001C` | Phase 3 reactive power | 4 | Float | VAr | sí | — | — |
| 30031 | `0x001E` | Phase 1 power factor (1) | 4 | Float | — | sí | — | sí |
| 30033 | `0x0020` | Phase 2 power factor (1) | 4 | Float | — | sí | — | — |
| 30035 | `0x0022` | Phase 3 power factor (1) | 4 | Float | — | sí | — | — |
| 30037 | `0x0024` | Phase 1 phase angle | 4 | Float | Degrees | sí | — | sí |
| 30039 | `0x0026` | Phase 2 phase angle | 4 | Float | Degrees | sí | — | — |
| 30041 | `0x0028` | Phase 3 phase angle | 4 | Float | Degrees | sí | — | — |
| 30043 | `0x002A` | Average line to neutral volts | 4 | Float | V | sí | — | — |
| 30047 | `0x002E` | Average line current | 4 | Float | A | sí | sí | sí |
| 30049 | `0x0030` | Sum of line currents | 4 | Float | A | sí | sí | sí |
| 30053 | `0x0034` | Total system power | 4 | Float | W | sí | sí | sí |
| 30057 | `0x0038` | Total system volt amps | 4 | Float | VA | sí | sí | sí |
| 30061 | `0x003C` | Total system VAr | 4 | Float | VAr | sí | sí | sí |
| 30063 | `0x003E` | Total system power factor (1) | 4 | Float | — | sí | sí | sí |
| 30067 | `0x0042` | Total system phase angle | 4 | Float | Degrees | sí | sí | sí |
| 30071 | `0x0046` | Frequency of supply voltages | 4 | Float | Hz | sí | sí | sí |
| 30073 | `0x0048` | Total Import kWh | 4 | Float | kWh | sí | sí | sí |
| 30075 | `0x004A` | Total Export kWh | 4 | Float | kWh | sí | sí | sí |
| 30077 | `0x004C` | Total Import kVArh | 4 | Float | kVArh | sí | sí | sí |
| 30079 | `0x004E` | Total Export kVArh | 4 | Float | kVArh | sí | sí | sí |
| 30081 | `0x0050` | Total VAh | 4 | Float | kVAh | sí | sí | sí |
| 30083 | `0x0052` | Ah | 4 | Float | Ah | sí | sí | sí |
| 30085 | `0x0054` | Total system power demand (2) | 4 | Float | W | sí | sí | sí |
| 30087 | `0x0056` | Maximum total system power demand (2) | 4 | Float | W | sí | sí | sí |
| 30101 | `0x0064` | Total system VA demand | 4 | Float | VA | sí | sí | sí |
| 30103 | `0x0066` | Maximum total system VA demand | 4 | Float | VA | sí | sí | sí |
| 30105 | `0x0068` | Neutral current demand | 4 | Float | A | sí | — | — |
| 30107 | `0x006A` | Maximum neutral current demand | 4 | Float | A | sí | — | — |
| 30109 | `0x006C` | Total system reactive power demand. (2) | 4 | Float | VAr | sí | — | sí |
| 30111 | `0x006E` | Maximum total system reactive power demand(2) | 4 | Float | VAr | sí | — | sí |
| 30201 | `0x00C8` | Line 1 to Line 2 volts | 4 | Float | V | sí | sí | — |
| 30203 | `0x00CA` | Line 2 to Line 3 volts | 4 | Float | V | sí | sí | — |
| 30205 | `0x00CC` | Line 3 to Line 1 volts | 4 | Float | V | sí | sí | — |
| 30207 | `0x00CE` | Average line to line volts | 4 | Float | V | sí | sí | — |
| 30225 | `0x00E0` | Neutral current | 4 | Float | A | sí | — | — |
| 30235 | `0x00EA` | Phase 1 L/N volts THD | 4 | Float | % | sí | — | sí |
| 30237 | `0x00EC` | Phase 2 L/N volts THD | 4 | Float | % | sí | — | — |
| 30239 | `0x00EE` | Phase 3 L/N volts THD | 4 | Float | % | sí | — | — |
| 30241 | `0x00F0` | Phase 1 Current THD | 4 | Float | % | sí | sí | sí |
| 30243 | `0x00F2` | Phase 2 Current THD | 4 | Float | % | sí | sí | — |
| 30245 | `0x00F4` | Phase 3 Current THD | 4 | Float | % | sí | sí | — |
| 30249 | `0x00F8` | Average line to neutral volts THD | 4 | Float | % | sí | — | sí |
| 30251 | `0x00FA` | Average line current THD | 4 | Float | % | sí | sí | sí |
| 30255 | `0x00FE` | Total system power factor (1) | 4 | Float | Degrees (sic; ver notas) | sí | sí | sí |
| 30259 | `0x0102` | Phase 1 current demand | 4 | Float | A | sí | sí | sí |
| 30261 | `0x0104` | Phase 2 current demand | 4 | Float | A | sí | sí | — |
| 30263 | `0x0106` | Phase 3 current demand | 4 | Float | A | sí | sí | — |
| 30265 | `0x0108` | Maximum phase 1 current demand | 4 | Float | A | sí | sí | sí |
| 30267 | `0x010A` | Maximum phase 2 current demand | 4 | Float | A | sí | sí | — |
| 30269 | `0x010C` | Maximum phase 3 current demand | 4 | Float | A | sí | sí | — |
| 30335 | `0x014E` | Line 1 to line 2 volts THD | 4 | Float | % | sí | sí | — |
| 30337 | `0x0150` | Line 2 to line 3 volts THD | 4 | Float | % | sí | sí | — |
| 30339 | `0x0152` | Line 3 to line 1 volts THD | 4 | Float | % | sí | sí | — |
| 30341 | `0x0154` | Average line to line volts THD | 4 | Float | % | sí | sí | — |
| 30343 | `0x0156` | Total kWh (3) | 4 | Float | kWh | sí | sí | sí |
| 30345 | `0x0158` | Total kVArh (3) | 4 | Float | kVArh | sí | sí | sí |
| 30347 | `0x015A` | L1 import kWh | 4 | Float | kWh | sí | sí | sí |
| 30349 | `0x015C` | L2 import kWh | 4 | Float | kWh | sí | sí | — |
| 30351 | `0x015E` | L3 import kWh | 4 | Float | kWh | sí | sí | — |
| 30353 | `0x0160` | L1 export kWh | 4 | Float | kWh | sí | sí | sí |
| 30355 | `0x0162` | L2 export kWh | 4 | Float | kWh | sí | sí | — |
| 30357 | `0x0164` | L3 export kWh | 4 | Float | kWh | sí | sí | — |
| 30359 | `0x0166` | L1 total kWh | 4 | Float | kWh | sí | sí | sí |
| 30361 | `0x0168` | L2 total kWh | 4 | Float | kWh | sí | sí | — |
| 30363 | `0x016A` | L3 total kWh | 4 | Float | kWh | sí | sí | — |
| 30365 | `0x016C` | L1 import kVArh | 4 | Float | kVArh | sí | sí | sí |
| 30367 | `0x016E` | L2 import kVArh | 4 | Float | kVArh | sí | sí | — |
| 30369 | `0x0170` | L3 import kVArh | 4 | Float | kVArh | sí | sí | — |
| 30371 | `0x0172` | L1 export kVArh | 4 | Float | kVArh | sí | sí | sí |
| 30373 | `0x0174` | L2 export kVArh | 4 | Float | kVArh | sí | sí | — |
| 30375 | `0x0176` | L3 export kVArh | 4 | Float | kVArh | sí | sí | — |
| 30377 | `0x0178` | L1 total kVArh | 4 | Float | kVArh | sí | sí | sí |
| 30379 | `0x017A` | L2 total kVArh | 4 | Float | kVArh | sí | sí | — |
| 30381 | `0x017C` | L3 total kVArh | 4 | Float | kVArh | sí | sí | — |
| 30385 | `0x0180` | resettable total active energy | 4 | Float | kWh | sí | sí | sí |
| 30387 | `0x0182` | resettable total reactive energy | 4 | Float | kVArh | sí | sí | sí |
| 30389 | `0x0184` | resettable import active energy | 4 | Float | kWh | sí | sí | sí |
| 30391 | `0x0186` | resettable export active energy | 4 | Float | kWh | sí | sí | sí |
| 30393 | `0x0188` | resettable import reactive energy | 4 | Float | kVArh | sí | sí | sí |
| 30395 | `0x018A` | resettable export reactive energy | 4 | Float | kVArh | sí | sí | sí |

**Notas de la tabla de entrada** `[p. 6]`:

1. El factor de potencia tiene el signo ajustado para indicar la dirección de la corriente: positivo = corriente directa (forward); negativo = corriente inversa (reverse).
2. El cálculo de la demanda de potencia total es **import − export**.
3. `Total kWh` / `Total kVArh` = import + export.
4. La fuente lista `30255` como «Total system power factor (1)» con unidades «Degrees»; se conserva `Degrees (sic; ver notas)` porque parece una errata. Ver [notas-fuente.md](notas-fuente.md).
5. Unidades normalizadas: `kWH` → `kWh`, `Amps` → `A`, `％` → `%`, `None` → `—`. No cambia el significado.
6. La fuente no lista `30045–30046` ni `30089–30100`; se conservan los huecos de dirección tal como aparecen.

## 3. Registros holding (4X) — configuración y lectura/escritura

Los registros holding almacenan la configuración del medidor. Los no listados deben considerarse reservados para el fabricante y no deben modificarse. `[p. 6–9]`

| Dir. 4xxxx/4xxxxx | Inicio hex | Nº param. | Parámetro | Bytes | Formato | Acceso | Rango / valores / notas |
| --- | --- | ---: | --- | ---: | --- | :---: | --- |
| 40001 | `0x0000` | 1 | Demand Time | 4 | Float | R | Read minutes into first demand calculation. When the demand time reaches the demand Period then the demand values are valid. |
| 40003 | `0x0002` | 2 | Demand Period | 4 | Float | R/W | Write demand period: 0, 5,8, 10, 15, 20, 30 or 60 minutes, default 60. Setting the period to 0 will cause the demand to show the current parameter value, and demand max to show the maximum parameter value since last demand reset. |
| 40011 | `0x000A` | 6 | System Type | 4 | Float | R/W | Write system type: 3p4w = 3, 3p3w = 2 & 1p2w= 1 Requires password, see parameter 13 |
| 40013 | `0x000C` | 7 | Pulse output 1 Width | 4 | Float | R/W | Write relay on period in milliseconds: 60, 100 or 200, default 200. |
| 40015 | `0x000E` | 8 | Password Lock | 4 | Float | R | Read password lock status: 0 = locked. 1 = unlocked. |
| 40019 | `0x0012` | 10 | Parity Stop | 4 | Float | R/W | Write the parity/stop bits for MODBUS Protocol, where: 0 = One stop bit and no parity, default. 1 = One stop bit and even parity. 2 = One stop bit and odd parity.3 = Two stop bits and no parity. |
| 40021 | `0x0014` | 11 | Modbus Address | 4 | Float | R/W | Write the Modbus Address address: 1 to 247 for MODBUS Protocol, default 1. Note, both the MODBUS node addresses can be changed via the display setup menus. |
| 40023 | `0x0016` | 12 | Pulse 1 Divisor | 4 | Float | R/W | Write pulse divisor index: n = 1 to 6 1--0.01kwh/imp 2--0.1kwh/imp 3--1kwh/imp 4-10kwh/imp 5-100kwh/imp 6-1000kwh/imp |
| 40025 | `0x0018` | 13 | Password | 4 | Float | R/W | Write password for access to protected registers. Default password is 1000. La sección «Password» de la fuente dice por defecto 0000; la tabla dice 1000. |
| 40029 | `0x001C` | 15 | Baud Rate | 4 | Float | R/W | Write the baud rate for MODBUS Protocol, where: 0 = 2400 baud. 1 = 4800 baud. 2 = 9600 baud, default. 3 = 19200 baud. 4 = 38400 baud. |
| — (derivada: 40053) | `0x0034` | — | CT2 | 4 | Float | R/W | CT 2: 1 or 5. Dirección 4xxxx y nº de parámetro ausentes en la fuente. |
| 40063 | `0x003E` | 32 | CT ratio | 4 | Float | R/W | CT Ratio range:1~2000 CT Ratio= primary current /secondary current Requires password, see parameter 13 (Non MID) |
| — (derivada: 40049) | `0x0030` | — | PT2 | 4 | Float | R/W | PT 2: 230V. Dirección 4xxxx y nº de parámetro ausentes en la fuente. |
| 40065 | `0x0040` | 33 | PT ratio | 4 | Float | R/W | PT Ratio range:1~2000 PT ratio= primary voltage /secondary voltage Requires password, see parameter 13 (Non MID) |
| 40087 | `0x0056` | 44 | Pulse 1 Energy Type | 4 | Float | R/W | Write MODBUS Protocol input parameter for pulse out 1: 37 = total kwh or 39 = total kVarh, default 39. |
| 461457 | `0xF010` | 30729 | Reset | 2 | Hex | W | 00 00: reset the Maximum demand 00 03: reset the resettable energy |
| 464513 | `0xFC00` | 32257 | Serial number | 4 | unsigned int32 | R | Serial number |
| 464515 | `0xFC02` | 32258 | Meter code | 2 | Hex | R | Meter code = 00 79 |
| 464516 | `0xFC03` | 32259 | Software version | 2 | Hex | R | Software version |

**Notas de la tabla holding**:

- La fuente indica que la mayoría de los parámetros son `Length: 4 byte`, `Data Format: Float`. En las filas `CT ratio` y `PT ratio`, el texto «Requires password, see parameter 13 (Non MID)» se ha movido a la columna de notas; el formato sigue siendo Float.
- En la fila `System Type`, la fuente reparte «Length : 4 byte / Data Format : Float» en la página siguiente; se completó el formato en la tabla.
- Las filas `CT2` (`0x0034`) y `PT2` (`0x0030`) no tienen dirección 4xxxx ni número de parámetro en la fuente. Se muestran como derivadas (`40053` y `40049`) solo como ayuda; confirmar con el fabricante.
- `40011` requiere contraseña (parámetro 13), `40063` y `40065` también (no MID).
- `461457` y `464513–464516` usan el rango extendido de 6 dígitos; ver fórmula en la sección 1.
- `40025` (Password) dice por defecto `1000`, pero la sección «Password» `[p. 9]` dice que la contraseña por defecto es `0000`. Ver notas.

### Register Order (orden de registros) `[p. 9]`

- **Normal (por defecto)**: el registro más significativo se envía primero.
- **Reversed**: el registro menos significativo se envía primero.
- Para cambiar el orden, escribir el valor **2141.0** en «este registro»; el instrumento detecta el orden usado y lo aplica a todas las transacciones float.
- La dirección exacta de «Register Order» **no está indicada** en el texto fuente; no se debe asumir una dirección sin confirmarla.

### Password `[p. 9]`

- Algunos parámetros están protegidos; se escribe la contraseña en el registro Password antes de modificarlos.
- El texto de la sección «Password» dice que la contraseña por defecto es **0000**; la tabla del registro 40025 dice **1000**. Discrepancia sin resolver.
- La contraseña expira en **1 minuto** salvo que se lea el registro Password o Password Lock para reiniciar el temporizador.
- Para volver a bloquear: dejar expirar, escribir cualquier valor en Password Lock o ciclar la alimentación.

## 4. Funciones y ejemplos de trama

### 4.1 Códigos de función `[p. 18]`

| Código | Nombre Modbus | Descripción | Uso en SDM630MCT |
| :---: | --- | --- | --- |
| `03` | Read Holding Registers | Lee 4X | Configuración y holding |
| `04` | Read Input Registers | Lee 3X | Magnitudes medidas |
| `08` | Diagnostics | Solo subfunción 0: devuelve el dato de la consulta sin cambios | Prueba de eco |
| `15` (`0x0F`) | Pre-set Multiple Registers | — | **La tabla fuente dice 15, pero el texto y el ejemplo usan `16` (`0x10`) para escribir.** Se documenta `16` como función de escritura. |

### 4.2 Leer tensión L1–N (input register `30001`, función `04`) `[p. 20–21]`

Petición (dirección 1):

| Campo | Hex |
| --- | --- |
| Slave Address | `01` |
| Function | `04` |
| Starting Address High / Low | `00 00` |
| Number of Points High / Low | `00 02` |
| Error Check Low / High | `71 CB` |

```text
Petición : 01 04 00 00 00 02 71 CB
Respuesta: 01 04 04 43 66 33 34 1B 38   → 230,2 V
```

`43 66 33 34` como IEEE 754 big-endian = **230,2 V**. La trama de respuesta incluye `01` dirección, `04` función, `04` bytes, 4 bytes de dato y CRC `1B 38`.

### 4.3 Leer Demand Time (holding `40001`, función `03`) `[p. 21]`

```text
Petición : 01 03 00 00 00 02 C4 0B
Respuesta: 01 03 04 3F 80 00 00 F7 CF   → 1,0
```

`3F 80 00 00` = **1,0** (minutos).

### 4.4 Escribir Demand Period = 60 (holding `40003`, función `16`) `[p. 21–22]`

```text
Petición : 01 10 00 02 00 02 04 42 70 00 00 67 D5
Respuesta: 01 10 00 02 00 02 E0 08
```

- `10` = función 16 decimal.
- Dirección inicial `0x0002` (40003), 2 registros, 4 bytes de dato: `42 70 00 00` = **60,0**.
- La respuesta confirma dirección inicial y cantidad de registros.

### 4.5 Respuesta de excepción `[p. 22–23]`

Si el esclavo no soporta la función solicitada:

```text
Petición (ejemplo): 01 10 ...
Respuesta         : 01 90 01 8D C0
```

- `90` = `0x10 OR 0x80` (función original con el bit más significativo puesto).
- `01` = código de excepción «Illegal Function».
- La respuesta de excepción tiene: dirección, función+0x80, código de error, CRC de 2 bytes.

### 4.6 Diagnóstico, función `08`, subfunción 0 `[p. 23–24]`

```text
Petición : 01 08 00 00 AA 55 5E 94
Respuesta: 01 08 00 00 AA 55 5E 94
```

- Solo se soporta la subfunción `0` («Return Query Data»).
- Deben enviarse exactamente 2 bytes de datos (un registro): aquí `AA 55`.
- La respuesta devuelve los mismos bytes.

### 4.7 Códigos de excepción `[p. 23]`

| Código | Nombre | Descripción |
| :---: | --- | --- |
| `01` | Illegal Function | Función no soportada por el producto |
| `02` | Illegal Data Address | Dirección inválida o intento de leer/escribir parte de un float |
| `03` | Illegal Data Value | Valor inválido para una variable float |
| `05` | Slave Device Failure | Error al guardar una actualización de configuración |

Si hay error de paridad o CRC, el esclavo no responde. Si no puede procesar la consulta, responde con excepción.

## 5. Formato IEEE 754 y orden de bytes

- Cada valor float se transmite en 4 bytes: `Data Hi Reg, Hi Byte`, `Data Hi Reg, Lo Byte`, `Data Lo Reg, Hi Byte`, `Data Lo Reg, Lo Byte` `[p. 18–20]`.
- Bits: `S EEEEEEEE MMMMMMMM MMMMMMMM MMMMMMMM`; signo (1 bit), exponente (8 bits, sesgo 127), mantisa normalizada (23 bits almacenados; 24º bit implícito 1) `[p. 18–19]`.
- Ejemplo: **240,5** = `43 70 80 00` `[p. 19]`.
- Ejemplo de respuesta real: **230,2 V** = `43 66 33 34` `[p. 20–21]`.
- Los valores de energía y potencia pueden ser negativos según el signo IEEE 754; no hay escala adicional.

## 6. Aspectos de la red RS485 `[p. 1, p. 9–12]`

- Medio: RS485 diferencial, semidúplex, 2 hilos + pantalla.
- Todos los `A` juntos, todos los `B` juntos, pantalla a `Gnd`.
- Longitud máxima: **1200 m**; máximo **32 nodos eléctricos** incluyendo el controlador.
- Terminación: 120 Ω, 0,25 W mínimo, en ambos extremos.
- No se recomienda estrella ni derivaciones; máximo 2 hilos por terminal.
- La sección 2 incluye información general de otras familias Eastron; el intervalo de 60 ms de `[p. 15]` se atribuye a los modelos Eastron 1000 y 2000, no necesariamente al SDM630MCT.

## 7. Resumen de discrepancias críticas

| Tema | Discrepancia | Acción recomendada |
| --- | --- | --- |
| Límite de lectura | 30 valores / 60 registros vs 40 parámetros | Usar 30 valores / 60 registros |
| Baudios | El texto de p. 15 dice 4800, 9600, 19200, 38400 y luego «no soporta 38400, ofrece 2400»; el registro 40029 lista 2400–38400 | Verificar con el equipo; usar 9600 por defecto |
| Contraseña | Registro 40025: 1000; sección Password: 0000 | Probar 1000 y 0000; confirmar con fabricante |
| Función de escritura | Tabla de funciones lista 15; texto/ejemplo usan 16 | Usar 16 (`0x10`) |
| Unidad de 30255 | «Total system power factor» con unidades «Degrees» | Probable errata; validar contra lectura real |
| CT2 / PT2 | Sin dirección 4xxxx ni nº de parámetro | Direcciones derivadas 40053 / 40049 solo como referencia |
| Register Order | No se indica la dirección del registro | No asumir dirección; consultar documentación del fabricante |
| `40011`, `40063`, `40065` | La fuente omite Length/Format en la misma celda o los reparte en la página siguiente | Completado como Float de 4 bytes según el resto de la tabla |

El detalle completo está en [notas-fuente.md](notas-fuente.md).

## 8. Fuentes

- `SDM630MCT_MODBUS.pdf`, secciones 1–3, páginas 1–24.
- Tablas extraídas directamente del PDF y validadas contra el texto extraído con PyMuPDF.
- Validación CRC: [anexos/crc-referencias.md](../anexos/crc-referencias.md).
