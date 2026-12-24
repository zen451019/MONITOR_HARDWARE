---
device: "N4C"
models: ["N4CID08", "N4CIE16", "N4CIF24"]
document: "protocolo Modbus RTU"
protocol: "Modbus RTU sobre RS485"
source: "N4CID08 N4CIE16 N4CIF24 Manual/N4CID08 N4CIE16 N4CIF24 MODBUS RTU Commamd.pdf"
pages: 9
default_serial: "9600 bps, 8N1"
---

# N4C — Protocolo Modbus RTU

> Fuente: `N4CID08 N4CIE16 N4CIF24 MODBUS RTU Commamd.pdf` (9 páginas). Las páginas de la fuente se indican como `[p. N]`. Las tramas de ejemplo fueron verificadas con CRC-16/Modbus; ver [anexos/crc-referencias.md](../anexos/crc-referencias.md).

## 1. Reglas generales [p. 1]

- Los comandos Modbus se escriben en **hexadecimal**.
- La dirección de esclavo debe coincidir con la configurada. La dirección actual puede consultarse con la trama de broadcast:
  - `FF 03 00 FD 00 01 00 24`
- La velocidad y la paridad del maestro y del esclavo deben coincidir.
- **Por defecto**: 9600 bps, 8 bits de datos, sin paridad, 1 bit de parada (`9600 8N1`).
- Las tramas de ejemplo usan la dirección de esclavo `1`; el manual no documenta de forma explícita la dirección por defecto.
- El protocolo no documenta CRC en los ejemplos de estructura; los CRC de las tramas completas sí se muestran y se validaron.

## 2. Modelos y canales [p. 1]

| Modelo | ID de producto | Canales de corriente | Canales de tensión | Asignación de canales |
| --- | ---: | ---: | ---: | --- |
| **N4CID08** | 2508 | 8 | 0 | CH1–CH8: 0–20 mA |
| **N4CIE16** | 2516 | 15 | 1 | CH1–CH15: 0–20 mA; CH16: 0–30 V |
| **N4CIF24** | 2524 | 22 | 2 | CH1–CH22: 0–20 mA; CH23–CH24: 0–30 V |

Notas:

- La tabla original también incluye una columna «Channels» con valores 16, 32 y 48 para N4CID08, N4CIE16 y N4CIF24 respectivamente. La fuente no explica esa columna y no coincide con los canales físicos del manual; no usarla para dimensionar el mapa.
- En la tabla de registros, el fabricante llama a los productos `N4AIA08`, `N4AIB16` y `N4AIC24` (versión de bornera compatible) pero con los mismos ID 2508/2516/2524. Ver [notas-fuente.md](notas-fuente.md).

## 3. Códigos de función soportados [p. 1]

| Código | Dirección PLC base | Rango de registro | Uso |
| :---: | ---: | --- | --- |
| `04` | 30001 | `0x0000–0x0017` (0–23) | Leer entradas analógicas (AI) |
| `03` | 40001 | `0x0080–0x00FF` (128–255) | Leer registros de función especial y espejo AI |
| `06` | 40001 | `0x0080–0x00FF` (128–255) | Escribir un registro de función especial |
| `16` (`0x10`) | 40001 | `0x0080–0x00FF` (128–255) | Escribir múltiples registros de función especial |

> La fuente escribe el rango `0x0000-0x00017`; se normaliza como `0x0000–0x0017`.
>
> La fuente escribe funciones de escritura como `0x06/0x16` en algunas secciones; el código correcto de «Write Multiple Registers» es `0x10` (16 decimal), y así aparece en la tabla inicial. Los ejemplos usan `06` para escrituras de un registro.

## 4. Mapa de registros

### 4.1 Entradas analógicas — lectura con `04` (3xxxx) [p. 1, p. 4]

Un registro de 16 bits por canal, **sin signo**, con resolución de **0,01 mA** o **0,01 V**.

| Dirección hex (dec) | PLC 3xxxx | Contenido | N4CID08 | N4CIE16 | N4CIF24 | Acceso |
| --- | --- | --- | --- | --- | --- | :---: |
| `0x0000–0x0007` (0–7) | 30001–30008 | Canales de corriente | CH1–CH8 | CH1–CH8 | CH1–CH8 | R |
| `0x0008–0x000E` (8–14) | 30009–30015 | Canales de corriente | — | CH9–CH15 | CH9–CH15 | R |
| `0x000F` (15) | 30016 | Canal de tensión | — | CH16 | CH16 | R |
| `0x0010–0x0015` (16–21) | 30017–30022 | Canales de corriente | — | — | CH17–CH22 | R |
| `0x0016–0x0017` (22–23) | 30023–30024 | Canales de tensión | — | — | CH23–CH24 | R |

- Rango genérico de la fuente: `0x0000–0x0017` (0–23), unidad 0,01 mA / 0,01 V `[p. 1]`.
- La conversión es `valor_hex / 100` → mA o V. Ejemplo: `0x018B` = 395 → **3,95 mA** `[p. 4]`.
- El ejemplo documenta lecturas de hasta 8 registros (`Read number: 0x0001–0x0008`); no se documenta explícitamente el máximo para E16/F24.

### 4.2 Espejo de entradas analógicas en 4xxxx — lectura con `03` [p. 2, p. 4]

Las mismas entradas analógicas están mapeadas en el rango 4xxxx. Un registro de 16 bits por canal, unidad **0,01 mA / 0,01 V**. El ejemplo `[p. 4]` muestra `0x00A0–0x00A7` con PLC `40161–40168`; el rango completo se deriva sumando el offset a 40001.

| Dirección hex (dec) | PLC 4xxxx | Contenido | N4CID08 | N4CIE16 | N4CIF24 | Acceso |
| --- | --- | --- | --- | --- | --- | :---: |
| `0x00A0–0x00A7` (160–167) | 40161–40168 | Canales de corriente | CH1–CH8 | CH1–CH8 | CH1–CH8 | R |
| `0x00A8–0x00AE` (168–174) | 40169–40175 | Canales de corriente | — | CH9–CH15 | CH9–CH15 | R |
| `0x00AF` (175) | 40176 | Canal de tensión | — | CH16 | CH16 | R |
| `0x00B0–0x00B5` (176–181) | 40177–40182 | Canales de corriente | — | — | CH17–CH22 | R |
| `0x00B6–0x00B7` (182–183) | 40183–40184 | Canales de tensión | — | — | CH23–CH24 | R |

### 4.3 Factor de corrección / escala AI [p. 2, p. 5]

| Dirección hex (dec) | PLC 4xxxx (derivada) | Contenido | Valor | Acceso |
| --- | --- | --- | --- | :---: |
| `0x00C0–0x00D7` (192–215) | 40193–40216 | Factor de escala de las entradas analógicas (un registro por canal) | Sin signo; `1000` = 1:1 (valor por defecto), `1010` = +1 %, `990` = −1 % | R/W |

- La fuente indica que se usa para corregir cuando la desviación de la lectura es mayor que 1 % `[p. 2]`.
- La explicación mezcla «corriente» y «tensión»; el ejemplo usa tensión. Ver [notas-fuente.md](notas-fuente.md).
- Escritura con `06` o `16`; lectura con `03`.

### 4.4 Registros de función especial [p. 2–3]

| Dirección hex (dec) | PLC 4xxxx | Nombre | Valores / notas | Acceso |
| --- | --- | --- | --- | :---: |
| `0x00F6` (246) | 40247 (derivada) | Autoinforme analógico | `0` = consulta (por defecto); `1–255` = reporte automático cada N segundos (máx. 255 s). La nota de la fuente dice que se reportan los registros 160–167 (`0x00A0–0x00A7`); no aclara el comportamiento con E16/F24. | R/W |
| `0x00F7` (247) | 40248 (derivada) | ID de producto | Entero 0–65535. Valores: `2508` (N4CID08 / N4AIA08), `2516` (N4CIE16 / N4AIB16), `2524` (N4CIF24 / N4AIC24). | R |
| `0x00FB` (251) | 40252 | Reset de fábrica | Escritura con `06`/`16`; ejemplo: `FF 06 00 FB 00 00 ED E5` (dirección broadcast `FF`, valor `0000`). También: jumper `RES` 5 s y re-alimentar. La tabla lo marca R/W, pero solo se documenta escritura. | R/W* |
| `0x00FC` (252) | 40253 | Tiempo de retorno | `0–25`; unidad **40 ms**; `5` = 200 ms; máximo 1000 ms. Si se escribe un valor > 25, el retardo se reinicializa a 0. | R/W |
| `0x00FD` (253) | 40254 | Dirección RS485 | Lectura: broadcast `FF 03 00 FD 00 01 00 24`. Escritura: valores `1–248` según `[p. 6]`; la tabla de `[p. 1]` habla de `0x01–0x3F` para otras operaciones. Con broadcast, solo puede haber un módulo en el bus. | R/W |
| `0x00FE` (254) | 40255 | Velocidad | `0`=1200, `1`=2400, `2`=4800, `3`=9600 (defecto), `4`=19200, `5`=38400, `6`=57600, `7`=115200, `8`=reset de fábrica (otros valores también reinician según la tabla). El cambio se aplica tras re-alimentar. | R/W |
| `0x00FF` (255) | 40256 | Paridad | `0`=sin paridad, `1`=par, `2`=impar. El cambio se aplica tras re-alimentar; valores >2 vuelven a `0` (sin paridad) al re-alimentar. | R/W |

`*` La fuente marca R/W en la tabla de `[p. 2]`, pero la descripción y los ejemplos de `[p. 9]` solo muestran escritura.

## 5. Comandos y ejemplos

Todas las tramas de esta sección tienen CRC-16/Modbus válido (verificado). Los bytes se muestran en hexadecimal, con el CRC al final en orden bajo-alto.

### 5.1 Leer entradas analógicas con `04`

Estructura de petición: `[dir][04][addr_hi][addr_lo][cant_hi][cant_lo][crc_lo][crc_hi]`.

Ejemplo: leer los 8 primeros canales (CH8 = 3,95 mA; el resto 0 mA) `[p. 4]`:

```text
Petición : 01 04 00 00 00 08 F1 CC
Respuesta: 01 04 10 00 00 00 00 00 00 00 00 00 00 00 00 00 00 01 8B 14 DB
```

- `01` dirección, `04` función, `10` = 16 bytes de datos (8 registros).
- CH8 = `0x018B` = 395 → 3,95 mA.

### 5.2 Leer el espejo AI con `03` (dirección `0x00A0`)

```text
Petición : 01 03 00 A0 00 08 44 2E
Respuesta: 01 03 10 00 00 00 00 00 00 00 00 00 00 00 00 00 00 01 8B A5 AE
```

- CH8 = `0x018B` = 395 → 3,95 mA.

### 5.3 Ajustar el factor de escala AI (`0x00C0…`)

- Ejemplo 1: lectura de 4,00 V cuando el valor real es 5,00 V → factor `1250` = `0x04E2` en el registro del canal 1 (`0x00C0`) `[p. 5]`.
- Ejemplo 2: lectura de 5,00 V cuando el valor real es 4,00 V → factor `800` = `0x0320` en el registro del canal 2 (`0x00C1`) `[p. 5]`.

```text
Canal 1, factor 1250: 01 06 00 C0 04 E2 0B 7F   (la respuesta es idéntica)
Canal 2, factor  800: 01 06 00 C1 03 20 D9 1E   (la respuesta es idéntica)
```

> Las frases de la fuente «07 means channel 1» y «08 means channel 2» no son coherentes con las direcciones usadas: `0x00C0` corresponde al canal 1 y `0x00C1` al canal 2. Se conservan las tramas, que sí son válidas.

### 5.4 Leer y escribir la dirección RS485 (`0x00FD`)

Leer la dirección actual usando broadcast `FF`:

```text
Petición : FF 03 00 FD 00 01 00 24
Respuesta: FF 03 02 00 01 50 50
```

La respuesta indica dirección actual `0x0001`.

Escribir dirección `0x0002` conociendo la actual (`1`) o por broadcast:

```text
Desde dirección 1 : 01 06 00 FD 00 02 99 FB
Por broadcast     : FF 06 00 FD 00 02 8C 25
```

> Precaución `[p. 6]`: con el comando de broadcast solo debe haber un módulo en el bus RS485; con más de uno se produce un error. Ver también los rangos de dirección en [notas-fuente.md](notas-fuente.md).

### 5.5 Leer y escribir la velocidad (`0x00FE`)

Leer velocidad actual:

```text
Petición : 01 03 00 FE 00 01 E5 FA
Respuesta: 01 03 02 00 03 F8 45
```

`00 03` = código 3 = 9600 bps.

Escribir 4800 bps (código 2):

```text
01 06 00 FE 00 02 69 FB   (la respuesta es idéntica)
```

Restablecer valores de fábrica mediante código 8:

```text
01 06 00 FE 00 08 E9 FC
```

> El cambio de velocidad solo se aplica después de volver a alimentar el módulo `[p. 7]`.

### 5.6 Tiempo de retorno (`0x00FC`)

Fórmula: `tiempo_ms = valor × 40`. Ejemplo para 200 ms: valor `5`.

```text
01 06 00 FC 00 05 89 F9   (200 ms; la respuesta es idéntica)
01 06 00 FC 00 20 48 22   (valor 32 > 25: reinicializa el retardo a 0)
```

### 5.7 Paridad (`0x00FF`)

Configurar paridad par (`1`):

```text
01 06 00 FF 00 01 78 3A   (la respuesta es idéntica)
```

Valores: `0` sin paridad, `1` par, `2` impar. El cambio se aplica tras re-alimentar; si se ajusta un valor >2, al re-alimentar vuelve a `0` (sin paridad) `[p. 8]`.

### 5.8 Reset de fábrica (`0x00FB`)

```text
FF 06 00 FB 00 00 ED E5   (la respuesta es idéntica)
```

- Por hardware: unir el jumper `RES` de la placa durante 5 s y volver a alimentar `[p. 9]`.

## 6. Secuencia mínima de lectura

1. Configurar el maestro en **9600 8N1** y dirección de esclavo `1` (o la dirección configurada).
2. Leer las entradas actuales con `04` desde `0x0000` (por ejemplo, 8 canales en N4CID08: `01 04 00 00 00 08 F1 CC`).
3. Decodificar cada registro como entero sin signo de 16 bits y dividir entre 100 para obtener mA o V.
4. Si se necesita el espejo 4xxxx, leer con `03` desde `0x00A0`.
5. Cualquier escritura de configuración debe respetar la dirección, baudios y paridad activos; los cambios de baudios/paridad requieren re-alimentación.

## 7. Fuentes y discrepancias

- Fuente primaria: `N4CID08 N4CIE16 N4CIF24 MODBUS RTU Commamd.pdf` `[p. 1–9]`.
- Las discrepancias (rangos de dirección, función `0x16` vs `0x10`, corrección de escala, tensión 0–30 V vs 0–5/0–10/0–30 V, etc.) se detallan en [notas-fuente.md](notas-fuente.md).
- Validación de CRC: [anexos/crc-referencias.md](../anexos/crc-referencias.md).
