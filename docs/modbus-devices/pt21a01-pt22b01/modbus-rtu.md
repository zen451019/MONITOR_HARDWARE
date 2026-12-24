---
device_family: "PT2x"
models: ["PT21A01", "PT22B01"]
document: "protocolo Modbus RTU"
protocol: "Modbus RTU sobre RS485"
source: "PT21A01 PT22B01 RS485 PT100  manual(en)/PT21A01 PT22B01 Modbus RTU Protocol.docx"
default_serial: "9600 bps, N, 8, 1"
---

# PT21A01 / PT22B01 — Protocolo Modbus RTU

> Fuente: `PT21A01 PT22B01 Modbus RTU Protocol.docx`, complementado por las instrucciones de PT21A01 y PT22B01. Ambos modelos comparten este protocolo. Las tramas de ejemplo se validaron con CRC-16/Modbus; la única excepción se indica en la sección de temperatura.

## 1. Resumen de comunicación

| Parámetro | Valor |
| --- | --- |
| Interfaz | RS485, 2 hilos (`A+`, `B-`) |
| Protocolo | Modbus RTU |
| Canales | 1 canal PT100 (la fuente lo llama indistintamente CH0 o canal 1) |
| Serie por defecto | **9600 bps, N, 8, 1** (sin paridad) |
| Dirección por defecto | No indicada explícitamente; los ejemplos usan dirección `1` |
| Lectura | Función `03` (Read Holding Registers) |
| Escritura | Funciones `06` (un registro) y `16` / `0x10` (múltiples registros) |
| Orden de bytes | Big-endian: byte alto primero, byte bajo después |
| Registros de 16 bits | Cada parámetro ocupa 2 bytes (1 registro Modbus) |

La fuente no documenta una dirección por defecto; se usa `1` en todos los ejemplos. Las instrucciones indican hasta 247 módulos en cascada y recomiendan repetidor RS485 con más de 16. Ver [notas-fuente.md](notas-fuente.md) por los rangos de dirección contradictorios.

## 2. Mapa de registros

La columna «PLC 4xxxx» se deriva con la convención `40001 + offset`; la fuente solo muestra explícitamente `0x00FB → 40252`, que coincide con esa convención. Las direcciones derivadas se marcan con `†`.

| Dirección hex (dec) | PLC 4xxxx | Registro | Bytes | Tipo / escala | Valores / notas | Acceso |
| --- | --- | --- | ---: | --- | --- | :---: |
| `0x0000` (0) | 40001† | Temperatura | 2 | Entero con signo, 0,1 °C | Temperatura del PT100. `0x00DB` = 219 → 21,9 °C; `0xFF90` = −112 → −11,2 °C. | R (`03`) |
| `0x0020` (32) | 40033† | Resistencia PT100 | 2 | Entero sin signo, 0,1 Ω | `0x0464` = 1124 → 112,4 Ω. La fuente lo llama CH0 en la tabla y «canal 1» en el ejemplo. | R (`03`) |
| `0x0040` (64) | 40065† | Corrección de temperatura | 2 | Entero con signo, 0,1 °C | Se escribe la temperatura correcta cuando hay desviación. La lectura devuelve `0xFFFF`; no es una medición. | R/W* (`03`/`06`/`16`) |
| `0x0060` (96) | 40097† | Corrección de resistencia PT100 | 2 | Entero sin signo, 0,1 Ω | Se escribe la resistencia correcta cuando hay desviación. La lectura devuelve `0xFFFF`; no es una medición. | R/W* (`03`/`06`/`16`) |
| `0x00F9` (249) | 40250† | Unidad de temperatura | 2 | Código | `0` = grados Celsius (°C); `1` = grados Fahrenheit (°F). | R/W (`03`/`06`/`16`) |
| `0x00FA` (250) | 40251† | Autoinforme de temperatura | 2 | Segundos | `0` = función de consulta (por defecto); `1–255` = reporte automático cada N segundos (máximo 255 s). Ver nota de tamaño de campo. | R/W (`03`/`06`/`16`) |
| `0x00FB` (251) | 40252 | Reset de datos de fábrica | 2 | Comando | Escribir `0000` a `0x00FB`: `FF 06 00 FB 00 00 ED E5` a la velocidad actual. | W (`06`) |
| `0x00FC` (252) | 40253† | Retardo de retorno | 2 | Milisegundos | `0–1000` ms; tiempo entre recibir la orden y devolver los datos. | R/W (`03`/`06`/`16`) |
| `0x00FD` (253) | 40254† | Dirección RS485 | 2 | Dirección | Leer con dirección broadcast `0xFF`; escribir `1–254`. Solo un módulo en el bus al usar broadcast. | R/W (`03`/`06`/`16`) |
| `0x00FE` (254) | 40255† | Velocidad | 2 | Código | `0`=1200, `1`=2400, `2`=4800, `3`=9600 (defecto), `4`=19200, `5`=38400, `6`=57600, `7`=115200, `8`=reset de fábrica. El cambio se aplica al re-alimentar. | R/W (`03`/`06`/`16`) |
| `0x00FF` (255) | 40256† | Paridad | 2 | Código | `0` = sin paridad, `1` = par, `2` = impar. | R/W (`03`/`06`/`16`) |

`*` La tabla de la fuente los marca R/W con lectura `03` y escritura `06`/`16`; al leerlos devuelven `0xFFFF`. Se usan como registros de escritura de calibración.

### Notas del mapa

- La fuente separa los registros en «Read-only register, Read Function code is 03» (`0x0000`, `0x0020`) y «Read/write register; Read function code is 03, Write function code is 06 and 16 (0x10)» (`0x0040`, `0x0060`, `0x00F9`–`0x00FF`).
- **Autoinforme `0x00FA`**: la tabla de registros y las tramas de ejemplo usan 2 bytes (`00 01` para 1 s); el texto de «Setting Content» dice «1Bytes». En Modbus, el valor viaja como un registro de 16 bits; se documenta como un registro (2 bytes en la trama) con valor 0–255.
- **Reset de fábrica**: hay tres mecanismos en la fuente: (1) escribir `00 00` en `0x00FB` con dirección broadcast `FF`; (2) escribir código `8` en `0x00FE` (velocidad); (3) cortocircuitar `RES` durante 5 s y re-alimentar. Ver [notas-fuente.md](notas-fuente.md).

## 3. Decodificación de valores

### Temperatura (`0x0000`)

1. Leer 1 registro con función `03`.
2. Interpretar los 2 bytes como entero con signo de 16 bits en complemento a dos (big-endian).
3. Dividir entre 10. El resultado está en °C (salvo que la unidad se haya cambiado a °F con `0x00F9`).

Equivalencias de la fuente:

| Hex | Decimal con signo | Temperatura |
| --- | ---: | ---: |
| `0x00DB` | 219 | 21,9 °C |
| `0xFF90` | −112 | −11,2 °C |

La fuente lo expresa como «si el bit más alto es 1, restar 65536»; matemáticamente es la interpretación estándar de `int16`.

### Resistencia PT100 (`0x0020`)

1. Leer 1 registro con función `03`.
2. Interpretar como entero sin signo de 16 bits.
3. Dividir entre 10 para obtener ohmios.

Ejemplo: `0x0464` = 1124 → 112,4 Ω.

### Correcciones (`0x0040`, `0x0060`)

- `0x0040`: se escribe la temperatura correcta en unidades de 0,1 °C, con signo (`int16`).
- `0x0060`: se escribe la resistencia correcta en unidades de 0,1 Ω, sin signo.
- Al leer estos registros la fuente indica que devuelven `0xFFFF`; no usarlos como lectura de proceso.

## 4. Comandos y ejemplos

Todas las tramas usan CRC-16/Modbus al final, en orden bajo-alto. Las tramas marcadas como verificadas tienen CRC correcto.

### 4.1 Leer temperatura (`0x0000`)

```text
Petición : 01 03 00 00 00 01 84 0A
Respuesta: 01 03 02 00 DB F8 1F        → 21,9 °C
```

La respuesta positiva se decodifica como se indicó arriba.

La fuente muestra también una respuesta negativa:

```text
Fuente   : 01 03 02 FF 90 F2 3F        → CRC INVÁLIDO
Correcta : 01 03 02 FF 90 F9 D8        → −11,2 °C (CRC calculado)
```

El CRC `F2 3F` de la fuente no corresponde a la trama; el CRC-16/Modbus correcto para `01 03 02 FF 90` es `F9 D8` (bytes `F9 D8`). El significado (`FF90` → −11,2 °C) sí es correcto.

### 4.2 Leer resistencia PT100 (`0x0020`)

```text
Petición : 01 03 00 20 00 01 85 C0
Respuesta: 01 03 02 04 64 BB 6F        → 112,4 Ω
```

### 4.3 Leer la dirección RS485 por broadcast (`0x00FD`)

```text
Petición : FF 03 00 FD 00 01 00 24
Respuesta: FF 03 02 00 01 50 50        → dirección actual = 1
```

> La fuente advierte que con este comando solo puede haber **un módulo de temperatura** en el bus RS485; con más de uno se produce un error.

### 4.4 Escribir la dirección RS485 (`0x00FD`)

Cambiar de dirección 1 a dirección 3:

```text
01 06 00 FD 00 03 58 3B               → la respuesta es idéntica
```

### 4.5 Leer y escribir velocidad (`0x00FE`)

Leer:

```text
Petición : 01 03 00 FE 00 01 E5 FA
Respuesta: 01 03 02 00 03 F8 45        → código 3 = 9600 bps
```

Escribir 4800 bps (código 2):

```text
01 06 00 FE 00 02 69 FB               → la respuesta es idéntica
```

Restablecer de fábrica con código 8:

```text
01 06 00 FE 00 08 E9 FC
```

> La velocidad se actualiza cuando el módulo se vuelve a alimentar. El código `8` restaura los valores de fábrica.

### 4.6 Corrección de temperatura (`0x0040`)

- Temperatura correcta +25,5 °C → `25,5 × 10 = 255 = 0x00FF`.
- Temperatura correcta −12,1 °C → `65536 − 121 = 65415 = 0xFF87`.

```text
+25,5 °C: 01 06 00 40 00 FF C8 5E      → la respuesta es idéntica
−12,1 °C: 01 06 00 40 FF 87 89 8C      → la respuesta es idéntica
```

### 4.7 Corrección de resistencia PT100 (`0x0060`)

Resistencia correcta 100,0 Ω → `1000 = 0x03E8`:

```text
01 06 00 60 03 E8 89 6A               → la respuesta es idéntica
```

### 4.8 Autoinforme de temperatura (`0x00FA`)

Leer estado:

```text
Petición : 01 03 00 FA 00 01 A4 3B
Respuesta: 01 03 02 00 00 B8 44        → 0 = modo consulta
```

Activar reporte automático cada N segundos (el CRC de cada trama fue verificado):

| Intervalo | Trama a enviar desde dirección 1 |
| ---: | --- |
| 1 s | `01 06 00 FA 00 01 68 3B` |
| 2 s | `01 06 00 FA 00 02 28 3A` |
| 3 s | `01 06 00 FA 00 03 E9 FA` |
| 4 s | `01 06 00 FA 00 04 A8 38` |
| 5 s | `01 06 00 FA 00 05 69 F8` |
| 10 s | `01 06 00 FA 00 0A 29 FC` |
| Desactivar (0) | `01 06 00 FA 00 00 A9 FB` |

La respuesta a cada escritura es idéntica a la trama enviada. Rango máximo: 255 segundos.

### 4.9 Paridad (`0x00FF`)

Leer paridad actual:

```text
Petición : 01 03 00 FF 00 01 B4 3A
Respuesta: 01 03 02 00 00 B8 44        → 0 = sin paridad
```

Configurar paridad par (`1`):

```text
01 06 00 FF 00 01 78 3A               → la respuesta es idéntica
```

Valores: `0` sin paridad, `1` par, `2` impar.

### 4.10 Retardo de retorno (`0x00FC`)

Leer:

```text
Petición : 01 03 00 FC 00 01 44 3A
Respuesta: 01 03 02 00 00 B8 44        → 0 ms
```

Configurar 200 ms (`0x00C8`):

```text
01 06 00 FC 00 C8 48 6C               → la respuesta es idéntica
```

Rango: 0–1000 ms.

### 4.11 Unidad de temperatura (`0x00F9`)

Leer:

```text
Petición : 01 03 00 F9 00 01 54 3B
Respuesta: 01 03 02 00 00 B8 44        → 0 = Celsius
```

Configurar Fahrenheit (`1`):

```text
01 06 00 F9 00 01 98 3B               → la respuesta es idéntica
```

Valores: `0` Celsius, `1` Fahrenheit.

### 4.12 Reset de fábrica (`0x00FB`)

```text
FF 06 00 FB 00 00 ED E5               → la respuesta es idéntica
```

- Se envía con dirección broadcast `FF` y valor `0000` a la velocidad actual.
- Por hardware: cortocircuitar el jumper `RES` durante 5 s y volver a alimentar; el módulo se reinicia automáticamente a los 5 s.

## 5. Secuencia mínima de lectura

1. Configurar el maestro en **9600 bps, 8N1** y dirección `1` (o la dirección configurada).
2. Leer temperatura: `01 03 00 00 00 01 84 0A`; decodificar como `int16 / 10`.
3. Opcional: leer resistencia: `01 03 00 20 00 01 85 C0`; decodificar como `uint16 / 10`.
4. No leer `0x0040` u `0x0060` esperando la medición: son registros de corrección y devuelven `0xFFFF`.
5. Para cambiar configuración usar `06` (un registro). Los cambios de velocidad/paridad se aplican al re-alimentar.

## 6. Fuentes y notas

- Fuente primaria: `PT21A01 PT22B01 Modbus RTU Protocol.docx`.
- Instrucciones de producto: `PT21A01 1CH PT100  RS485 sensor Instructions.docx` y `PT22B01 1CH PT100  RS485 sensor Instructions.docx`.
- Erratas y discrepancias: [notas-fuente.md](notas-fuente.md).
- Validación CRC: [anexos/crc-referencias.md](../anexos/crc-referencias.md).
