---
document: "configuraciones de Modbus Poll"
tools: ["Modbus Poll (vendor)"]
---

# Anexo — Configuraciones de Modbus Poll (`.mbp` / `.mbw`)

Los paquetes del fabricante incluyen archivos binarios de **Modbus Poll** (`.mbp` = definición de sondeo; `.mbw` = workspace). No se ejecutaron los instaladores ni los ejecutables incluidos. Los valores de la tabla se obtuvieron leyendo el encabezado binario de cada `.mbp`:

- Offset `4` (`uint32` little-endian): dirección inicial.
- Offset `8` (`uint32`): código de función.
- Offset `12` (`uint32`): cantidad de registros.
- Offset `16` (`uint32`): intervalo de sondeo en ms (**interpretación inferida** por el patrón y la coherencia con la herramienta).
- Otros campos del encabezado (`1`, `0`, `1`) no se decodificaron; no se usan para derivar dirección de esclavo.

> Estos archivos son **ejemplos de configuración del proveedor**, no fuente normativa. El mapa canónico es el `modbus-rtu.md` de cada dispositivo. La interpretación de los campos del encabezado no está documentada por el fabricante.

## N4C — `N4AIA08 N4AIB16 N4AIC24 poll/`

| Archivo | Dirección inicial | Función | Cantidad | Intervalo (inferido) | Región que cubre | Uso esperado |
| --- | --- | :---: | ---: | ---: | --- | --- |
| `Mbpoll1.mbp` | `0x00F6` | `03` | 10 | 1000 ms | `0x00F6–0x00FF` | Configuración: autoinforme, ID, reset, retardo, dirección, baudios, paridad. Incluye `0x00F8–0x00FA`, no documentados en el mapa. |
| `Mbpoll2.mbp` | `0x0000` | `04` | 24 | 100 ms | `0x0000–0x0017` | Lectura de las 24 entradas analógicas (ventana máxima de N4CIF24). |
| `Mbpoll3.mbp` | `0x00A0` | `03` | 24 | 1000 ms | `0x00A0–0x00B7` | Lectura del espejo 4xxxx de las entradas analógicas. |
| `Mbpoll4.mbp` | `0x00C0` | `03` | 24 | 1000 ms | `0x00C0–0x00D7` | Lectura de los 24 factores de corrección/escala. |
| `resume.mbw` | — | — | — | — | — | Workspace que referencia `Mbpoll1.mbp`…`Mbpoll4.mbp`. |

**Advertencias de uso:**

- `Mbpoll2/3/4` leen siempre 24 registros, aunque el modelo físico tenga 8 (N4CID08) o 16 (N4CIE16) canales. No asumir que los registros sobrantes existen o devuelven un valor concreto; validar en el modelo real.
- `Mbpoll1` incluye tres direcciones (`0x00F8`, `0x00F9`, `0x00FA`) que no aparecen descritas en el protocolo N4C.
- La dirección de esclavo usada por cada `.mbp` no se decodificó; los ejemplos del protocolo usan dirección `1`.

## PT21A01 / PT22B01 — `PT21A01 PT22B01 modbus poll workspace/`

| Archivo | Dirección inicial | Función | Cantidad | Intervalo (inferido) | Registro que cubre | Uso esperado |
| --- | --- | :---: | ---: | ---: | --- | --- |
| `Mbpoll1.mbp` | `0x00F9` | `03` | 7 | 100 ms | `0x00F9–0x00FF` | Bloque de configuración: unidad, autoinforme, reset, retardo, dirección, baudios y paridad. |
| `Mbpoll2.mbp` | `0x0000` | `03` | 1 | 100 ms | `0x0000` | Temperatura. |
| `Mbpoll3.mbp` | `0x0020` | `03` | 1 | 100 ms | `0x0020` | Resistencia PT100. |
| `Mbpoll4.mbp` | `0x0040` | `03` | 1 | 100 ms | `0x0040` | Corrección de temperatura (lectura devuelve `0xFFFF`). |
| `Mbpoll5.mbp` | `0x0060` | `03` | 1 | 100 ms | `0x0060` | Corrección de resistencia (lectura devuelve `0xFFFF`). |
| `resume.mbw` | — | — | — | — | — | Workspace que referencia `Mbpoll1.mbp`…`Mbpoll5.mbp`. |

**Advertencias de uso:**

- `Mbpoll4.mbp` y `Mbpoll5.mbp` leen registros de corrección; no son mediciones de proceso. La fuente indica que la lectura de `0x0040`/`0x0060` devuelve `0xFFFF`.
- `Mbpoll1` lee 7 registros desde `0x00F9`; la escritura de esos parámetros requiere función `06` o `16` y las direcciones pueden cambiarse; no reutilizar el sondeo de lectura como escritura.
- La dirección de esclavo usada por cada `.mbp` no se decodificó; los ejemplos del protocolo usan dirección `1`.

## Archivos no procesados

- `ModbusPollSetup.exe`, `SerialPortTester.exe`, `Commix.exe`: ejecutables de terceros/fabricante; no se ejecutaron ni se documenta su contenido.
- `On-line CRC calculation/*.jpg`: capturas; su contenido textual se resume en [crc-referencias.md](crc-referencias.md).
- `*.rar`: archivos comprimidos duplicados de las carpetas ya extraídas.
