---
device: "N4C"
models: ["N4CID08", "N4CIE16", "N4CIF24"]
type: "Módulos RS485 de adquisición de corriente y tensión"
protocol: "Modbus RTU"
default_serial: "9600 bps, 8 data bits, no parity, 1 stop bit"
sources:
  - "N4CID08 N4CIE16 N4CIF24 Manual/N4CID08 N4CIE16 N4CIF24 Manual.pdf"
  - "N4CID08 N4CIE16 N4CIF24 Manual/N4CID08 N4CIE16 N4CIF24 MODBUS RTU Commamd.pdf"
---

# N4C — N4CID08 / N4CIE16 / N4CIF24

## Identificación

Familia **N4C** de módulos colectores RS485 de corriente y tensión, en versión de tira de pines de **2,54 mm**. El manual indica que son totalmente compatibles con la versión de bornera **N4AIA08 / N4AIB16 / N4AIC24**; están pensados para usarse como placa núcleo o integrarse en una placa base.

## Modelos

| Modelo | Canales de corriente | Canales de tensión | Total físico | ID de producto | Tamaño solo placa / con pines | Peso placa / con pines |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| **N4CID08** | 8 (0–20 mA / 4–20 mA) | 0 | 8 | 2508 | 42 × 17,8 × 5 mm / 42 × 17,8 × 11 mm | 4 g / 4,6 g |
| **N4CIE16** | 15 (0–20 mA / 4–20 mA) | 1 (0–30 V) | 16 | 2516 | 44 × 35,6 × 5 mm / 44 × 35,6 × 11 mm | 7,6 g / 9,2 g |
| **N4CIF24** | 22 (0–20 mA / 4–20 mA) | 2 (0–30 V) | 24 | 2524 | 44 × 55,9 × 5 mm / 44 × 55,9 × 11 mm | 11,2 g / 13,7 g |

La tabla del protocolo incluye una columna «Channels» con los valores 16, 32 y 48; la fuente no explica su significado y no coincide con el número de canales físicos del manual. No se usa como dato de diseño.

## Especificaciones eléctricas y de bus

| Parámetro | Valor según la fuente |
| --- | --- |
| Tensión de alimentación | Dos versiones: **DC 5 V** o **DC 7–24 V** |
| Consumo | Reposo 6–7 mA; trabajo 11–29 mA |
| Protocolo | Modbus RTU; leer `03`/`04`; escribir `06`/`16` |
| Velocidad por defecto | 9600 bps; configurable a 1200, 2400, 4800, 19200, 38400, 57600 y 115200 bps |
| Formato por defecto | 9600 bps, 8 bits de datos, sin paridad, 1 bit de parada (`8N1`) |
| Paridad | Sin paridad, par o impar por comando |
| Dirección de ejemplo | `1`; la dirección por defecto no se indica explícitamente en el manual |
| Dispositivos en paralelo | Hasta **64** según el manual; ver notas sobre rangos de dirección |
| Protección RS485 | TVS anti-sobrevoltaje |
| Reset | Jumper `RES` a masa durante 5 s y volver a alimentar, o comando de fábrica |
| Interfaz | `V`/`G` alimentación, `I1…I22` corriente, `V1`/`V2` tensión, `A+`/`B-` RS485 |

## Mapa de registros — resumen

Las direcciones siguientes son las más usadas. El detalle completo, el mapeo por modelo y los ejemplos de trama están en [modbus-rtu.md](modbus-rtu.md).

| Función | Dirección hex | Dirección PLC | Contenido | Unidad |
| --- | --- | --- | --- | --- |
| Leer con `04` | `0x0000`… | 30001… | Entradas analógicas (corriente/tensión) | 0,01 mA / 0,01 V |
| Leer con `03` | `0x00A0`…`0x00B7` | 40161… | Espejo de las entradas analógicas | 0,01 mA / 0,01 V |
| Leer/escribir | `0x00C0`…`0x00D7` | 40193… | Factor de corrección de las entradas analógicas | 1000 = 1:1 |
| Configuración | `0x00F6`…`0x00FF` | 40247…40256 (derivadas) | Autoinforme, ID, reset, tiempo de retorno, dirección, baudios y paridad | — |

Correspondencia de canales:

- **N4CID08**: `0x0000–0x0007` / `0x00A0–0x00A7` → corriente.
- **N4CIE16**: `0x0000–0x000E` / `0x00A0–0x00AE` → corriente; `0x000F` / `0x00AF` → tensión.
- **N4CIF24**: `0x0000–0x0015` / `0x00A0–0x00B5` → corriente; `0x0016–0x0017` / `0x00B6–0x00B7` → tensión.

## Cableado

La placa expone alimentación, canales de corriente, canales de tensión y RS485. La imagen del manual muestra las variantes de 8 canales de corriente, 15 corriente + 1 tensión y 22 corriente + 2 tensión.

![Placas N4C: canales, alimentación y RS485](assets/manual_p03_pinout.png)

*Fuente: Manual N4C, página 3. La imagen etiqueta los sensores de tensión como «0-5V/0-10V/0-30V»; el texto del manual declara 0–30 V. Ver [notas-fuente.md](notas-fuente.md).*

![Conexión de sensores de 2 y 3 hilos y bus RS485](assets/manual_p04_wiring.png)

*Fuente: Manual N4C, página 4.*

Puntos clave del diagrama:

- **Sensor de corriente de 3 hilos**: `VIN` y `GND` del módulo a la alimentación; `I1…I24` y `GND` al sensor de 4–20 mA / 0–20 mA; el sensor usa además su propia alimentación.
- **Sensor de corriente de 2 hilos**: el lazo de 4–20 mA / 0–20 mA se conecta entre `I1…I24` y `GND`, con alimentación externa.
- **Bus RS485**: `A+` y `B-` en daisy-chain (lineal), con PC vía adaptador USB-RS485, PLC/HMI y los módulos N4C.

## Archivos de esta familia

- [manual.md](manual.md) — manual normalizado con especificaciones, interfaces y cableado.
- [modbus-rtu.md](modbus-rtu.md) — protocolo, mapa completo de registros y ejemplos.
- [notas-fuente.md](notas-fuente.md) — discrepancias, erratas y decisiones de normalización.
- [assets/](assets/) — páginas 3 y 4 renderizadas para conservar los diagramas.

## Fuentes

- `N4CID08 N4CIE16 N4CIF24 Manual.pdf`, 4 páginas.
- `N4CID08 N4CIE16 N4CIF24 MODBUS RTU Commamd.pdf`, 9 páginas.
- `Demo.txt`: compatible con N4AIA08/N4AIB16/N4AIC24; demo en `https://youtu.be/u3tmaLppsLQ`.
- Configuraciones de ejemplo de Modbus Poll: ver [anexos/modbus-poll-configs.md](../anexos/modbus-poll-configs.md).
