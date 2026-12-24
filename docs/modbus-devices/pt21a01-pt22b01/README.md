---
device_family: "PT2x"
models: ["PT21A01", "PT22B01"]
type: "Sensores/adquisidores de temperatura PT100 de 1 canal con RS485"
protocol: "Modbus RTU"
default_serial: "9600 bps, N, 8, 1"
sources:
  - "PT21A01 PT22B01 RS485 PT100  manual(en)/PT21A01 1CH PT100  RS485 sensor Instructions.docx"
  - "PT21A01 PT22B01 RS485 PT100  manual(en)/PT22B01 1CH PT100  RS485 sensor Instructions.docx"
  - "PT21A01 PT22B01 RS485 PT100  manual(en)/PT21A01 PT22B01 Modbus RTU Protocol.docx"
---

# PT21A01 / PT22B01 — sensores PT100 con RS485

## Identificación

Familia de **adquisidores de temperatura PT100 de 1 canal con salida RS485** que usan **Modbus RTU**. Ambos modelos comparten el mismo protocolo Modbus (documento `PT21A01 PT22B01 Modbus RTU Protocol.docx`) y se diferencian por el formato físico y el montaje.

| Modelo | Formato | Dimensiones | Peso | Documento |
| --- | --- | --- | --- | --- |
| **PT21A01** | Sensor/placa con borneras de tornillo y sonda PT100 | 49 × 27 × 15 mm | 13 g | [pt21a01.md](pt21a01.md) |
| **PT22B01** | Módulo compacto de placa (core board) | 30 × 22 × 3 mm | 3 g | [pt22b01.md](pt22b01.md) |

> El documento de instrucciones de PT22B01 lleva por título «PT21A01 1CH PT100 temperature sensor»; es una errata de la fuente. Ver [notas-fuente.md](notas-fuente.md).

## Especificaciones comunes

| Parámetro | Valor según las instrucciones |
| --- | --- |
| Tensión de trabajo | **DC 6–25 V** (recomendado 12 V). Las imágenes de cableado muestran **DC 8–25 V**; ver notas. |
| Consumo | 9–15 mA |
| Protocolo | Modbus RTU; lectura con `03`; escritura con `06` / `16` (`0x10`) |
| Serie por defecto | **9600 bps, N, 8, 1** (sin paridad) |
| Dirección por defecto | No indicada explícitamente; todos los ejemplos usan dirección `1` |
| Cascada RS485 | Hasta **247** módulos modificando la dirección; con más de 16 usar repetidor RS485 |
| Magnitudes medidas | Temperatura y valor de resistencia PT100 |
| Sensor compatible | PT100 de 3 hilos o 2 hilos |
| Rango de temperatura | Versión **A**: −40 °C a +220 °C; versión **B**: −40 °C a +500 °C. Elegir la versión de rango más pequeño que cubra la medición. |
| Precisión | 1 % |
| Mejoras frente a PTA9B01 | Baudios configurables (1200–115200), paridad configurable, grados Fahrenheit, función `16` (`0x10`), reset por hardware `RES` |
| Reset por hardware | Cortocircuitar `RES` durante 5 s: restaura valores de fábrica y reinicia automáticamente a los 5 s |

### Especificaciones de la sonda PT100 (según la fuente)

| Parámetro | Valor |
| --- | --- |
| Tipo | PT100 |
| Diámetro de sonda | 6,5 mm |
| Longitud de sonda | 30 mm |
| Material | Acero inoxidable |
| Longitud de cable | 0,5 m |
| Funda | PTFE, 3 hilos |
| Rango de la sonda | −200 °C a +550 °C |

> No confundir el rango de la sonda (−200…+550 °C) con el rango del módulo (versión A o B).

## Cableado

### PT100 de 3 hilos

- Cable rojo → `P+`.
- Los otros dos cables (del mismo color) → `P-` y `GND` (los dos puertos no se distinguen).
- Alimentación: `VIN` positivo, `GND` negativo.
- RS485: `A+` y `B-`.

### PT100 de 2 hilos

- Cable rojo → `P+`.
- Cable azul → `P-`.
- Unir `P-` y `GND` con un puente.
- Alimentación y RS485 igual que en 3 hilos.

### Bus RS485

- Conexión en cadena (daisy-chain) de todos los `A+` y todos los `B-`.
- Hasta 247 módulos con direcciones únicas; usar repetidor si hay más de 16 módulos.
- Los diagramas muestran ejemplos con PC + adaptador USB-RS485 y con PLC; la alimentación se distribuye a los módulos.

Imágenes de referencia:

- PT21A01: [producto](assets/pt21a01_product.png), [cableado PT100](assets/pt21a01_wiring.png), [bus RS485](assets/pt21a01_rs485_bus.png).
- PT22B01: [producto](assets/pt22b01_product.png), [cableado PT100](assets/pt22b01_wiring.png), [bus RS485](assets/pt22b01_rs485_bus.png).

## Resumen del protocolo

| Registro | Uso | Acceso |
| --- | --- | --- |
| `0x0000` | Temperatura (0,1 °C, entero con signo de 16 bits) | R (`03`) |
| `0x0020` | Resistencia PT100 (0,1 Ω) | R (`03`) |
| `0x0040` | Corrección de temperatura (0,1 °C, con signo; lectura devuelve `0xFFFF`) | Escritura (`06`/`16`) |
| `0x0060` | Corrección de resistencia PT100 (0,1 Ω; lectura devuelve `0xFFFF`) | Escritura (`06`/`16`) |
| `0x00F9` | Unidad de temperatura (`0`=°C, `1`=°F) | R/W (`03`/`06`/`16`) |
| `0x00FA` | Autoinforme cada N segundos (`0`=consulta) | R/W (`03`/`06`/`16`) |
| `0x00FB` | Reset de fábrica | Escritura (`06`) |
| `0x00FC` | Retardo de retorno (0–1000 ms) | R/W (`03`/`06`/`16`) |
| `0x00FD` | Dirección RS485 (1–254) | R/W (`03`/`06`/`16`) |
| `0x00FE` | Velocidad (códigos 0–8) | R/W (`03`/`06`/`16`) |
| `0x00FF` | Paridad (`0` ninguna, `1` par, `2` impar) | R/W (`03`/`06`/`16`) |

El detalle completo, formatos de datos y ejemplos de trama están en [modbus-rtu.md](modbus-rtu.md).

## Archivos de esta familia

- [pt21a01.md](pt21a01.md) — ficha de PT21A01.
- [pt22b01.md](pt22b01.md) — ficha de PT22B01.
- [modbus-rtu.md](modbus-rtu.md) — protocolo compartido.
- [notas-fuente.md](notas-fuente.md) — erratas y discrepancias.
- [assets/](assets/) — imágenes de producto, cableado y bus.

## Fuentes

- `PT21A01 1CH PT100  RS485 sensor Instructions.docx` (2 páginas equivalentes).
- `PT22B01 1CH PT100  RS485 sensor Instructions.docx` (2 páginas equivalentes).
- `PT21A01 PT22B01 Modbus RTU Protocol.docx`.
- `Demo.txt`, enlaces de cálculo de CRC y configuraciones de Modbus Poll: ver [anexos/modbus-poll-configs.md](../anexos/modbus-poll-configs.md) y [anexos/crc-referencias.md](../anexos/crc-referencias.md).
