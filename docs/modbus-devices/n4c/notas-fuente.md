---
device: "N4C"
document: "notas de fuente"
sources:
  - "N4CID08 N4CIE16 N4CIF24 Manual/N4CID08 N4CIE16 N4CIF24 Manual.pdf"
  - "N4CID08 N4CIE16 N4CIF24 Manual/N4CID08 N4CIE16 N4CIF24 MODBUS RTU Commamd.pdf"
---

# N4C — Notas de fuente y decisiones de normalización

Esta nota registra contradicciones, erratas o ambigüedades de la documentación original. **No se corrigió silenciosamente la fuente**: los documentos normalizados conservan el dato relevante y lo marcan cuando afecta a la implementación.

## Tabla de observaciones

| ID | Fuente / página | Observación | Tratamiento en la documentación |
| --- | --- | --- | --- |
| N4C-01 | Protocolo, título y nombre de archivo | El archivo se llama `...MODBUS RTU Commamd.pdf` («Commamd» en lugar de «Command»). | Errata de nombre; no afecta al contenido. Se cita el nombre real del archivo. |
| N4C-02 | Protocolo p. 1, «Command overview» | La columna «Channels» muestra 16, 32 y 48 para N4CID08, N4CIE16 y N4CIF24, mientras el manual da 8, 15+1 y 22+2 canales físicos. La fuente no explica la columna. | No se usa para dimensionar canales. El README y el protocolo usan los canales físicos del manual. |
| N4C-03 | Protocolo p. 1, tabla de funciones | Rango escrito `0x0000-0x00017`. | Normalizado como `0x0000–0x0017` (24 registros, 0–23). |
| N4C-04 | Protocolo p. 6–8 | Texto «Write 0x06/0x16» y «Read 0x06/0x16» en algunas secciones. | Se interpreta `0x16` como errata de `0x10` (16 decimal, Write Multiple Registers), coherente con la tabla inicial y el estándar Modbus. Los ejemplos usan `06`. |
| N4C-05 | Manual p. 1–2 vs diagramas p. 3–4 | Alimentación: texto «DC 5 V / DC 7–24 V»; diagrama de pines «DC 5 V / 7–24 V»; diagrama de sensores «DC 7–25 V». | Se conserva «DC 5 V» o «DC 7–24 V» como especificación; se menciona la etiqueta 7–25 V del diagrama en el manual. |
| N4C-06 | Manual p. 2 vs diagrama p. 3 | Canales de tensión: texto «0–30 V»; diagrama «0-5V/0-10V/0-30V Voltage Sensor». | El mapa de registros usa 0–30 V según el texto; se advierte que el diagrama etiqueta rangos adicionales. Confirmar hardware antes de conectar 5 V o 10 V. |
| N4C-07 | Manual p. 2, dimensión N4CIE16 | Texto `44*35.6*11mmmm` (cuatro «m»). | Normalizado a `44 × 35,6 × 11 mm`. |
| N4C-08 | Protocolo p. 2 y p. 5, corrección AI | La tabla titula «AI scale value (correction value)» y la nota habla de desviación de corriente; el ejemplo habla de tensión y de «voltage ratio». | Se documenta como factor de escala/corrección de entradas analógicas, sin afirmar que aplique solo a corriente o solo a tensión. |
| N4C-09 | Protocolo p. 5, ejemplos de escala | Las frases «07 means channel 1» y «08 means channel 2» no concuerdan con las direcciones `0x00C0` y `0x00C1` de las tramas. | Se conservan las tramas (CRC válido) y se corrige la explicación a «canal 1 = 0x00C0», «canal 2 = 0x00C1». |
| N4C-10 | Protocolo p. 1, p. 2, p. 6 y manual p. 1 | Rangos de dirección RS485: las funciones `04`/`03`/`06`/`16` de ejemplo usan `0x01–0x3F`; la escritura de dirección `[p. 6]` dice `0x01~0xF8/0xFF` y valor `1–248`; el manual dice «up to 64 devices». | Se conservan los rangos tal cual con la fuente de cada uno; no se asume un máximo único. Ver validación con hardware antes de usar direcciones > 63. |
| N4C-11 | Protocolo p. 2 vs p. 9, registro `0x00FB` | La tabla marca `0x00FB` como R/W, pero solo se documenta escritura (`FF 06 00 FB 00 00 ED E5`) y reset por jumper. | Se marca `R/W*` y se aclara que solo hay evidencia de escritura. |
| N4C-12 | Protocolo p. 2, autoinforme | La nota dice que se reportan los registros 160–167 (`0x00A0–0x00A7`), pero el registro `0x00F6` se describe para toda la familia. | Se cita la nota literal y se advierte que no está claro el alcance para N4CIE16/N4CIF24. |
| N4C-13 | Protocolo p. 2, tabla de ID de producto | La columna de observaciones lista `N4AIA08`, `N4AIB16`, `N4AIC24`, no los SKU N4C. | Se conservan ambos nombres: el manual y `Demo.txt` declaran compatibilidad con la versión de bornera; los ID 2508/2516/2524 coinciden. |
| N4C-14 | Protocolo p. 3, capturas de Modbus Poll | Las capturas muestran alias genéricos «output/input» de otra herramienta/versión. | No se usan como mapa; solo como ilustración de la herramienta. El mapa canónico es la tabla de registros. |
| N4C-15 | Protocolo p. 2 vs p. 7, baudios | La tabla de `0x00FE` dice «Others: Factory reset» y la página 7 lista `8: Factory reset`; además indica que el cambio se aplica al re-alimentar. | Se documenta `8` como código de reset de fábrica y se indica que el cambio de velocidad requiere re-alimentación. |
| N4C-16 | Protocolo p. 8, paridad | Se indica que valores >2 vuelven a `0` (sin paridad) tras re-alimentar; no se documenta un comando de lectura de paridad en los ejemplos. | Se documenta la escritura y la nota de re-alimentación; la lectura con `03` sobre `0x00FF` es posible según el rango R/W de la tabla, pero no hay ejemplo de trama. |
| N4C-17 | Protocolo p. 1, direcciones PLC | La tabla de funciones muestra «Modbus Address (PLC) 40001» para el rango `0x0080–0x00FF`, pero no lista cada dirección PLC individual. | Las direcciones PLC de los registros se marcan como derivadas con `40001 + offset` cuando la fuente no las muestra explícitamente. |

## Cálculo de direcciones PLC derivadas

La fuente usa la convención `40001 + offset` en los casos explícitos:

- `0x00FB` (251) → `40252` (confirmado en `[p. 6]` y `[p. 9]`).
- `0x00FD` (253) → `40254` (confirmado en `[p. 6]`).
- `0x00FE` (254) → `40255` (confirmado en `[p. 7]`).
- `0x00FF` (255) → `40256` (confirmado en `[p. 8]`).
- `0x00FC` (252) → `40253` (confirmado en `[p. 7]`).
- `0x00A0` (160) → `40161` (confirmado en `[p. 4]`).
- `0x00C0` (192) → `40193` (confirmado en `[p. 5]`).

Por lo tanto, las direcciones derivadas del documento son:

- `0x00F6` → `40247`, `0x00F7` → `40248`.
- `0x00A1–0x00B7` → `40162–40184`; `0x00A0` ya está confirmado.
- `0x00C1–0x00D7` → `40194–40216`; `0x00C0` ya está confirmado.

## Validación de CRC

Todas las tramas completas de ejemplo del protocolo N4C tienen CRC-16/Modbus válido. No se encontraron excepciones en esta fuente.
