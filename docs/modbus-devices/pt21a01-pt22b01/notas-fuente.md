---
device_family: "PT2x"
document: "notas de fuente"
sources:
  - "PT21A01 PT22B01 RS485 PT100  manual(en)/PT21A01 1CH PT100  RS485 sensor Instructions.docx"
  - "PT21A01 PT22B01 RS485 PT100  manual(en)/PT22B01 1CH PT100  RS485 sensor Instructions.docx"
  - "PT21A01 PT22B01 RS485 PT100  manual(en)/PT21A01 PT22B01 Modbus RTU Protocol.docx"
---

# PT21A01 / PT22B01 — Notas de fuente y decisiones de normalización

## Tabla de observaciones

| ID | Fuente / ubicación | Observación | Tratamiento |
| --- | --- | --- | --- |
| PT-01 | Protocolo, tabla de registros vs ejemplos | El único canal se llama **CH0** en la tabla (`CH0 Temperature value`, `CH0 PT100 resistance value`) y «canal 1» / «channel 1» en algunos ejemplos. | Son el mismo canal físico. El documento normalizado lo indica como canal único y conserva las citas de la fuente. |
| PT-02 | Protocolo, ejemplo de temperatura negativa | La respuesta `01 03 02 FF 90 F2 3F` tiene CRC inválido: el CRC-16/Modbus correcto para `01 03 02 FF 90` es `F9 D8` (bytes `F9 D8`). | Se conserva la trama original marcada como CRC inválido y se ofrece la trama corregida `01 03 02 FF 90 F9 D8`. El valor `−11,2 °C` es correcto. |
| PT-03 | Protocolo, `0x00FA` autoinforme | La tabla de registros indica 2 bytes; la sección «Set temperature automatic reporting» dice `Setting Content: 1Bytes`; las tramas de ejemplo usan dos bytes de valor (`00 01`, `00 0A`, etc.). | Se documenta como 1 registro Modbus (2 bytes en la trama) con valor 0–255. |
| PT-04 | Protocolo, `0x00FB` reset | La descripción dice «The address code is 0XFF» y la trama de ejemplo es `FF 06 00 FB 00 00 ED E5`. | Se interpreta `FF` como dirección broadcast y `0000` como valor escrito en `0x00FB`; se documenta la trama literal. |
| PT-05 | Protocolo, rangos de dirección | Las instrucciones dicen hasta **247** módulos; la escritura de dirección acepta `1–254`; el ejemplo de lectura usa broadcast `0xFF`; el protocolo muestra `0x01~0xFE` en algunas secciones. | Se conservan los rangos de cada sección. Se recomienda validar con hardware antes de asignar direcciones > 247. |
| PT-06 | Instrucciones vs imágenes de cableado | El texto dice tensión de trabajo **DC 6–25 V** (12 V recomendado); las imágenes muestran **DC 8–25 V** (y en el bus «DC 8-25V»). | Se usa 6–25 V como especificación textual y se advierte que las imágenes indican 8–25 V. |
| PT-07 | Documento de instrucciones de PT22B01 | El título interno es «PT21A01 1CH PT100 temperature sensor» aunque el archivo y el contenido corresponden a PT22B01. | Se identifica como errata de título; la ficha de PT22B01 usa los datos de tamaño/peso de su propio documento. |
| PT-08 | Instrucciones, rango de temperatura | El módulo tiene versiones A (−40…+220 °C) y B (−40…+500 °C); la sonda PT100 se especifica de −200…+550 °C. | Se separan ambos rangos en las fichas para evitar confundir sonda y módulo. |
| PT-09 | Instrucciones, precisión | Dice «Temperature measurement accuracy: 1 %» sin indicar condiciones. | Se conserva literalmente, sin convertir a °C. |
| PT-10 | Protocolo, corrección de temperatura | El texto dice «you need to add 1 to this value, or you can directly subtract 65536 from this value»; los ejemplos usan `0x00FF` para +25,5 °C y `0xFF87` para −12,1 °C. | Se normaliza como entero con signo de 16 bits (`int16`) en unidades de 0,1 °C; se conservan los ejemplos. |
| PT-11 | Protocolo, `0x00FD` lectura de dirección | La tabla de «Read return delay time» y «Read Temperature Unit» etiqueta el campo de dirección como «Broadcast address 0x01~0xFE» en lugar de dirección de esclavo; el ejemplo usa dirección 1. | Se documenta la lectura normal con la dirección del esclavo y la lectura de dirección con broadcast `FF`. |
| PT-12 | Protocolo, direcciones PLC | Solo se muestra explícitamente `Modbus Address(PLC): 40252` para `0x00FB`. | Las demás direcciones 4xxxx se marcan como derivadas con `40001 + offset`; la coincidencia con `0x00FB → 40252` sirve de anclaje. |
| PT-13 | Protocolo, `0x00FF` lectura de paridad | La tabla de petición de lectura de paridad muestra «Setting Content: 0x0001» en vez de «Read number: 0x0001», aunque el ejemplo usa `00 01` como cantidad. | Se documenta como lectura de 1 registro (`Read number = 0x0001`). |
| PT-14 | Protocolo, reset | Existen tres mecanismos de reset: `0x00FB` por broadcast, `0x00FE` con valor 8, y jumper `RES` 5 s + re-alimentación. | Se documentan los tres, indicando la fuente de cada uno. |
| PT-15 | Protocolo, medidas de resistencia | La resistencia se devuelve en 0,1 Ω; la fuente no especifica signo. | Se documenta como entero sin signo de 16 bits / 10; la resistencia PT100 es no negativa en operación normal. |
| PT-16 | Protocolo, palabras «positive value» en corrección de resistencia | El nombre del registro dice «PT100 resistance correction positive value». | Se conserva el nombre original; se documenta como corrección de resistencia (0,1 Ω) escrita con `06`/`16`. |

## Validación CRC

- Se validaron todas las tramas completas de los ejemplos del protocolo PT.
- Resultado: **todas válidas excepto** `01 03 02 FF 90 F2 3F` (respuesta negativa de temperatura), ya tratada en PT-02.
- La trama corregida `01 03 02 FF 90 F9 D8` también fue validada.
