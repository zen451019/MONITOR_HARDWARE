---
device: "SDM630MCT"
document: "notas de fuente"
source: "SDM630MCT_MODBUS.pdf"
---

# Eastron SDM630MCT — Notas de fuente y decisiones de normalización

Documento fuente: `SDM630MCT_MODBUS.pdf`, «Eastron SDM630MCT Smart Meter Modbus Protocol Implementation V1.7», 24 páginas.

## Tabla de observaciones

| ID | Página / sección | Observación de la fuente | Tratamiento en la documentación |
| --- | --- | --- | --- |
| SDM-01 | p. 2 vs p. 2 y p. 12 | Límite de transacción: «máximo 30 valores / 60 registros» frente a «40 parámetros o menos». | Se documentan ambas cifras y se recomienda el límite conservador de 30 valores / 60 registros. |
| SDM-02 | p. 1 vs p. 2 | p. 1 dice que todas las peticiones deben especificar un número par de registros; p. 2 dice que, por compatibilidad, responde a lecturas de un solo registro con un valor específico del instrumento. | Se documenta la regla de pares y la excepción de compatibilidad; no usar registros impares para floats. |
| SDM-03 | p. 8, registro 40025 vs p. 9, «Password» | El registro Password dice «Default password is 1000»; la sección Password dice «The default password is 0000». | Se conservan ambas cifras y se marcan como discrepancia sin resolver. |
| SDM-04 | p. 18, tabla de funciones | La tabla lista código `15` («Pre-set Multiple Registers»); el texto de p. 6 y el ejemplo de p. 22 usan `16` (`0x10`) para escribir holding registers. | Se documenta `16` (`0x10`) como función de escritura y se advierte de la errata de la tabla. |
| SDM-05 | p. 4, registro 30255 | «Total system power factor (1)» aparece con unidad «Degrees». También existe un factor de potencia total en 30063. | Se conserva la unidad de la fuente como `Degrees (sic; ver notas)`; probable errata, validar contra el equipo. |
| SDM-06 | p. 8, filas CT2 y PT2 | Las filas `CT2` (`0x0034`) y `PT2` (`0x0030`) no tienen dirección 4xxxx ni número de parámetro en la fuente. | Se muestran como direcciones derivadas `40053` y `40049` solo como referencia, marcadas como derivadas. |
| SDM-07 | p. 9, «Register Order» | Se indica escribir `2141.0` en «this register», pero no se indica la dirección del registro. | No se asigna dirección; se documenta el procedimiento y se advierte que debe confirmarse. |
| SDM-08 | p. 15, velocidades | El texto dice «User option of baud rate: 4800; 9600; 19200; 38400» y a continuación «Digital meters do not support 38400 but do offer 2400 instead». El registro 40029 lista 2400, 4800, 9600, 19200, 38400. | Se documentan ambas versiones; el valor por defecto es 9600. Validar con el equipo. |
| SDM-09 | p. 1 vs p. 15 | p. 1 dice «Data transmission speed selectable between 2400, 4800, 9600, 19200, 38400 baud»; p. 15 contradice la disponibilidad de 38400/2400. | Misma discrepancia que SDM-08. |
| SDM-10 | p. 6–8, registros `40011`, `40063`, `40065` | La fuente reparte «Length/Data Format» en otra página o los mezcla en la misma celda con el requisito de contraseña. | Se normalizaron como `4` bytes `Float`; las notas de contraseña se movieron a la columna de notas. |
| SDM-11 | p. 8, bytes altos | La tabla muestra `OC` y `OE` para los bytes bajos de 40013 y 40015. | Se interpretan como `0x0C` y `0x0E` (letra O → cero), coherente con la secuencia de direcciones; se muestran como `0x000C` y `0x000E`. |
| SDM-12 | p. 8, `461457` y `464513–464516` | Las direcciones de 6 dígitos no siguen el formato 4xxxx simple: `461457` con hex `0xF010`, `464513` con `0xFC00`. | Se conservan literalmente y se documenta la relación `400001 + offset` para el rango extendido. |
| SDM-13 | p. 6, Demand Time | `40001` se marca `ro` y describe «Read minutes into first demand calculation»; `40003` es `r/w` para el período. | Se conserva la restricción de solo lectura de 40001. |
| SDM-14 | p. 6–8, formato de tabla | La tabla usa «ro», «r/w», «wo». | Se normaliza a `R`, `R/W`, `W`. |
| SDM-15 | p. 9, «Factory reset» implícito | No hay registro de reset de fábrica en la tabla; solo el reset de demanda/energía reajustable en `461457`. | No se inventa un comando de reset de fábrica. |
| SDM-16 | p. 11–12, 16 | Se incluyen imágenes/diagramas y texto de la sección general de RS485 que puede aplicar a otras familias Eastron. | Se resume la información de red; no se extraen como registros. |
| SDM-17 | p. 12, p. 15 | La sección de troubleshooting dice «una petición de 40 parámetros o menos»; el texto de timing menciona 60 ms para Eastron 1000/2000. | Se cita como información general y se advierte que 60 ms no está confirmado para SDM630MCT. |
| SDM-18 | p. 23, «Table of Exception Codes» | El texto introductorio dice «Eastron Digital meters support the following function codes» antes de la tabla de códigos de excepción. | Errata de redacción; la tabla se usa como códigos de excepción. |
| SDM-19 | p. 23, «Diagnostics» | El ejemplo de diagnóstico usa función `08`; la tabla de funciones de p. 18 la llama «Diagnostics» y solo soporta subfunción 0. | Se documenta el ejemplo y la restricción. |
| SDM-20 | p. 18, formato de datos | Los datos son float IEEE 754 de 32 bits; la fuente menciona «4 bytes (2 registers) per parameter». Las excepciones (Reset, Meter code, Software version) son de 2 bytes y Serial number es uint32. | Se respetan los tamaños y formatos de cada fila de la tabla holding. |
| SDM-21 | p. 4, 30081 y 30083 | `Total VAh` tiene unidad `kVAh`; `Ah` tiene unidad `Ah`. | Se conservan las unidades; verificar contra la magnitud real si se usa para integración. |
| SDM-22 | p. 3, 30075 | Unidad escrita `kWH` (mayúscula final). | Normalizado a `kWh`; mismo significado. |
| SDM-23 | p. 4–5, unidades | `Amps`, `％` y `None` aparecen como unidades. | Normalizado a `A`, `%` y `—`; mismo significado. |
| SDM-24 | p. 2, direcciones input | La tabla usa direcciones 30001… con saltos (p. ej., 30043 → 30047, 30087 → 30101, 30269 → 30335). | Se conservan los huecos; no se asumen registros no listados. |

## Verificación de tablas

- Tabla de entrada: **94 filas** extraídas de las páginas 2–6.
- Tabla holding: **19 filas** extraídas de las páginas 6–9.
- Se comprobó que cada fila de entrada tiene 10 columnas y cada fila holding tiene 7 columnas en el PDF.
- Las filas con celdas combinadas o continuaciones de página se revisaron visualmente contra las páginas renderizadas.

## Validación de CRC

Se validaron las tramas de ejemplo de las páginas 20–24:

- Lectura de tensión L1 (`01 04 00 00 00 02 71 CB` / respuesta `... 1B 38`): correcta.
- Lectura de Demand Time (`01 03 00 00 00 02 C4 0B` / respuesta `... F7 CF`): correcta.
- Escritura de Demand Period (`01 10 00 02 00 02 04 42 70 00 00 67 D5` / respuesta `... E0 08`): correcta.
- Respuesta de excepción (`01 90 01 8D C0`): correcta.
- Diagnóstico (`01 08 00 00 AA 55 5E 94`): correcta.

No se encontraron tramas con CRC inválido en los ejemplos completos de esta fuente.
