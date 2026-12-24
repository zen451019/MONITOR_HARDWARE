---
title: "Índice de documentación Modbus RTU"
purpose: "Documentación normalizada y lista para consulta por IA de los dispositivos Modbus del repositorio"
devices:
  - n4c
  - pt21a01-pt22b01
  - sdm630mct
protocol: "Modbus RTU sobre RS485"
language: "es"
---

# Documentación Modbus RTU

Índice de entrada para consultar la información de los dispositivos. Los documentos canónicos están normalizados en Markdown; las fuentes originales del fabricante no se modificaron.

## Dispositivos identificados

| ID | Familia / modelo | Tipo | Modelos cubiertos | Documento de entrada |
| --- | --- | --- | --- | --- |
| `n4c` | N4C | Módulos RS485 de adquisición de corriente y tensión | N4CID08, N4CIE16, N4CIF24 | [n4c/README.md](n4c/README.md) |
| `pt2x` | PT21A01 / PT22B01 | Sensores/adquisidores de temperatura PT100 de 1 canal con RS485 | PT21A01, PT22B01 | [pt21a01-pt22b01/README.md](pt21a01-pt22b01/README.md) |
| `sdm630mct` | Eastron SDM630MCT | Medidor de energía inteligente | SDM630MCT | [sdm630mct/README.md](sdm630mct/README.md) |

## Datos rápidos de comunicación

| Dispositivo | Dirección por defecto | Serie por defecto | Funciones usadas | Mapa de registros |
| --- | --- | --- | --- | --- |
| N4C | Ejemplos con dirección `1`; por defecto no indicado explícitamente | `9600 8N1` | Leer `03`/`04`; escribir `06`/`16` | [n4c/modbus-rtu.md](n4c/modbus-rtu.md) |
| PT21A01 / PT22B01 | Ejemplos con dirección `1`; por defecto no indicado explícitamente | `9600 bps, N, 8, 1` | Leer `03`; escribir `06`/`16` | [pt21a01-pt22b01/modbus-rtu.md](pt21a01-pt22b01/modbus-rtu.md) |
| SDM630MCT | `1` (registro 40021; rango 1–247) | `9600 8N1` (baud por defecto 9600, paridad/stop por defecto 0) | Leer `03`/`04`; escribir `16`; diagnóstico `08` (subfunción 0) | [sdm630mct/modbus-rtu.md](sdm630mct/modbus-rtu.md) |

## Cómo consultar

1. Empieza por el `README.md` del dispositivo para identificación, alimentación, cableado y enlaces.
2. Para programar comunicaciones usa el `modbus-rtu.md` del dispositivo: contiene el mapa de registros, escalas, funciones y ejemplos con CRC verificado.
3. Antes de implementar una escritura o una dirección dudosa, revisa `notas-fuente.md`: documenta contradicciones y erratas del fabricante sin ocultarlas.
4. Los anexos contienen referencias CRC y la descripción de los archivos de configuración de Modbus Poll.

## Archivos por dispositivo

- **N4C**
  - [n4c/README.md](n4c/README.md): identificación, modelos, especificaciones y cableado.
  - [n4c/manual.md](n4c/manual.md): manual normalizado.
  - [n4c/modbus-rtu.md](n4c/modbus-rtu.md): protocolo, registros y comandos.
  - [n4c/notas-fuente.md](n4c/notas-fuente.md): ambigüedades y erratas.
- **PT21A01 / PT22B01**
  - [pt21a01-pt22b01/README.md](pt21a01-pt22b01/README.md): familia, especificaciones comunes y cableado.
  - [pt21a01-pt22b01/pt21a01.md](pt21a01-pt22b01/pt21a01.md) y [pt21a01-pt22b01/pt22b01.md](pt21a01-pt22b01/pt22b01.md): variantes.
  - [pt21a01-pt22b01/modbus-rtu.md](pt21a01-pt22b01/modbus-rtu.md): protocolo compartido, registros y comandos.
  - [pt21a01-pt22b01/notas-fuente.md](pt21a01-pt22b01/notas-fuente.md): ambigüedades y erratas.
- **Eastron SDM630MCT**
  - [sdm630mct/README.md](sdm630mct/README.md): identificación y puntos clave.
  - [sdm630mct/modbus-rtu.md](sdm630mct/modbus-rtu.md): protocolo V1.7, 94 registros de entrada, registros de configuración y ejemplos.
  - [sdm630mct/notas-fuente.md](sdm630mct/notas-fuente.md): ambigüedades y erratas.
- **Anexos**
  - [anexos/crc-referencias.md](anexos/crc-referencias.md)
  - [anexos/modbus-poll-configs.md](anexos/modbus-poll-configs.md)

## Convenciones de lectura

- Las direcciones de protocolo se muestran en hexadecimal (`0x0000`) y las direcciones PLC cuando la fuente las documenta o cuando se marcan explícitamente como **derivadas**.
- Una dirección marcada como **derivada** se calcula con la convención observada en la propia fuente: `40001 + offset` para direcciones 4xxxx normales; `400001 + offset` cuando la fuente usa el rango extendido de 6 dígitos. No sustituye una confirmación del fabricante.
- Los CRC de todos los ejemplos fueron recalculados al generar esta documentación. Las excepciones se indican en cada documento y en `notas-fuente.md`.
- Las unidades se normalizan a símbolos estándar (`mA`, `V`, `°C`, `Ω`, `kWh`, `%`, `A`). Cuando la fuente tiene una unidad dudosa se conserva y se señala.
- Las descripciones de parámetros se mantienen en el idioma original cuando son nombres de registro; el texto explicativo está en español.

## Advertencias globales

- Este repositorio es documentación de ingeniería, no una certificación de seguridad ni de compatibilidad.
- No se ejecutaron los instaladores ni ejecutables incluidos en los paquetes del fabricante (`ModbusPollSetup.exe`, `SerialPortTester.exe`, `Commix.exe`).
- Los archivos `.rar` son duplicados de las carpetas ya extraídas y no se usaron como fuente adicional.
- Las tarjetas `assets` contienen diagramas e imágenes extraídas de las fuentes para conservar el contexto visual.
