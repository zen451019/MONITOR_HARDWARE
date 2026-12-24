---
device: "SDM630MCT"
manufacturer: "Eastron"
type: "Medidor de energía inteligente (smart meter)"
protocol_document: "Modbus Protocol Implementation V1.7"
protocol: "Modbus RTU sobre RS485"
default_serial: "9600 bps, 8N1"
default_address: 1
source: "SDM630MCT_MODBUS.pdf"
pages: 24
---

# Eastron SDM630MCT — medidor de energía inteligente

## Identificación

El **SDM630MCT** es un medidor de energía inteligente Eastron con comunicación **RS485** y protocolo **Modbus RTU**. El documento fuente es `SDM630MCT_MODBUS.pdf`, titulado **«Eastron SDM630MCT Smart Meter Modbus Protocol Implementation V1.7»**, de 24 páginas.

## Datos clave de comunicación

| Parámetro | Valor según la fuente |
| --- | --- |
| Interfaz | RS485 de 2 hilos, 2 terminales de tornillo; topología daisy-chain |
| Protocolo | Modbus RTU; no soporta modo ASCII ni broadcast (dirección 0) |
| Dirección | `1` por defecto; rango `1–247` (registro 40021) |
| Velocidad | `9600` por defecto; valores del registro 40029: 2400, 4800, 9600, 19200, 38400 bps |
| Paridad / parada | Registro 40019: `0` = 1 stop sin paridad (por defecto), `1` = 1 stop par, `2` = 1 stop impar, `3` = 2 stop sin paridad |
| Formato de datos | **Float IEEE 754 de 32 bits** en dos registros consecutivos (4 bytes por parámetro) |
| Orden de registros | Por defecto **registro más significativo primero**; reversible mediante el parámetro «Register Order» |
| Unidades | Sin escala: V, A, W, VA, VAr, Hz, kWh, kVArh, kVAh, etc. |
| Funciones | `03` leer holding, `04` leer input, `08` diagnóstico (solo subfunción 0), `16` (`0x10`) escribir múltiples registros |
| Límite por transacción | Máximo 30 valores / 60 registros (la fuente también menciona 40 parámetros; ver notas) |
| Nodos / cable | Máximo 32 nodos eléctricos; 1200 m; terminación de 120 Ω en ambos extremos |

## Registros más consultados

| Magnitud | Registro | Hex | Función | Notas |
| --- | ---: | --- | :---: | --- |
| Tensión L1–N | 30001 | `0x0000` | `04` | Float, 2 registros; ejemplo: 230,2 V |
| Tensión L2–N | 30003 | `0x0002` | `04` | Float, 2 registros |
| Tensión L3–N | 30005 | `0x0004` | `04` | Float, 2 registros |
| Corriente L1 / L2 / L3 | 30007 / 30009 / 30011 | `0x0006` / `0x0008` / `0x000A` | `04` | Float, 2 registros |
| Potencia activa total | 30053 | `0x0034` | `04` | Float, 2 registros |
| Frecuencia | 30071 | `0x0046` | `04` | Float, 2 registros |
| Energía importada total | 30073 | `0x0048` | `04` | Float, 2 registros, kWh |
| Energía exportada total | 30075 | `0x004A` | `04` | Float, 2 registros, kWh |
| Demanda: tiempo | 40001 | `0x0000` | `03` | Float, 2 registros, solo lectura |
| Dirección Modbus | 40021 | `0x0014` | `03` / `16` | Float, 2 registros; por defecto 1 |
| Baud rate | 40029 | `0x001C` | `03` / `16` | Float, 2 registros; por defecto 2 = 9600 |

El mapa completo tiene **94 registros de entrada (3xxxx)** y **19 filas de registros holding (4xxxx/4xxxxx)** en [modbus-rtu.md](modbus-rtu.md).

## Cableado y red

- Cable trenzado apantallado; todos los `A` juntos y todos los `B` juntos; pantalla a `Gnd`.
- Terminación de 120 Ω, 0,25 W mínimo, en ambos extremos del bus.
- No se recomienda topología en estrella ni derivaciones (stubs).
- No conectar más de dos hilos por terminal.
- El manual fuente incluye información general de RS485 que también aplica a otras familias Eastron; el intervalo de silencio de 60 ms mencionado en la página 15 se atribuye a los modelos Eastron 1000 y 2000.

## Archivos de este dispositivo

- [modbus-rtu.md](modbus-rtu.md) — protocolo, mapa de registros, formato IEEE 754, funciones y ejemplos.
- [notas-fuente.md](notas-fuente.md) — contradicciones y erratas detectadas en el documento V1.7.

## Fuente

- `SDM630MCT_MODBUS.pdf`, «Eastron SDM630MCT Smart Meter Modbus Protocol Implementation V1.7», 24 páginas. Las referencias de página del documento normalizado corresponden a este PDF.
