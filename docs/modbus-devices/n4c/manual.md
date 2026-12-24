---
device: "N4C"
document: "manual"
source: "N4CID08 N4CIE16 N4CIF24 Manual/N4CID08 N4CIE16 N4CIF24 Manual.pdf"
pages: 4
---

# Manual N4C — versión normalizada

> Fuente: `N4CID08 N4CIE16 N4CIF24 Manual.pdf`. Referencias de página entre corchetes. Los valores dudosos se señalan en [notas-fuente.md](notas-fuente.md).

## Características [p. 1]

1. Tensión de trabajo: dos versiones, **DC 5 V** o **DC 7–24 V**.
2. Consumo: reposo 6–7 mA; trabajo 11–29 mA.
3. Comandos Modbus RTU estándar; códigos de función: escritura `06`/`16`, lectura `03`/`04`.
4. Reset por hardware; RS485 con protección TVS contra sobretensiones y protección contra inversión de alimentación.
5. En modo comando Modbus se pueden usar hasta **64 dispositivos en paralelo**.
6. Velocidad por defecto: **9600 bps**; seleccionable por comando: 1200, 2400, 4800, 19200, 38400, 57600 y 115200 bps.
7. Modo de comprobación seleccionable: sin comprobación, paridad par o paridad impar.
8. Tiempo de retorno de datos configurable; máximo **1000 ms**.

Es la versión de tira de pines de **2,54 mm** del colector RS485 de corriente y tensión; es totalmente compatible con la versión de bornera **N4AIA08 / N4AIB16 / N4AIC24**. El tamaño se redujo al mínimo para usarse como placa núcleo e incrustarse en una placa base. [p. 1]

## Versiones [p. 1–2]

| Modelo | Adquisición | Dimensiones (solo placa / con pines) | Peso (solo placa / con pines) |
| --- | --- | --- | --- |
| **N4CID08** | 8 canales 0–20 mA / 4–20 mA | 42 × 17,8 × 5 mm / 42 × 17,8 × 11 mm | 4 g / 4,6 g |
| **N4CIE16** | 15 canales 0–20 mA / 4–20 mA + 1 canal de tensión 0–30 V | 44 × 35,6 × 5 mm / 44 × 35,6 × 11 mm | 7,6 g / 9,2 g |
| **N4CIF24** | 22 canales 0–20 mA / 4–20 mA + 2 canales de tensión 0–30 V | 44 × 55,9 × 5 mm / 44 × 55,9 × 11 mm | 11,2 g / 13,7 g |

## Definición de interfaz [p. 2]

| Pin / etiqueta | Función |
| --- | --- |
| `V` | Alimentación positiva |
| `G` | Alimentación negativa |
| `I1`…`I22` | Entrada de corriente, canal 1…22 (según modelo) |
| `V1`, `V2` | Entrada de tensión, canal 1 y 2 (según modelo) |
| `A+` | Señal RS485 A+ |
| `B-` | Señal RS485 B- |

## Aplicaciones indicadas [p. 2]

- Expansión de salidas de PLC.
- Domótica / smart home / automatización del hogar.
- Cámaras PTZ CCTV.
- Monitorización de seguridad.
- Sistemas de identificación.
- Control de motor adelante/atrás.
- Control automático de cortinas.
- Instrumentación de corriente 4–20 mA.
- Instrumentación de tensión 0–10 V / 24 V.

## Diagrama de conexión [p. 3]

![Placas N4C y asignación de canales](assets/manual_p03_pinout.png)

La imagen muestra las tres variantes:

- **8 canales de corriente**: alimentación DC 5 V / 7–24 V; sensores de corriente 4–20 mA / 0–20 mA en `I1…I8`; RS485 en el extremo derecho.
- **15 canales de corriente + 1 de tensión**: sensores de corriente en `I1…I15`; sensor de tensión en `V1`; alimentación y RS485.
- **22 canales de corriente + 2 de tensión**: sensores de corriente en `I1…I22`; sensores de tensión en `V1/V2`; alimentación y RS485.

> La imagen etiqueta el sensor de tensión como **0–5 V / 0–10 V / 0–30 V**; el texto del manual indica **0–30 V**. Se conserva la discrepancia en [notas-fuente.md](notas-fuente.md).

## Conexión de sensores y bus RS485 [p. 4]

![Conexión de sensores de 3 y 2 hilos y bus RS485](assets/manual_p04_wiring.png)

### Sensor de corriente de 3 hilos

Según el diagrama «Three-wire sensor wiring diagram»:

- `VIN` del módulo al positivo de la alimentación 1; `GND` del módulo al negativo de la alimentación 1.
- El sensor de 4–20 mA / 0–20 mA de 3 hilos se alimenta con la alimentación 2: `+` al positivo y `-` al negativo.
- La señal `S` del sensor va a la entrada `I1…I24` del módulo.
- El `GND` del módulo se une al negativo de la alimentación 2.
- El diagrama etiqueta la alimentación como **DC 7–25 V**.

### Sensor de corriente de 2 hilos

Según el diagrama «Two-wire sensor wiring diagram»:

- `VIN` y `GND` del módulo a la alimentación 1.
- El lazo del sensor de 4–20 mA / 0–20 mA de 2 hilos va entre `I1…I24` y `GND` del módulo.
- El positivo de la alimentación 2 alimenta el lazo; el negativo se une a `GND`.

### Bus RS485

El diagrama muestra PC con adaptador USB-RS485 (UD48501), PLC, HMI y varios módulos N4C compartiendo el bus:

- Todas las conexiones `A+` juntas y todas las `B-` juntas.
- Topología de bus lineal (daisy-chain).
- Los módulos comparten alimentación y el bus de datos.

## Resumen de compatibilidad

- El manual y `Demo.txt` declaran compatibilidad con la versión de bornera **N4AIA08 / N4AIB16 / N4AIC24**.
- El protocolo usa los mismos ID de producto 2508/2516/2524; en la tabla de registros el fabricante lista los nombres antiguos `N4AIA08`, `N4AIB16`, `N4AIC24` como referencia. Ver [notas-fuente.md](notas-fuente.md).

## Referencias

- Protocolo y registros: [modbus-rtu.md](modbus-rtu.md).
- Discrepancias: [notas-fuente.md](notas-fuente.md).
