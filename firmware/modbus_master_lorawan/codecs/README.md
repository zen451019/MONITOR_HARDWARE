# Codecs LoRaWAN por perfil

Cada device profile de ChirpStack usa un decoder independiente porque los bits del
payload comparten posiciones pero tienen distinto significado segun el dispositivo.

| Device profile | Perfil firmware | Decoder |
| --- | --- | --- |
| DSE6120 | `include/profiles/dse6120.h` | `dse6120.js` |
| SDM630MCT + N4C + PT2x | `include/profiles/sdm630_n4c_pt100.h` | `sdm630_n4c_pt100.js` |

## Mapeo del perfil SDM630MCT + N4C + PT2x

| Bit | Contenido | Origen | Claves de salida |
| --- | --- | --- | --- |
| 0 | Energia activa total | SDM630 `0x0156` f32 kWh | `energy` (legacy) |
| 1 | Tension L1-L2 / L2-L3 / L3-L1 | SDM630 `0x00C8/CA/CC` f32 V | `voltage.ch1..ch3` (legacy) |
| 2 | Corriente L1 / L2 / L3 | SDM630 `0x0006/08/0A` f32 A | `current.ch1..ch3` (legacy) |
| 3 | Potencia activa, aparente, reactiva, FP | SDM630 `0x0034/38/3C/3E` f32 | `real_power`, `apparent_power`, `reactive_power`, `power_factor` (legacy) |
| 4 | Presion 0-10 bar (1 canal) | N4C CH2 `0x0001` u16 0,01 mA | `humidity.ch1` (provisional) |
| 5 | Temperatura de agua (1 canal) | PT2x `0x0000` s16 0,1 C | `luminosity.ch1` (provisional) |
| 6 | Resistencia PT100 | PT2x `0x0020` u16 0,1 ohm | `pt100_resistance_ohm` |
| 7 | Frecuencia | SDM630 `0x0046` f32 Hz | `frequency` (legacy) |

El decoder convierte la lectura cruda del N4C con la escala 4-20 mA / 0-10 bar:

```
pressure_bar = (raw - 400) * 0.00625
```

Devuelve `null` fuera del rango 3,6-20,4 mA. La resistencia PT100 se entrega en ohm
y la temperatura en grados Celsius. Las claves legacy y las nuevas usan la forma
`{ ch1: [{ value, time }] }`; las nuevas declaran `channels: 1` explicitamente.

**Nota provisional:** hasta que la plataforma tenga variables de presion y
temperatura, el decoder publica la presion como `humidity` y la temperatura como
`luminosity`, cada una en un solo canal (`ch1`). Los campos nuevos declaran
`channels: 1` explicitamente para que el backend reconozca la forma
`{ ch1: [{ value, time }] }`. Los valores conservan su magnitud real (bar y C);
solo cambia el nombre y la forma de salida.
