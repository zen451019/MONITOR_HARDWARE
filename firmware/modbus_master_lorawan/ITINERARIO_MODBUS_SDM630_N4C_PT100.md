# Itinerario Modbus — `sdm630_n4c_pt100`

Segundo perfil de `modbus_master_lorawan`. Comparte el firmware y el framing LoRaWAN
con el perfil DSE6120; cambian credenciales, dispositivos Modbus y decoder.

## Bus y dispositivos

Bus RS485 unico: `9600 8N1`, RX GPIO 13, TX GPIO 12, timeout por defecto 2000 ms.

| Dispositivo | Slave | FC | Config |
| --- | ---: | :---: | --- |
| Eastron SDM630MCT | 1 | `0x04` | input registers, float32 big-endian |
| N4C | 2 | `0x04` | entrada analogica CH2, u16 0,01 mA |
| PT21A01 / PT22B01 | 3 | `0x03` | holding registers, PT100 |

## Request table (`include/profiles/sdm630_n4c_pt100.h`)

| Bit | Grupo | Slave | Direccion | Regs | Tipo | Descripcion |
| ---: | --- | ---: | --- | ---: | --- | --- |
| 0 | energy | 1 | `0x0156` | 2 | f32 kWh | Energia activa total |
| 1 | voltage | 1 | `0x00C8` | 2 | f32 V | Tension L1-L2 |
| 1 | voltage | 1 | `0x00CA` | 2 | f32 V | Tension L2-L3 |
| 1 | voltage | 1 | `0x00CC` | 2 | f32 V | Tension L3-L1 |
| 2 | current | 1 | `0x0006` | 2 | f32 A | Corriente L1 |
| 2 | current | 1 | `0x0008` | 2 | f32 A | Corriente L2 |
| 2 | current | 1 | `0x000A` | 2 | f32 A | Corriente L3 |
| 3 | power | 1 | `0x0034` | 2 | f32 W | Potencia activa total |
| 3 | power | 1 | `0x0038` | 2 | f32 VA | Potencia aparente total |
| 3 | power | 1 | `0x003C` | 2 | f32 var | Potencia reactiva total |
| 3 | power | 1 | `0x003E` | 2 | f32 | Factor de potencia total |
| 4 | EXT+1 | 2 | `0x0001` | 1 | u16 0,01 mA | Presion, sensor 4-20 mA / 0-10 bar (CH2, 1 canal) |
| 5 | EXT+2 | 3 | `0x0000` | 1 | s16 0,1 C | Temperatura del agua (PT100, 1 canal) |
| 6 | EXT+3 | 3 | `0x0020` | 1 | u16 0,1 ohm | Resistencia PT100 |
| 7 | EXT+4 | 1 | `0x0046` | 2 | f32 Hz | Frecuencia |

Total: 15 requests. El firmware entrega los valores crudos ya normalizados en
bloques de 4 bytes; el decoder `codecs/sdm630_n4c_pt100.js` aplica escalas y
conversiones.

**Nota provisional:** la plataforma todavia no tiene variables de presion ni
temperatura; por eso el decoder entrega la presion como `humidity` y la
temperatura como `luminosity`, cada una en un solo canal (`ch1`), con
`channels: 1` explicito. Los valores reales (bar y C) no cambian.

## Compilacion

```
pio run -e sdm630-n4c-pt100 -t upload
```

Credenciales locales (no versionadas): `include/credentials/sdm630_n4c_pt100/loraconfig.h`.
Usar `include/credentials/loraconfig.example.h` como base.

## Pruebas con gateway de canal unico

El entorno `sdm630-singlech` fuerza el uplink en una sola frecuencia para un gateway
que solo escucha un canal. Por defecto usa el canal 0 de US915 (902,3 MHz) con
DR3 (SF7/125 kHz):

```
pio run -e sdm630-singlech -t upload
```

Para cambiar la frecuencia o el datarate se editan `TEST_LORAWAN_FREQ_HZ` y
`TEST_LORAWAN_DR` en `platformio.ini`. Este entorno no modifica los perfiles de
produccion.

## ChirpStack

Asignar `codecs/sdm630_n4c_pt100.js` como decoder al device profile de este equipo.
El perfil DSE6120 sigue usando `codecs/dse6120.js`.
