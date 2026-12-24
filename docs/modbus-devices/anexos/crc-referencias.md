---
document: "referencias de CRC"
---

# Anexo — Cálculo y validación de CRC

## Referencias incluidas por el fabricante

Los paquetes N4C y PT100 incluyen notas con enlaces a calculadoras y bibliotecas de CRC:

| Recurso | URL |
| --- | --- |
| Calculadora CRC en línea | `http://crccalc.com/` |
| Calculadora y biblioteca de CRC (Lammert Bies) | `https://www.lammertbies.nl/comm/info/crc-calculation.html` |

Las notas originales están en `On-line CRC calculation/On-line CRC calculation 1/URL.txt` y `On-line CRC calculation/On-line CRC calculation 2/On-line CRC calculation and free library.txt` de cada paquete.

## Algoritmo usado por Modbus RTU

- CRC-16/Modbus, polinomio `0xA001` (reflejado de `0x8005`), valor inicial `0xFFFF`.
- Se procesa cada byte: `crc ^= byte`; 8 desplazamientos a la derecha; si el bit desplazado es 1, `crc ^= 0xA001`.
- El resultado se transmite al final de la trama en orden **byte bajo primero, byte alto después**.
- No se incluyen bits de inicio, parada ni paridad en el cálculo.

Implementación de referencia usada al generar esta documentación:

```python
def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc
```

## Resultado de la validación de ejemplos

Se recalcularon todas las tramas completas de los ejemplos de las tres fuentes. Resumen:

| Documento | Tramas verificadas | Resultado |
| --- | ---: | --- |
| PT21A01 / PT22B01 — Modbus RTU Protocol | 31 (+1 corregida) | 30 correctas; 1 CRC inválido en la respuesta negativa de temperatura de la fuente; la trama corregida también se valida |
| N4C — MODBUS RTU Command | 17 | Todas correctas |
| Eastron SDM630MCT V1.7 | 8 | Todas correctas |

### Excepción conocida (PT21A01 / PT22B01)

| Campo | Valor |
| --- | --- |
| Trama de la fuente | `01 03 02 FF 90 F2 3F` |
| CRC recibido en la fuente | `F2 3F` |
| CRC calculado para `01 03 02 FF 90` | `F9 D8` |
| Trama corregida propuesta | `01 03 02 FF 90 F9 D8` |
| Significado del dato | `0xFF90` = −112 → **−11,2 °C** |

La trama original se conserva en [pt21a01-pt22b01/modbus-rtu.md](../pt21a01-pt22b01/modbus-rtu.md) marcada como CRC inválido, junto con la trama corregida.

## Alcance de la validación

La validación de CRC y el conteo de tablas se ejecutaron en el repositorio de origen de esta documentación; el script de validación no se incluye en este repo. Aquí se conserva el resultado de esa validación y las tramas normalizadas en cada dispositivo.
