#ifndef DEVICES_SDM630_MCT_H
#define DEVICES_SDM630_MCT_H

#include <cstdint>
#include <cstddef>

#include "DevicesTypes.h"
#include "ModbusConfig.h"
#include "SensorRegistry.h"
#include "SparkplugConfig.h"

// =================================================================================================
// Eastron SDM630MCT (referencia: archive/master_lora/2026-06-03_sdm630/)
// =================================================================================================
// Slave 1 (direccion del medidor de pruebas), FC 0x04 (input registers),
// valores IEEE-754 binary32 de 32 bits, registro MSB primero y byte alto
// primero (big-endian), sin escalado.
//
// Bloques agrupados por rangos contiguos documentados del manual para acotar
// el peor caso: 7 bloques * 500 ms + 6 * 10 ms = ~3.56 s por Device offline.
constexpr ModbusBlock kSdm630Blocks[] = {
    // Corrientes L1/L2/L3: 0x0006, 0x0008, 0x000A (30007/30009/30011)
    {0x04, 0x0006, 6},
    // Potencia activa total: 0x0034 (30053)
    {0x04, 0x0034, 2},
    // Potencia aparente total: 0x0038 (30057)
    {0x04, 0x0038, 2},
    // Potencia reactiva total 0x003C (30061) + factor de potencia total 0x003E (30063)
    {0x04, 0x003C, 4},
    // Frecuencia: 0x0046 (30071)
    {0x04, 0x0046, 2},
    // Voltajes linea-linea L1-L2/L2-L3/L3-L1: 0x00C8, 0x00CA, 0x00CC (30201/30203/30205)
    {0x04, 0x00C8, 6},
    // Energia activa total kWh: 0x0156 (30343)
    {0x04, 0x0156, 2},
};

const ModbusSignal kSdm630Signals[] = {
    // ---- Voltaje linea-linea (float, V) ----
    {SENSOR_ID_VOLTAJE, 0, 5, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 0); }}, // L1-L2
    {SENSOR_ID_VOLTAJE, 1, 5, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 2); }}, // L2-L3
    {SENSOR_ID_VOLTAJE, 2, 5, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 4); }}, // L3-L1

    // ---- Corriente (float, A) ----
    {SENSOR_ID_CORRIENTE, 0, 0, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 0); }}, // L1
    {SENSOR_ID_CORRIENTE, 1, 0, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 2); }}, // L2
    {SENSOR_ID_CORRIENTE, 2, 0, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 4); }}, // L3

    // ---- Potencias totales (float, W/VA/VAr) ----
    {SENSOR_ID_POTENCIA_ACTIVA,   0, 1, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 0); }},
    {SENSOR_ID_POTENCIA_APARENTE, 0, 2, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 0); }},
    {SENSOR_ID_POTENCIA_REACTIVA, 0, 3, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 0); }},

    // ---- Factor de potencia total (float) ----
    {SENSOR_ID_FACTOR_POTENCIA, 0, 3, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 2); }},

    // ---- Frecuencia (float, Hz) ----
    {SENSOR_ID_FRECUENCIA, 0, 4, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 0); }},

    // ---- Energia activa total (float, kWh) ----
    {SENSOR_ID_BATERIA, 0, 6, [](const uint8_t* d, size_t n) { return mb_f32_be(d, n, 0); }},
};

constexpr SpbMetricDef kSdm630Metrics[] = {
    {SENSOR_ID_VOLTAJE,          0, SPB_DT_FLOAT,  0, "Voltage_L1L2"},
    {SENSOR_ID_VOLTAJE,          1, SPB_DT_FLOAT,  1, "Voltage_L2L3"},
    {SENSOR_ID_VOLTAJE,          2, SPB_DT_FLOAT,  2, "Voltage_L3L1"},
    {SENSOR_ID_CORRIENTE,        0, SPB_DT_FLOAT,  3, "Current_L1"},
    {SENSOR_ID_CORRIENTE,        1, SPB_DT_FLOAT,  4, "Current_L2"},
    {SENSOR_ID_CORRIENTE,        2, SPB_DT_FLOAT,  5, "Current_L3"},
    {SENSOR_ID_FRECUENCIA,       0, SPB_DT_FLOAT,  6, "Frequency"},
    {SENSOR_ID_POTENCIA_ACTIVA,  0, SPB_DT_FLOAT,  7, "ActivePower_Total"},
    {SENSOR_ID_POTENCIA_REACTIVA,0, SPB_DT_FLOAT,  8, "ReactivePower_Total"},
    {SENSOR_ID_POTENCIA_APARENTE,0, SPB_DT_FLOAT,  9, "ApparentPower_Total"},
    {SENSOR_ID_FACTOR_POTENCIA,  0, SPB_DT_FLOAT, 10, "PowerFactor_Total"},
    {SENSOR_ID_BATERIA,          0, SPB_DT_FLOAT, 11, "ActiveEnergy_Total"},
};

constexpr DeviceConfig kSdm630Device = {
    "sdm630_1",                // deviceId
    1,                        // slaveId (direccion Modbus configurada en el medidor)
    10,                        // aliasBase (10..21)
    MODBUS_DEFAULT_TIMEOUT_MS, // timeoutMs
    kSdm630Blocks,  arrayCount(kSdm630Blocks),
    kSdm630Signals, arrayCount(kSdm630Signals),
    kSdm630Metrics, arrayCount(kSdm630Metrics),
};

static_assert(kSdm630Device.metricCount <= SPB_MAX_METRICS,
              "kSdm630Metrics excede SPB_MAX_METRICS");

#endif // DEVICES_SDM630_MCT_H
