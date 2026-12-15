#ifndef DEVICES_TYPES_H
#define DEVICES_TYPES_H

#include <cstdint>
#include <cstddef>

// =================================================================================================
// Tipos comunes del modelo de Devices Modbus -> Sparkplug
// =================================================================================================

// Una peticion Modbus = un bloque de registros contiguos de UN Device.
struct ModbusBlock {
    uint8_t  functionCode;   // 0x03 = holding, 0x04 = input
    uint16_t startAddr;
    uint16_t numRegs;
};

// Una senal decodificada dentro de un bloque del Device.
struct ModbusSignal {
    uint8_t sensorType;      // SENSOR_ID_*
    uint8_t channel;
    uint8_t blockIndex;      // indice DENTRO de DeviceConfig.blocks
    float (*decode)(const uint8_t* data, size_t len);
};

// Mapeo de una senal Modbus a una metrica Sparkplug del Device.
struct SpbMetricDef {
    uint8_t     sensorType;
    uint8_t     channel;
    uint32_t    datatype;    // SPB_DT_*
    uint16_t    offset;      // alias = device.aliasBase + offset
    const char* name;
};

struct DeviceConfig {
    const char* deviceId;    // Sparkplug Device ID
    uint8_t     slaveId;     // Modbus slave address
    uint16_t    aliasBase;   // primer alias del Device
    uint32_t    timeoutMs;

    const ModbusBlock*  blocks;
    size_t              blockCount;

    const ModbusSignal* signals;
    size_t              signalCount;

    const SpbMetricDef* metrics;
    size_t              metricCount;
};

template <typename T, size_t N>
constexpr size_t arrayCount(const T (&)[N]) { return N; }

#endif // DEVICES_TYPES_H
