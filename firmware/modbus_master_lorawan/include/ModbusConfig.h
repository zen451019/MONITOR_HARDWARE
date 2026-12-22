#ifndef MODBUS_CONFIG_H
#define MODBUS_CONFIG_H

#include <cstdint>
#include <Arduino.h>
#include "SensorRegistry.h"
#include "DeviceProfile.h"

// =================================================================================================
// RS485 Bus configuration (global, all slaves on the same bus share these parameters)
// =================================================================================================
struct ModbusBusConfig {
    unsigned long baudRate;
    uint32_t      uartConfig;       // SERIAL_8N1, SERIAL_8E1, SERIAL_8O1, etc.
    int           rxPin;
    int           txPin;
    uint32_t      defaultTimeoutMs;
};

// =================================================================================================
// Per-device overrides (optional — only needed when a device deviates from defaults)
// =================================================================================================
// Defaults: functionCode=0x03 (read holding registers), swapWords=false, timeoutMs=kBusCfg.defaultTimeoutMs
struct ModbusDeviceCfg {
    uint8_t  slaveID;
    uint8_t  functionCode;   // 0x03 = holding registers, 0x04 = input registers
    bool     swapWords;       // true = lo/hi byte order, false = hi/lo (big-endian)
    uint32_t timeoutMs;       // per-device timeout override
};

// =================================================================================================
// Request table entry — UNA entrada por cada lectura Modbus individual
// =================================================================================================
struct ModbusRequest {
    uint8_t  slaveID;
    uint16_t startAddr;
    uint16_t numRegs;
    uint8_t  channelIndex;     // sub-índice dentro del tipo de sensor
    uint8_t  sensorType;       // bit del activate byte
    bool     swapWordOrder;    // intercambia palabra ALTA/BAJA (para 32-bit con LOW word primero)
    bool     signed16;         // valor de 16 bits con signo -> extender signo al rellenar
};

// =================================================================================================
// Active per-device profile (tables live in include/profiles/<perfil>.h)
// =================================================================================================
#if ACTIVE_DEVICE_PROFILE == DEVICE_PROFILE_DSE6120
#include "profiles/dse6120.h"
#elif ACTIVE_DEVICE_PROFILE == DEVICE_PROFILE_SDM630_N4C_PT100
#include "profiles/sdm630_n4c_pt100.h"
#else
#error "ACTIVE_DEVICE_PROFILE invalido en include/DeviceProfile.h"
#endif

constexpr size_t kDeviceCfgCount = sizeof(kDeviceCfg) / sizeof(kDeviceCfg[0]);
constexpr size_t kRequestCount = sizeof(kRequests) / sizeof(kRequests[0]);

// =================================================================================================
// Lookup helpers (inline to avoid ODR violations)
// =================================================================================================
inline uint8_t lookupFunctionCode(uint8_t slaveID) {
    for (size_t i = 0; i < kDeviceCfgCount; ++i) {
        if (kDeviceCfg[i].slaveID == slaveID) return kDeviceCfg[i].functionCode;
    }
    return 0x03;
}

inline uint32_t lookupTimeout(uint8_t slaveID) {
    for (size_t i = 0; i < kDeviceCfgCount; ++i) {
        if (kDeviceCfg[i].slaveID == slaveID) return kDeviceCfg[i].timeoutMs;
    }
    return kBusCfg.defaultTimeoutMs;
}

inline bool lookupSwapWords(uint8_t slaveID) {
    for (size_t i = 0; i < kDeviceCfgCount; ++i) {
        if (kDeviceCfg[i].slaveID == slaveID) return kDeviceCfg[i].swapWords;
    }
    return false;
}

#endif // MODBUS_CONFIG_H
