#ifndef MODBUS_CONFIG_H
#define MODBUS_CONFIG_H

#include <cstdint>
#include <Arduino.h>
#include "SensorRegistry.h"

// =================================================================================================
// RS485 Bus configuration (global, all slaves on the same bus share these parameters)
// =================================================================================================
// DSE6120 via DSE857 Modbus Passthrough: 19200 baud, 8N1, slave 11, GenComm addresses.
struct ModbusBusConfig {
    unsigned long baudRate;
    uint32_t      uartConfig;       // SERIAL_8N1, SERIAL_8E1, SERIAL_8O1, etc.
    int           rxPin;
    int           txPin;
    uint32_t      defaultTimeoutMs;
};

const ModbusBusConfig kBusCfg = {
    19200,           // baudRate
    SERIAL_8N1,      // uartConfig
    13,              // rxPin
    12,              // txPin
    1500             // defaultTimeoutMs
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

#define DEV_DSE6120 11   // Controlador de planta DSE6120 via DSE857 (GenComm, FC03, big-endian)

const ModbusDeviceCfg kDeviceCfg[] = {
    {DEV_DSE6120, 0x03, false, 1500},   // holding regs, big-endian (high byte/word first)
};

constexpr size_t kDeviceCfgCount = sizeof(kDeviceCfg) / sizeof(kDeviceCfg[0]);

// =================================================================================================
// Request table — UNA entrada por cada lectura Modbus individual
// =================================================================================================
// - Orden de la tabla = orden en que los valores se concatenan dentro de cada grupo (bit).
// - functionCode se resuelve desde kDeviceCfg o usa 0x03 por defecto.
// - channelIndex documenta el orden dentro del mismo sensorType.
// - sensorType == bit del activate byte (ver SensorRegistry.h).
// - signed16: extensión de signo al rellenar un valor de 16 bits con signo.
//
// Grupos (bit -> contenido):
//   0 energy       : gen_kwh, run_seconds, num_starts
//   1 voltage      : gen_v_l1n, gen_v_l2n, gen_v_l3n
//   2 current      : gen_i_l1, gen_i_l2, gen_i_l3
//   3 power        : gen_w_total, gen_va_total, gen_var_total, gen_pf
//   4 engine       : engine_rpm, coolant_temp, oil_press
//   5 battery      : batt_volts, charge_alt_v, fuel_level
//   6 status       : status_word, mains_freq
//   7 frequency    : gen_freq

struct ModbusRequest {
    uint8_t  slaveID;
    uint16_t startAddr;
    uint16_t numRegs;
    uint8_t  channelIndex;     // sub-índice dentro del tipo de sensor
    uint8_t  sensorType;       // bit del activate byte
    bool     swapWordOrder;    // intercambia palabra ALTA/BAJA (para 32-bit con LOW word primero)
    bool     signed16;         // valor de 16 bits con signo -> extender signo al rellenar
};

const ModbusRequest kRequests[] = {
    // --- Bit 0 "energy" ---
    {DEV_DSE6120, 0x0708, 2, 0, SENSOR_ID_BATERIA,               false, false}, // gen_kwh (u32, 0.1 kWh)
    {DEV_DSE6120, 0x0706, 2, 1, SENSOR_ID_BATERIA,               false, false}, // run_seconds (u32, s)
    {DEV_DSE6120, 0x0710, 2, 2, SENSOR_ID_BATERIA,               false, false}, // num_starts (u32)

    // --- Bit 1 "voltage" (Gen L-N, 32-bit, 0.1 V) ---
    {DEV_DSE6120, 0x0408, 2, 0, SENSOR_ID_VOLTAJE,              false, false}, // gen_v_l1n
    {DEV_DSE6120, 0x040A, 2, 1, SENSOR_ID_VOLTAJE,              false, false}, // gen_v_l2n
    {DEV_DSE6120, 0x040C, 2, 2, SENSOR_ID_VOLTAJE,              false, false}, // gen_v_l3n

    // --- Bit 2 "current" (Gen L1/L2/L3, 32-bit, 0.1 A) ---
    {DEV_DSE6120, 0x0414, 2, 0, SENSOR_ID_CORRIENTE,            false, false}, // gen_i_l1
    {DEV_DSE6120, 0x0416, 2, 1, SENSOR_ID_CORRIENTE,            false, false}, // gen_i_l2
    {DEV_DSE6120, 0x0418, 2, 2, SENSOR_ID_CORRIENTE,            false, false}, // gen_i_l3

    // --- Bit 3 "power" ---
    {DEV_DSE6120, 0x0600, 2, 0, (uint8_t)(SENSOR_ID_EXT_START + 0), false, false}, // gen_w_total (s32, W)
    {DEV_DSE6120, 0x0608, 2, 1, (uint8_t)(SENSOR_ID_EXT_START + 0), false, false}, // gen_va_total (u32, VA)
    {DEV_DSE6120, 0x0610, 2, 2, (uint8_t)(SENSOR_ID_EXT_START + 0), false, false}, // gen_var_total (s32, var)
    {DEV_DSE6120, 0x0612, 1, 3, (uint8_t)(SENSOR_ID_EXT_START + 0), false, true }, // gen_pf (s16, 0.01)

    // --- Bit 4 "engine" ---
    {DEV_DSE6120, 0x0406, 1, 0, (uint8_t)(SENSOR_ID_EXT_START + 1), false, false}, // engine_rpm (u16, rpm)
    {DEV_DSE6120, 0x0401, 1, 1, (uint8_t)(SENSOR_ID_EXT_START + 1), false, true }, // coolant_temp (s16, C)
    {DEV_DSE6120, 0x0400, 1, 2, (uint8_t)(SENSOR_ID_EXT_START + 1), false, false}, // oil_press (u16, kPa)

    // --- Bit 5 "battery" ---
    {DEV_DSE6120, 0x0405, 1, 0, (uint8_t)(SENSOR_ID_EXT_START + 2), false, false}, // batt_volts (u16, 0.1 V)
    {DEV_DSE6120, 0x0404, 1, 1, (uint8_t)(SENSOR_ID_EXT_START + 2), false, false}, // charge_alt_v (u16, 0.1 V)
    {DEV_DSE6120, 0x0403, 1, 2, (uint8_t)(SENSOR_ID_EXT_START + 2), false, false}, // fuel_level (u16, %)

    // --- Bit 6 "status" ---
    {DEV_DSE6120, 0x0306, 1, 0, (uint8_t)(SENSOR_ID_EXT_START + 3), false, false}, // status_word (u16, bits)
    {DEV_DSE6120, 0x0423, 1, 1, (uint8_t)(SENSOR_ID_EXT_START + 3), false, false}, // mains_freq (u16, 0.1 Hz)

    // --- Bit 7 "frequency" (aislada para no perderse si falla el motor) ---
    {DEV_DSE6120, 0x0407, 1, 0, (uint8_t)(SENSOR_ID_EXT_START + 4), false, false}, // gen_freq (u16, 0.1 Hz)
};

constexpr size_t kRequestCount = sizeof(kRequests) / sizeof(kRequests[0]);

// =================================================================================================
// Timing
// =================================================================================================
#ifdef SIM_POLL_INTERVAL_MS
constexpr unsigned long POLL_INTERVAL_MS = SIM_POLL_INTERVAL_MS;
#else
constexpr unsigned long POLL_INTERVAL_MS = 30000;   // Cada 30 segundos se consulta todo el bus
#endif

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
