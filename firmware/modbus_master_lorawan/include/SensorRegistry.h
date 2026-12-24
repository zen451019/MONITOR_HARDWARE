#ifndef SENSOR_REGISTRY_H
#define SENSOR_REGISTRY_H

#include <cstdint>
#include <array>

// =================================================================================================
// Symbolic sensor IDs = GROUP (bit) of the Activate Byte.
// =================================================================================================
// IMPORTANT! These IDs are part of the wire format of the LoRa payload
// (see construirPayloadUnificado). They must NOT be reordered or reassigned
// without coordinating with the gateway/codec owner.
//
// Genset (DSE6120) semantics for each group:
//   bit 0 = energy      : gen_kwh, run_seconds, num_starts
//   bit 1 = voltage     : gen_v_l1n / l2n / l3n   (3 channels)
//   bit 2 = current     : gen_i_l1 / l2 / l3      (3 channels)
//   bit 3 = power       : gen_w_total, gen_va_total, gen_var_total, gen_pf
//   bit 4 = engine      : rotation_speed, temperature, oil_pressure
//   bit 5 = battery     : batt_volts, charge_alt_v, fuel_level
//   bit 6 = status      : status_word, mains_freq
//   bit 7 = frequency   : gen_freq

/**
 * @def SENSOR_ID_BATERIA
 * @brief Bit 0 of the Activate Byte (group "energy").
 */
constexpr uint8_t SENSOR_ID_BATERIA = 0;

/**
 * @def SENSOR_ID_VOLTAJE
 * @brief Bit 1 of the Activate Byte (group "voltage", 3 channels).
 */
constexpr uint8_t SENSOR_ID_VOLTAJE = 1;

/**
 * @def SENSOR_ID_CORRIENTE
 * @brief Bit 2 of the Activate Byte (group "current", 3 channels).
 */
constexpr uint8_t SENSOR_ID_CORRIENTE = 2;

/**
 * @def SENSOR_ID_EXT_START
 * @brief Start of IDs for the remaining groups (Bits 3-7).
 */
constexpr uint8_t SENSOR_ID_EXT_START = 3;

/**
 * @def MAX_SENSORES_EXTERNOS
 * @brief Number of remaining available bits in the Activate Byte (3 to 7).
 */
constexpr int MAX_SENSORES_EXTERNOS = 5;

// =================================================================================================
// Priority configuration.
// =================================================================================================
// Sensors listed here trigger immediate transmission in the aggregator task.
// Add or remove IDs here without touching the rest of the logic.

/**
 * @brief Sensors that act as "Bus Drivers" (i.e. trigger the send).
 */
constexpr std::array<uint8_t, 2> DEFINED_PRIORITY_IDS = {
    SENSOR_ID_VOLTAJE,
    SENSOR_ID_CORRIENTE
};

#endif // SENSOR_REGISTRY_H
