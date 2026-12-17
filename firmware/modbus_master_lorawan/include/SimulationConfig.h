#ifndef SIMULATION_CONFIG_H
#define SIMULATION_CONFIG_H

// =================================================================================================
// Simulation mode switch.
// =================================================================================================
// Enabled only by the PlatformIO env `ttgo-lora32-v21-sim` (-DSIMULATION_MODE=1).
// Production builds keep doing real Modbus RTU reads.

#ifndef SIMULATION_MODE
#define SIMULATION_MODE 0
#endif

// =================================================================================================
// Nominal values (three-phase generator set model, DSE6120 GenComm addresses).
// =================================================================================================

constexpr float SIM_NOMINAL_VOLTAGE = 127.0f;   // V phase-neutral
constexpr float SIM_NOMINAL_CURRENT = 10.0f;    // A per phase
constexpr float SIM_NOMINAL_FREQ    = 60.0f;    // Hz

constexpr float SIM_COOLANT_TEMP_C  = 72.0f;    // C
constexpr float SIM_OIL_PRESS_KPA   = 400.0f;   // kPa
constexpr float SIM_BATT_VOLTS      = 27.6f;    // V
constexpr float SIM_ALT_VOLTS       = 14.1f;    // V
constexpr float SIM_FUEL_LEVEL_PCT  = 72.0f;    // %
constexpr uint32_t SIM_RUN_SECONDS_START = 343080;  // 95.3 h
constexpr uint32_t SIM_STARTS_START      = 138;

// =================================================================================================
// Alert thresholds used by the injected faults (must match the backend expectations).
// =================================================================================================

constexpr float SIM_VOLTAGE_NORMAL_MIN = 115.0f;
constexpr float SIM_VOLTAGE_NORMAL_MAX = 140.0f;
constexpr float SIM_CURRENT_ALERT      = 20.0f;   // A
constexpr float SIM_FREQ_NORMAL_MIN    = 59.5f;
constexpr float SIM_FREQ_NORMAL_MAX    = 60.5f;
constexpr float SIM_PF_ALERT           = 0.85f;

// =================================================================================================
// Fault scheduling.
// =================================================================================================

constexpr int SIM_FAULT_INTERVAL_MIN  = 8;    // cycles between faults
constexpr int SIM_FAULT_INTERVAL_MAX  = 15;
constexpr int SIM_FAULT_MIN_CYCLES    = 1;    // fault duration
constexpr int SIM_FAULT_MAX_CYCLES    = 3;

// Initial active energy counter (kWh).
constexpr float SIM_ENERGY_START_KWH = 1631.4f;

#endif // SIMULATION_CONFIG_H
