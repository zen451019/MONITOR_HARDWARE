#ifndef PROFILE_SDM630_N4C_PT100_H
#define PROFILE_SDM630_N4C_PT100_H

#define DEV_SDM630 1
#define DEV_N4C    2
#define DEV_PT2X   3

const ModbusBusConfig kBusCfg = {
    9600,
    SERIAL_8N1,
    13,
    12,
    2000
};

const ModbusDeviceCfg kDeviceCfg[] = {
    {DEV_SDM630, 0x04, false, 2000},
    {DEV_N4C,    0x04, false, 2000},
    {DEV_PT2X,   0x03, false, 2000},
};

const ModbusRequest kRequests[] = {
    {DEV_SDM630, 0x0156, 2, 0, SENSOR_ID_BATERIA,               false, false},
    {DEV_SDM630, 0x00C8, 2, 0, SENSOR_ID_VOLTAJE,               false, false},
    {DEV_SDM630, 0x00CA, 2, 1, SENSOR_ID_VOLTAJE,               false, false},
    {DEV_SDM630, 0x00CC, 2, 2, SENSOR_ID_VOLTAJE,               false, false},
    {DEV_SDM630, 0x0006, 2, 0, SENSOR_ID_CORRIENTE,             false, false},
    {DEV_SDM630, 0x0008, 2, 1, SENSOR_ID_CORRIENTE,             false, false},
    {DEV_SDM630, 0x000A, 2, 2, SENSOR_ID_CORRIENTE,             false, false},
    {DEV_SDM630, 0x0034, 2, 0, (uint8_t)(SENSOR_ID_EXT_START + 0), false, false},
    {DEV_SDM630, 0x0038, 2, 1, (uint8_t)(SENSOR_ID_EXT_START + 0), false, false},
    {DEV_SDM630, 0x003C, 2, 2, (uint8_t)(SENSOR_ID_EXT_START + 0), false, false},
    {DEV_SDM630, 0x003E, 2, 3, (uint8_t)(SENSOR_ID_EXT_START + 0), false, false},
    {DEV_SDM630, 0x0046, 2, 0, (uint8_t)(SENSOR_ID_EXT_START + 4), false, false},

    {DEV_N4C,    0x0001, 1, 0, (uint8_t)(SENSOR_ID_EXT_START + 1), false, false},
    {DEV_PT2X,   0x0000, 1, 0, (uint8_t)(SENSOR_ID_EXT_START + 2), false, true },
    {DEV_PT2X,   0x0020, 1, 0, (uint8_t)(SENSOR_ID_EXT_START + 3), false, false},
};

#ifdef SIM_POLL_INTERVAL_MS
constexpr unsigned long POLL_INTERVAL_MS = SIM_POLL_INTERVAL_MS;
#else
constexpr unsigned long POLL_INTERVAL_MS = 30000;
#endif

#endif // PROFILE_SDM630_N4C_PT100_H
