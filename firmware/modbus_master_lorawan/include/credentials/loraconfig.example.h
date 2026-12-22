#ifndef LORA_CONFIG_H
#define LORA_CONFIG_H

// =================================================================================================
// Plantilla de credenciales LoRaWAN
// =================================================================================================
// Copiar este archivo a include/credentials/<perfil>/loraconfig.h y cargar los
// valores reales del registro del dispositivo en el network server.
// Los archivos include/credentials/<perfil>/loraconfig.h estan en .gitignore.
//
//   DevEUI  : 8 bytes  (MSB first, as printed by the console)
//   JoinEUI : 8 bytes  (a.k.a. AppEUI; all zeros is valid for development)
//   AppKey  : 16 bytes (LoRaWAN 1.0.x: this is the root key)
//   NwkKey  : 16 bytes (LoRaWAN 1.1: set equal to AppKey for 1.0.x networks)

#include <cstdint>

// --- OTAA ---
static const uint8_t DEVEUI[8] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static const uint8_t JOINEUI[8] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static const uint8_t APPKEY[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static const uint8_t NWKKEY[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// --- ABP (activacion usada actualmente por el firmware) ---
static const uint32_t DEVADDR = 0x00000000;

static const uint8_t NWKSKEY[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static const uint8_t APPSKEY[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

/**
 * @brief Pack an 8-byte big-endian EUI array into the uint64_t expected by RadioLib.
 */
inline uint64_t lorawan_eui_to_uint64(const uint8_t* eui) {
    uint64_t value = 0;
    for (uint8_t i = 0; i < 8; ++i) {
        value = (value << 8) | eui[i];
    }
    return value;
}

#endif // LORA_CONFIG_H
