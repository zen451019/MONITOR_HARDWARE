#ifndef DEVICE_PROFILE_H
#define DEVICE_PROFILE_H

// =================================================================================================
// Selector de perfil de dispositivo activo
// =================================================================================================
// Cada equipo tiene su tabla Modbus en include/profiles/<perfil>.h y sus
// credenciales LoRaWAN en include/credentials/<perfil>/loraconfig.h.
// El entorno de PlatformIO elige el perfil con -DACTIVE_DEVICE_PROFILE=<id>.
// Si no se define, se usa el perfil DSE6120 (comportamiento historico).

#define DEVICE_PROFILE_DSE6120          1
#define DEVICE_PROFILE_SDM630_N4C_PT100 2

#ifndef ACTIVE_DEVICE_PROFILE
#define ACTIVE_DEVICE_PROFILE DEVICE_PROFILE_DSE6120
#endif

#endif // DEVICE_PROFILE_H
