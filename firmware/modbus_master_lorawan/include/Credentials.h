#ifndef CREDENTIALS_H
#define CREDENTIALS_H

// =================================================================================================
// Selector de credenciales LoRaWAN segun el perfil activo
// =================================================================================================
// Los archivos bajo include/credentials/<perfil>/loraconfig.h no se versionan.
// Ver include/credentials/loraconfig.example.h para la plantilla.

#include "DeviceProfile.h"

#if ACTIVE_DEVICE_PROFILE == DEVICE_PROFILE_DSE6120
#include "credentials/dse6120/loraconfig.h"
#elif ACTIVE_DEVICE_PROFILE == DEVICE_PROFILE_SDM630_N4C_PT100
#include "credentials/sdm630_n4c_pt100/loraconfig.h"
#else
#error "ACTIVE_DEVICE_PROFILE invalido en include/DeviceProfile.h"
#endif

#endif // CREDENTIALS_H
