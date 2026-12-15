#ifndef DEVICES_CONFIG_H
#define DEVICES_CONFIG_H

#include <cstdint>
#include <cstddef>

#include "ModbusConfig.h"
#include "SensorRegistry.h"
#include "SparkplugConfig.h"
#include "DevicesTypes.h"
#include "DeviceProfile.h"

// =================================================================================================
// Tabla de Devices activa
// =================================================================================================
// Cada perfil conserva sus propios bloques, senales y metricas en
// include/devices/<Nombre>.h. El selector esta en include/DeviceProfile.h.

#if ACTIVE_DEVICE_PROFILE == DEVICE_PROFILE_TRIFASICO
#include "devices/MedidorTrifasico.h"

constexpr DeviceConfig kDevices[] = {
    kTrifasicoDevice,
};
#elif ACTIVE_DEVICE_PROFILE == DEVICE_PROFILE_SDM630
#include "devices/Sdm630Mct.h"

constexpr DeviceConfig kDevices[] = {
    kSdm630Device,
};
#else
#error "ACTIVE_DEVICE_PROFILE invalido en include/DeviceProfile.h"
#endif

constexpr size_t  kDeviceCount = arrayCount(kDevices);
constexpr uint8_t kMaxDevices  = 8;

static_assert(kDeviceCount <= kMaxDevices, "Demasiados Devices para kMaxDevices");
static_assert(kDeviceCount > 0, "Debe existir al menos un Device");
static_assert(kDevices[0].aliasBase > SPB_NODE_ALIAS_END,
              "aliasBase del primer Device debe ser mayor que los alias del nodo");
static_assert(kDevices[0].metricCount <= SPB_MAX_METRICS,
              "metricCount del Device excede SPB_MAX_METRICS");

#endif // DEVICES_CONFIG_H
