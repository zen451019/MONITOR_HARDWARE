#ifndef DEVICE_PROFILE_H
#define DEVICE_PROFILE_H

// =================================================================================================
// Perfil de dispositivo de pruebas activo
// =================================================================================================
// Cada perfil conserva su tabla de bloques, senales y metricas en
// include/devices/<Nombre>.h. Para alternar de dispositivo edita solo
// ACTIVE_DEVICE_PROFILE; no hace falta borrar los demas perfiles.

#define DEVICE_PROFILE_TRIFASICO 1
#define DEVICE_PROFILE_SDM630    2

#define ACTIVE_DEVICE_PROFILE    DEVICE_PROFILE_SDM630

#endif // DEVICE_PROFILE_H
