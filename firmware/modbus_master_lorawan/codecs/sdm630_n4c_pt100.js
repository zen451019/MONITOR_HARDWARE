const SENSOR_CONFIG = {
  0: {
    name: "energy",
    kind: "fields",
    fields: [
      { out: "energy", type: "f32", scale: 1, unit: "kWh", legacy: true },
    ],
  },
  1: {
    name: "voltage",
    kind: "channels",
    channels: 3,
    out: "voltage",
    type: "f32",
    scale: 1,
    unit: "V",
  },
  2: {
    name: "current",
    kind: "channels",
    channels: 3,
    out: "current",
    type: "f32",
    scale: 1,
    unit: "A",
  },
  3: {
    name: "power",
    kind: "fields",
    fields: [
      { out: "real_power", type: "f32", scale: 1, unit: "W", legacy: true },
      { out: "apparent_power", type: "f32", scale: 1, unit: "VA", legacy: true },
      { out: "reactive_power", type: "f32", scale: 1, unit: "var", legacy: true },
      { out: "power_factor", type: "f32", scale: 1, unit: "", legacy: true },
    ],
  },
  // PROVISIONAL: la plataforma aun no tiene presion ni temperatura; se exponen
  // como humidity y luminosity en un solo canal. Los valores reales siguen
  // siendo presion (bar) y temperatura (C).
  4: {
    name: "humidity",
    kind: "fields",
    fields: [
      { out: "humidity", type: "u32", convert: n4cRawToPressureBar, channels: 1 },
    ],
  },
  5: {
    name: "luminosity",
    kind: "fields",
    fields: [
      { out: "luminosity", type: "s16", scale: 0.1, channels: 1 },
    ],
  },
  6: {
    name: "pt100_resistance",
    kind: "fields",
    fields: [
      { out: "pt100_resistance_ohm", type: "u16", scale: 0.1, unit: "ohm", channels: 1 },
    ],
  },
  7: {
    name: "frequency",
    kind: "fields",
    fields: [
      { out: "frequency", type: "f32", scale: 1, unit: "Hz", legacy: true },
    ],
  },
};

function n4cRawToPressureBar(raw) {
  if (raw < 360 || raw > 2040) return null;
  return (raw - 400) * 0.00625;
}

function readWord(view, offset, type) {
  switch (type) {
    case "f32": return view.getFloat32(offset, false);
    case "u32": return view.getUint32(offset, false);
    case "s32": return view.getInt32(offset, false);
    case "s16": return view.getInt32(offset, false);
    case "u16":
    default: {
      const value = view.getInt32(offset, false);
      return value < 0 ? (value >>> 0) : value;
    }
  }
}

function isSentinel(raw, type) {
  switch (type) {
    case "u16": return raw >= 0xFFFC && raw <= 0xFFFF;
    case "s16": return raw >= 0x7FFC && raw <= 0x7FFF;
    case "u32": return raw === 0xFFFFFFFF;
    case "s32": return raw === 0x7FFFFFFF;
    default:    return false;
  }
}

function scaleValue(raw, field) {
  if (field.convert) return field.convert(raw);
  if (isSentinel(raw, field.type)) return null;
  const value = raw * field.scale;
  return Number.isFinite(value) ? value : null;
}

function readUInt32BE(buffer, offset) {
  return (
    ((buffer[offset] << 24) |
      (buffer[offset + 1] << 16) |
      (buffer[offset + 2] << 8) |
      buffer[offset + 3]) >>> 0
  );
}

function decodeUplink(input) {
  try {
    const hexArray = input.bytes;
    if (!hexArray || !Array.isArray(hexArray)) {
      throw new Error("Invalid input: 'bytes' array is required");
    }
    const buffer = new Uint8Array(hexArray);
    if (buffer.length < 6) {
      throw new Error("Invalid payload: insufficient data length");
    }

    const view = new DataView(buffer.buffer, buffer.byteOffset, buffer.byteLength);

    let pos = 0;
    const messageId = buffer[pos++];
    const timestamp = readUInt32BE(buffer, pos);
    pos += 4;
    const activateByte = buffer[pos++];

    const activeBits = [];
    for (let bit = 0; bit < 8; bit++) {
      if ((activateByte >> bit) & 1) activeBits.push(bit);
    }

    const lengths = {};
    for (const bit of activeBits) {
      lengths[bit] = buffer[pos++] & 0x1f;
    }

    const arrivalTime = Date.now();
    const arrivalIso = new Date(arrivalTime).toISOString();
    const measurements = {};

    for (const bit of activeBits) {
      const cfg = SENSOR_CONFIG[bit];
      if (!cfg) {
        throw new Error(`No configuration for active bit ${bit}`);
      }
      const n = lengths[bit] || 0;

      if (cfg.kind === "channels") {
        const channels = {};
        for (let i = 0; i < n; i++) {
          if (pos + 4 > buffer.length) throw new Error("Payload truncated");
          const raw = readWord(view, pos, cfg.type);
          pos += 4;
          const value = scaleValue(raw, cfg);
          channels[`ch${i + 1}`] = [{ value, time: arrivalIso }];
        }
        measurements[cfg.out] = channels;
      } else {
        for (let i = 0; i < n; i++) {
          if (pos + 4 > buffer.length) throw new Error("Payload truncated");
          const field = cfg.fields[i];
          const raw = readWord(view, pos, field ? field.type : "u32");
          pos += 4;
          if (!field) continue;

          const value = scaleValue(raw, field);

          if (field.channels) {
            const channels = {};
            for (let c = 1; c <= field.channels; c++) {
              channels[`ch${c}`] = [{ value, time: arrivalIso }];
            }
            measurements[field.out] = channels;
          } else if (field.legacy) {
            measurements[field.out] = { ch1: [{ value, time: arrivalIso }] };
          } else {
            measurements[field.out] = { value, unit: field.unit, time: arrivalIso };
          }
        }
      }
    }

    return {
      data: {
        id: messageId,
        relative_timestamp: timestamp,
        arrival_date: arrivalIso,
        active_sensors: activeBits.map((b) => SENSOR_CONFIG[b].name),
        measurements,
      },
    };
  } catch (error) {
    return { error: `Decoding failed: ${error.message}`, raw_input: input };
  }
}

if (typeof module !== "undefined" && module.exports) {
  module.exports = { decodeUplink };
}
