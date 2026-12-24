// =============================================================================================
// ChirpStack decoder for the DSE6120 (GenComm) -> LoRaWAN payload.
// =============================================================================================
// Wire format (unchanged framing):
//   [ msgId(1B) ][ timestamp(4B BE, UNIX) ][ activateByte(1B) ][ lenBytes(1B per active bit) ][ dataBlocks ]
//
// - activateByte: one bit per group (bit 0..7).
// - lenBytes: one byte per active bit, in ascending bit order (LSB->MSB); value = number of
//   4-byte values in that group's data block.
// - Each value is ALWAYS a 4-byte big-endian int32 (16-bit values are zero/sign-extended by the
//   firmware). Signed 16-bit fields (power_factor, temperature) arrive sign-extended.
//
// Output (data.measurements) is backward compatible with the previous meter codec:
//   * Legacy keys keep the old shape:  measurements.<key> = { ch1: [ {value, time} ] }
//     - voltage / current:            measurements.<key> = { ch1:[..], ch2:[..], ch3:[..] }
//   * New genset scalar keys also use channel shape (ch1 only): measurements.<key> = { ch1: [ {value, time} ] }
//   * Status key keeps its special shape: measurements.status_word = { value, unit, time, alarms }
// The legacy keys are sourced from the generator so the platform keeps working; the new keys
// can be ignored by consumers that do not know them.
// =============================================================================================

const SENSOR_CONFIG = {
  // group 0: energy / maintenance
  0: {
    name: "energy",
    kind: "fields",
    fields: [
      { out: "energy",      type: "u32", scale: 0.1, unit: "kWh", legacy: true },
      { out: "run_seconds", type: "u32", scale: 1,   unit: "s" },
      { out: "num_starts",  type: "u32", scale: 1,   unit: "" },
    ],
  },
  // group 1: voltage (3 channels -> legacy voltage.ch1..ch3)
  1: { name: "voltage", kind: "channels", channels: 3, out: "voltage", type: "u32", scale: 0.1, unit: "V" },
  // group 2: current (3 channels -> legacy current.ch1..ch3)
  2: { name: "current", kind: "channels", channels: 3, out: "current", type: "u32", scale: 0.1, unit: "A" },
  // group 3: power (legacy real/apparent/reactive/power_factor)
  3: {
    name: "power",
    kind: "fields",
    fields: [
      { out: "real_power",     type: "s32", scale: 1,    unit: "W",   legacy: true },
      { out: "apparent_power", type: "u32", scale: 1,    unit: "VA",  legacy: true },
      { out: "reactive_power", type: "s32", scale: 1,    unit: "var", legacy: true },
      { out: "power_factor",   type: "s16", scale: 0.01, unit: "",    legacy: true },
    ],
  },
  // group 4: engine
  4: {
    name: "engine",
    kind: "fields",
    fields: [
      { out: "rotation_speed", type: "u16", scale: 1, unit: "rpm", channels: 1 },
      { out: "temperature",    type: "s16", scale: 1, unit: "C",   channels: 1 },
      { out: "oil_pressure", type: "u16", scale: 0.1450377377, unit: "psi", channels: 1, round: 1 },
    ],
  },
  // group 5: battery / fuel
  5: {
    name: "battery",
    kind: "fields",
    fields: [
      // Firmware sends a single battery channel: emit only ch1 (no ch2/ch3 replication).
      { out: "battery",      type: "u16", scale: 0.1, unit: "V", channels: 1 },
      { out: "charge_alt_v", type: "u16", scale: 0.1, unit: "V", channels: 1 },
      { out: "fuel_level",   type: "u16", scale: 1,   unit: "%", channels: 1 },
    ],
  },
  // group 6: status
  6: {
    name: "status",
    kind: "fields",
    fields: [
      { out: "status_word", type: "u16", scale: 1,   unit: "bits", isStatus: true },
      { out: "mains_freq",  type: "u16", scale: 0.1, unit: "Hz", channels: 1 },
    ],
  },
  // group 7: frequency (legacy frequency)
  7: {
    name: "frequency",
    kind: "fields",
    fields: [
      { out: "frequency", type: "u16", scale: 0.1, unit: "Hz", legacy: true },
    ],
  },
};

// DSE status-word alarm bits (see DSE6120 GenComm docs).
const STATUS_BITS = [
  { bit: 15, name: "unit_not_configured" },
  { bit: 13, name: "control_fail" },
  { bit: 12, name: "shutdown" },
  { bit: 11, name: "electrical_trip" },
  { bit: 10, name: "warning" },
  { bit: 7,  name: "no_sources" },
  { bit: 6,  name: "controlled_stop" },
];

// =============================================================================================
// Helpers
// =============================================================================================

function readWord(view, offset, type) {
  switch (type) {
    case "u32": return view.getUint32(offset, false);
    case "s32": return view.getInt32(offset, false);
    case "s16": return view.getInt32(offset, false); // firmware sign-extends s16
    case "u16":
    default: {
      // firmware zero-extends u16 -> int32 read is already correct (positive)
      const v = view.getInt32(offset, false);
      return v < 0 ? (v >>> 0) : v;
    }
  }
}

// "Not implemented" / "sensor absent" sentinels documented for the DSE GenComm map.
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
  if (isSentinel(raw, field.type)) return null;
  const value = raw * field.scale;
  if (field.round !== undefined) {
    const factor = Math.pow(10, field.round);
    return Math.round(value * factor) / factor;
  }
  return value;
}

function decodeStatus(word) {
  const alarms = {};
  let any = false;
  for (const { bit, name } of STATUS_BITS) {
    const set = ((word >> bit) & 1) === 1;
    alarms[name] = set;
    if (set) any = true;
  }
  return { any, alarms };
}

function readUInt32BE(buffer, offset) {
  return (
    ((buffer[offset] << 24) |
      (buffer[offset + 1] << 16) |
      (buffer[offset + 2] << 8) |
      buffer[offset + 3]) >>> 0
  );
}

// =============================================================================================
// ChirpStack entry point
// =============================================================================================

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

    // --- Header ---
    let pos = 0;
    const messageId = buffer[pos++];
    const timestamp = readUInt32BE(buffer, pos);
    pos += 4;
    const activateByte = buffer[pos++];

    // --- Active groups, in ascending bit order ---
    const activeBits = [];
    for (let bit = 0; bit < 8; bit++) {
      if ((activateByte >> bit) & 1) activeBits.push(bit);
    }

    // --- Length descriptor per active group ---
    const lengths = {};
    for (const bit of activeBits) {
      lengths[bit] = buffer[pos++] & 0x1f;
    }

    const arrivalTime = Date.now();
    const arrivalIso = new Date(arrivalTime).toISOString();
    const measurements = {};

    // --- Data blocks ---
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
          const value = isSentinel(raw, cfg.type) ? null : raw * cfg.scale;
          channels[`ch${i + 1}`] = [{ value, time: arrivalIso }];
        }
        measurements[cfg.out] = channels;
      } else {
        for (let i = 0; i < n; i++) {
          if (pos + 4 > buffer.length) throw new Error("Payload truncated");
          const field = cfg.fields[i];
          const raw = readWord(view, pos, field ? field.type : "u32");
          pos += 4;
          if (!field) continue; // extra values beyond known fields: ignore

          const value = scaleValue(raw, field);

          if (field.channels) {
            // TEST: emit the same value repeated across N channels (legacy shape).
            const channels = {};
            for (let c = 1; c <= field.channels; c++) {
              channels[`ch${c}`] = [{ value, time: arrivalIso }];
            }
            measurements[field.out] = channels;
          } else if (field.legacy) {
            // Keep the previous meter codec shape for the platform.
            measurements[field.out] = { ch1: [{ value, time: arrivalIso }] };
          } else if (field.isStatus) {
            measurements[field.out] = {
              value,
              unit: field.unit,
              time: arrivalIso,
              alarms: value === null ? null : decodeStatus(raw),
            };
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

// Expose for Node-based tests (ignored by ChirpStack).
if (typeof module !== "undefined" && module.exports) {
  module.exports = { decodeUplink };
}
