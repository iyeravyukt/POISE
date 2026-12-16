#include "moteus_protocol.h"

#include <math.h>
#include <string.h>

#include "can_fd.h"

namespace poise {
namespace moteus {

Quantity quantityOf(uint16_t r) {
  switch (r) {
    case 0x001: case 0x006: case 0x020: case 0x026: case 0x038: case 0x03b:
    case 0x040: case 0x041: case 0x050: case 0x052: case 0x054: case 0x130:
    case 0x131:
      return Quantity::Position;
    case 0x002: case 0x021: case 0x028: case 0x039: case 0x03c: case 0x051:
    case 0x053: case 0x055:
      return Quantity::Velocity;
    case 0x029: case 0x02e:
      return Quantity::Acceleration;
    case 0x003: case 0x022: case 0x025: case 0x030: case 0x031: case 0x032:
    case 0x033: case 0x034: case 0x03a: case 0x03d: case 0x042: case 0x045:
      return Quantity::Torque;
    case 0x004: case 0x005: case 0x01c: case 0x01d: case 0x02c:
      return Quantity::Current;
    case 0x00d: case 0x014: case 0x015: case 0x016: case 0x019: case 0x01a:
    case 0x01b: case 0x02a:
      return Quantity::Voltage;
    case 0x00a: case 0x00e:
      return Quantity::Temperature;
    case 0x027: case 0x046:
      return Quantity::Time;
    case 0x007:
      return Quantity::Power;
    case 0x010: case 0x011: case 0x012: case 0x018: case 0x023: case 0x024:
    case 0x02b: case 0x043: case 0x044: case 0x047:
      return Quantity::Pwm;
    default:
      return Quantity::Raw;
  }
}

float decodeInt(Quantity q, Res r, int32_t raw) {
  if (q == Quantity::Raw) return static_cast<float>(raw);
  const int32_t most_negative =
      r == Res::Int8 ? -128 : (r == Res::Int16 ? -32768 : static_cast<int32_t>(0x80000000u));
  if (raw == most_negative) return NAN;

  // LSB size for int8 / int16 / int32, from registers.md "Mappings".
  static const float kScale[][3] = {
      /* Raw          */ {1.0f, 1.0f, 1.0f},
      /* Position     */ {0.01f, 0.0001f, 0.00001f},
      /* Velocity     */ {0.1f, 0.00025f, 0.00001f},
      /* Acceleration */ {0.05f, 0.001f, 0.00001f},
      /* Torque       */ {0.5f, 0.01f, 0.001f},
      /* Current      */ {1.0f, 0.1f, 0.001f},
      /* Voltage      */ {0.5f, 0.1f, 0.001f},
      /* Temperature  */ {1.0f, 0.1f, 0.001f},
      /* Time         */ {0.01f, 0.001f, 0.000001f},
      /* Power        */ {10.0f, 0.05f, 0.0001f},
      /* Pwm          */ {1.0f / 127.0f, 1.0f / 32767.0f, 1.0f / 2147483647.0f},
  };
  const int col = r == Res::Int8 ? 0 : (r == Res::Int16 ? 1 : 2);
  return static_cast<float>(raw) * kScale[static_cast<int>(q)][col];
}

// ---------------------------------------------------------------- writer

bool FrameWriter::put(uint8_t b) {
  if (!ok_ || len_ >= cap_ || len_ >= 64) {
    ok_ = false;
    return false;
  }
  buf_[len_++] = b;
  return true;
}

bool FrameWriter::putVaruint(uint32_t v) {
  do {
    uint8_t b = v & 0x7f;
    v >>= 7;
    if (v) b |= 0x80;
    if (!put(b)) return false;
  } while (v);
  return true;
}

bool FrameWriter::header(uint8_t base, Res r, size_t n, uint16_t start) {
  if (n == 0) return ok_;
  const uint8_t type = static_cast<uint8_t>(base | (static_cast<uint8_t>(r) << 2));
  // Counts of 1-3 fit in the two low bits of the type byte (can.md).
  if (n <= 3) {
    if (!put(static_cast<uint8_t>(type | n))) return false;
  } else {
    if (!put(type) || !putVaruint(static_cast<uint32_t>(n))) return false;
  }
  return putVaruint(start);
}

bool FrameWriter::writeInt8(uint16_t start, const int8_t* v, size_t n) {
  if (!header(kWriteBase, Res::Int8, n, start)) return false;
  for (size_t i = 0; i < n; ++i) put(static_cast<uint8_t>(v[i]));
  return ok_;
}

bool FrameWriter::writeInt16(uint16_t start, const int16_t* v, size_t n) {
  if (!header(kWriteBase, Res::Int16, n, start)) return false;
  for (size_t i = 0; i < n; ++i) {
    const uint16_t u = static_cast<uint16_t>(v[i]);
    put(static_cast<uint8_t>(u & 0xff));
    put(static_cast<uint8_t>(u >> 8));
  }
  return ok_;
}

bool FrameWriter::writeInt32(uint16_t start, const int32_t* v, size_t n) {
  if (!header(kWriteBase, Res::Int32, n, start)) return false;
  for (size_t i = 0; i < n; ++i) {
    const uint32_t u = static_cast<uint32_t>(v[i]);
    for (int b = 0; b < 4; ++b) put((u >> (8 * b)) & 0xff);
  }
  return ok_;
}

bool FrameWriter::writeF32(uint16_t start, const float* v, size_t n) {
  if (!header(kWriteBase, Res::F32, n, start)) return false;
  for (size_t i = 0; i < n; ++i) {
    uint32_t u;
    memcpy(&u, &v[i], 4);  // IEEE 754, little endian on the wire
    for (int b = 0; b < 4; ++b) put((u >> (8 * b)) & 0xff);
  }
  return ok_;
}

bool FrameWriter::writeMode(Mode mode) {
  const int8_t m = static_cast<int8_t>(mode);
  return writeInt8(reg::kMode, &m, 1);
}

bool FrameWriter::read(Res r, uint16_t start, size_t n) {
  return header(kReadBase, r, n, start);
}

size_t FrameWriter::finish() {
  if (!ok_) return 0;
  const uint8_t target = fdLength(len_);
  if (target == 0 || target > cap_) {
    ok_ = false;
    return 0;
  }
  while (len_ < target) buf_[len_++] = kNop;
  return len_;
}

// ---------------------------------------------------------------- parser

namespace {

struct Reader {
  const uint8_t* p;
  size_t len;
  size_t pos = 0;

  bool byte(uint8_t& out) {
    if (pos >= len) return false;
    out = p[pos++];
    return true;
  }
  bool varuint(uint32_t& out) {
    out = 0;
    for (int i = 0; i < 5; ++i) {
      uint8_t b;
      if (!byte(b)) return false;
      out |= static_cast<uint32_t>(b & 0x7f) << (7 * i);
      if (!(b & 0x80)) return true;
    }
    return false;  // more than 5 bytes is invalid (can.md)
  }
  bool bytes(uint8_t* out, size_t n) {
    if (pos + n > len) return false;
    memcpy(out, p + pos, n);
    pos += n;
    return true;
  }
};

}  // namespace

ParseResult parseReply(const uint8_t* data, size_t len, RegisterValue* values,
                       size_t max_values, RegisterError* errors, size_t max_errors) {
  ParseResult result;
  Reader rd{data, len};
  uint8_t type;
  while (rd.byte(type)) {
    if (type == kNop) continue;
    if (type == kWriteError || type == kReadError) {
      uint32_t r, code;
      if (!rd.varuint(r) || !rd.varuint(code)) return result;
      if (result.errors >= max_errors) return result;
      errors[result.errors++] = {static_cast<uint16_t>(r), code, type == kWriteError};
      continue;
    }
    if ((type & 0xf0) != kReplyBase) return result;  // not something a servo sends us
    const Res res = static_cast<Res>((type >> 2) & 0x03);
    uint32_t count = type & 0x03;
    if (count == 0 && !rd.varuint(count)) return result;
    uint32_t start;
    if (!rd.varuint(start)) return result;
    for (uint32_t i = 0; i < count; ++i) {
      const uint16_t r = static_cast<uint16_t>(start + i);
      uint8_t b[4] = {0, 0, 0, 0};
      if (!rd.bytes(b, resBytes(res))) return result;
      float value;
      if (res == Res::F32) {
        uint32_t u = static_cast<uint32_t>(b[0]) | (static_cast<uint32_t>(b[1]) << 8) |
                     (static_cast<uint32_t>(b[2]) << 16) | (static_cast<uint32_t>(b[3]) << 24);
        memcpy(&value, &u, 4);
      } else {
        int32_t raw;
        if (res == Res::Int8) {
          raw = static_cast<int8_t>(b[0]);
        } else if (res == Res::Int16) {
          raw = static_cast<int16_t>(static_cast<uint16_t>(b[0] | (b[1] << 8)));
        } else {
          raw = static_cast<int32_t>(static_cast<uint32_t>(b[0]) |
                                     (static_cast<uint32_t>(b[1]) << 8) |
                                     (static_cast<uint32_t>(b[2]) << 16) |
                                     (static_cast<uint32_t>(b[3]) << 24));
        }
        value = decodeInt(quantityOf(r), res, raw);
      }
      if (result.values >= max_values) return result;
      values[result.values++] = {r, value};
    }
  }
  result.ok = true;
  return result;
}

}  // namespace moteus
}  // namespace poise
