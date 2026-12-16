#include "moteus_servo.h"

namespace poise {

using namespace moteus;

MoteusServo::MoteusServo(CanFdBus& bus, uint8_t servo_id, uint8_t host_id, uint16_t can_prefix)
    : bus_(bus), servo_id_(servo_id & 0x7f), host_id_(host_id & 0x7f), prefix_(can_prefix) {}

bool MoteusServo::appendQuery(FrameWriter& w) {
  // Mode as int8, then position/velocity/torque/q-current as float, then
  // voltage/temperature/fault as int8 (the same resolutions moteus' own
  // Python library uses by default), plus the output encoder and validity.
  w.read(Res::Int8, reg::kMode, 1);
  w.read(Res::F32, reg::kPosition, 4);
  w.read(Res::Int8, reg::kVoltage, 3);
  w.read(Res::F32, reg::kEncoder1Position, 1);
  w.read(Res::Int8, reg::kEncoderValidity, 1);
  return w.ok();
}

bool MoteusServo::send(FrameWriter& w, bool query) {
  if (query) appendQuery(w);
  const size_t n = w.finish();
  if (n == 0) return false;
  last_.id = arbitrationId(host_id_, servo_id_, query, prefix_);
  // Standard ids only go to 0x7ff; anything above needs an extended frame.
  last_.extended = last_.id > 0x7ff;
  last_.brs = true;
  last_.size = static_cast<uint8_t>(n);
  return bus_.send(last_);
}

bool MoteusServo::stop(bool query) {
  FrameWriter w(last_.data, sizeof(last_.data));
  w.writeMode(Mode::Stopped);
  return send(w, query);
}

bool MoteusServo::brake(bool query) {
  FrameWriter w(last_.data, sizeof(last_.data));
  w.writeMode(Mode::Brake);
  return send(w, query);
}

bool MoteusServo::query() {
  FrameWriter w(last_.data, sizeof(last_.data));
  return send(w, true);
}

bool MoteusServo::position(const MoteusPositionCommand& c, bool query) {
  FrameWriter w(last_.data, sizeof(last_.data));
  // Mode must be the first register written in a command frame (registers.md).
  w.writeMode(Mode::Position);
  const float block[6] = {c.position_rev, c.velocity_hz,  c.feedforward_nm,
                          c.kp_scale,     c.kd_scale,     c.max_torque_nm};
  w.writeF32(reg::kCommandPosition, block, 6);
  if (c.watchdog_timeout_s > 0.0f && isfinite(c.watchdog_timeout_s)) {
    w.writeF32(reg::kCommandWatchdogTimeout, c.watchdog_timeout_s);
  }
  if (isfinite(c.velocity_limit_hz) || isfinite(c.accel_limit_hz_s)) {
    const float limits[2] = {c.velocity_limit_hz, c.accel_limit_hz_s};
    w.writeF32(reg::kCommandVelocityLimit, limits, 2);
  }
  if (isfinite(c.ki_limit_scale)) w.writeF32(reg::kCommandKiLimitScale, c.ki_limit_scale);
  return send(w, query);
}

bool MoteusServo::torque(float torque_nm, float max_torque_nm, float watchdog_timeout_s,
                         bool query) {
  if (!isfinite(torque_nm)) torque_nm = 0.0f;
  const float cap = fabsf(max_torque_nm);
  if (torque_nm > cap) torque_nm = cap;
  if (torque_nm < -cap) torque_nm = -cap;
  MoteusPositionCommand c;
  c.position_rev = NAN;
  c.velocity_hz = 0.0f;
  c.feedforward_nm = torque_nm;
  c.kp_scale = 0.0f;
  c.kd_scale = 0.0f;
  c.max_torque_nm = cap;
  c.watchdog_timeout_s = watchdog_timeout_s;
  c.ki_limit_scale = 0.0f;  // no integral action in pure torque mode
  return position(c, query);
}

bool MoteusServo::handle(const CanFdFrame& frame, uint32_t now_ms) {
  // Replies come from (servo id) to (our host id): source in bits 8-14.
  const uint8_t source = (frame.id >> 8) & 0x7f;
  const uint8_t dest = frame.id & 0x7f;
  if (source != servo_id_ || dest != host_id_) return false;
  if (((frame.id >> 16) & 0x1fff) != prefix_) return false;

  RegisterValue values[24];
  RegisterError errors[4];
  const ParseResult r = parseReply(frame.data, frame.size, values, 24, errors, 4);
  state_.errors += static_cast<uint32_t>(r.errors);
  for (size_t i = 0; i < r.values; ++i) {
    const float v = values[i].value;
    switch (values[i].reg) {
      case reg::kMode: state_.mode = static_cast<Mode>(static_cast<uint8_t>(v)); break;
      case reg::kPosition: state_.position_rev = v; break;
      case reg::kVelocity: state_.velocity_hz = v; break;
      case reg::kTorque: state_.torque_nm = v; break;
      case reg::kQCurrent: state_.q_current_a = v; break;
      case reg::kVoltage: state_.voltage_v = v; break;
      case reg::kTemperature: state_.temperature_c = v; break;
      case reg::kFault: state_.fault = static_cast<uint8_t>(v); break;
      case reg::kEncoder1Position: state_.encoder1_rev = v; break;
      case reg::kEncoderValidity: state_.encoder_validity = static_cast<uint8_t>(v); break;
      default: break;
    }
  }
  if (r.values > 0) {
    state_.replies++;
    state_.last_reply_ms = now_ms;
  }
  return true;
}

void MoteusTorqueDriver::write(float command) {
  if (!enabled_) return;
  servo_.torque(command * max_torque_, max_torque_, timeout_);
}

void MoteusTorqueDriver::setEnabled(bool enabled) {
  enabled_ = enabled;
  if (!enabled) servo_.stop();
}

const char* moteusFaultName(uint8_t code) {
  switch (code) {
    case 0: return "none";
    case 32: return "calibration fault";
    case 33: return "motor driver fault";
    case 34: return "over voltage";
    case 35: return "encoder fault";
    case 36: return "motor not configured";
    case 37: return "pwm cycle overrun";
    case 38: return "over temperature";
    case 39: return "outside limit";
    case 40: return "under voltage";
    case 41: return "config changed";
    case 42: return "theta invalid";
    case 43: return "position invalid";
    case 44: return "driver enable fault";
    case 45: return "stop position deprecated";
    case 46: return "timing violation";
    case 47: return "bemf feedforward no accel";
    case 48: return "invalid limits";
    case 49: return "position control error";
    case 50: return "velocity control error";
    case 51: return "FET junction over temperature";
    case 52: return "motor over temperature";
    case 96: return "limit: max velocity";
    case 97: return "limit: max power";
    case 98: return "limit: max system voltage";
    case 99: return "limit: max current";
    case 100: return "limit: fault temperature";
    case 101: return "limit: motor temperature";
    case 102: return "limit: commanded max torque";
    case 103: return "limit: position bounds";
    case 104: return "flux braking active";
    case 105: return "field weakening active";
    case 106: return "limit: FET junction temperature";
    default: return "unknown";
  }
}

}  // namespace poise
