#pragma once

#include "itp_packets.h"
#include <cmath>
#include <cstdint>
#include <optional>

namespace itp_packet {

// Settings that replace each other as a unit. Power, mode and target temperature only make sense together.
enum SettingsGroup : uint8_t {
  SETTINGS_CLIMATE = 0x01,
  SETTINGS_FAN = 0x02,
  SETTINGS_VANE = 0x04,
  SETTINGS_HORIZONTAL_VANE = 0x08,
};
const uint8_t SETTINGS_GROUP_COUNT = 4;

// Returns the SettingsGroups a set request changes
inline uint8_t settings_groups(const SettingsSetRequestPacket &packet) {
  return (packet.get_flags() & 0x07 ? SETTINGS_CLIMATE : 0) | (packet.get_flags() & 0x08 ? SETTINGS_FAN : 0) |
         (packet.get_flags() & 0x10 ? SETTINGS_VANE : 0) | (packet.get_flags_2() & 0x01 ? SETTINGS_HORIZONTAL_VANE : 0);
}

// What the heat pump's next settings report should show, given the commands sent to it
class ExpectedSettings {
 public:
  void add(const SettingsSetRequestPacket &packet) {
    drop(settings_groups(packet));
    const uint8_t flags = packet.get_flags();
    if (flags & 0x01)
      power_ = packet.get_power() != 0;
    if (flags & 0x02)
      mode_ = base_mode(packet.get_mode());
    if (flags & 0x04)
      target_temperature_ = packet.get_target_temp();
    if (flags & 0x08)
      fan_ = packet.get_fan();
    if (flags & 0x10)
      vane_ = packet.get_vane();
    if (packet.get_flags_2() & 0x01)
      horizontal_vane_ = packet.get_horizontal_vane();
  }

  void drop(uint8_t groups) {
    if (groups & SETTINGS_CLIMATE) {
      power_.reset();
      mode_.reset();
      target_temperature_.reset();
    }
    if (groups & SETTINGS_FAN)
      fan_.reset();
    if (groups & SETTINGS_VANE)
      vane_.reset();
    if (groups & SETTINGS_HORIZONTAL_VANE)
      horizontal_vane_.reset();
  }

  // Is anything expected of these SettingsGroups?
  bool includes(uint8_t groups) const {
    return ((groups & SETTINGS_CLIMATE) && (power_ || mode_ || target_temperature_)) ||
           ((groups & SETTINGS_FAN) && fan_) || ((groups & SETTINGS_VANE) && vane_) ||
           ((groups & SETTINGS_HORIZONTAL_VANE) && horizontal_vane_);
  }

  bool operator==(const ExpectedSettings &) const = default;

  bool matches(const SettingsGetResponsePacket &report) const {
    return (!power_ || *power_ == (report.get_power() != 0)) && (!mode_ || *mode_ == base_mode(report.get_mode())) &&
           (!target_temperature_ || std::fabs(*target_temperature_ - report.get_target_temp()) < 0.1f) &&
           (!fan_ || *fan_ == report.get_fan()) && (!vane_ || *vane_ == report.get_vane()) &&
           (!horizontal_vane_ || *horizontal_vane_ == report.get_horizontal_vane());
  }

 private:
  // The i-See (0x09-0x0B) and Kumo (0x21, 0x23) variants of a mode share its low bits
  static uint8_t base_mode(uint8_t mode) { return mode & 0x07; }

  std::optional<bool> power_;
  std::optional<uint8_t> mode_;
  std::optional<float> target_temperature_;
  std::optional<uint8_t> fan_;
  std::optional<uint8_t> vane_;
  std::optional<uint8_t> horizontal_vane_;
};

}  // namespace itp_packet
