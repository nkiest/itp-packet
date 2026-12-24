#pragma once

#include "itp_requests.h"
#include "itp_packets.h"
#include "itp_systemstate.h"
#include <coroutine>
#include <expected>
#include <queue>
#include <optional>
#include <memory>
#include <variant>

namespace itp_packet {

static constexpr char HEATPUMP_TAG[] = "mitsubishi_itp.heatpump";

const size_t MAX_INFLIGHT_COMMANDS = 8;

// Requests in a row that may time out before the heat pump is treated as disconnected and the connect handshake
// is sent again. Deliberately high: some units never answer certain requests, and one answer resets the count.
const uint8_t MAX_CONSECUTIVE_TIMEOUTS = 15;

// Times a settings command is sent before giving up on a response.
const uint8_t MAX_SETTINGS_ATTEMPTS = 3;

// How long after sending a set request its answer may still arrive. Set responses don't say what they answer.
const uint32_t LATE_SET_RESPONSE_MS = 5000;

// How long after an acknowledged settings command the heat pump's report is taken as the outcome.
const uint32_t SETTINGS_SETTLE_MS = 10000;

class Heatpump;

class ClimateCommand {
 public:
  ClimateCommand() {};
  static Task send(ClimateCommand command, Heatpump &target);

  SettingsSetRequestPacket to_packet() const;
  void drop(uint8_t groups);  // Leave these SettingsGroups out

  ClimateCommand &fan_speed(SettingsSetRequestPacket::FanByte fan_speed) {
    fan_speed_ = fan_speed;
    return *this;
  }

  ClimateCommand &power(bool power_on) {
    power_ = power_on;
    return *this;
  }

  ClimateCommand &mode(SettingsSetRequestPacket::ModeByte mode) {
    mode_ = mode;
    return *this;
  }

  ClimateCommand &target_temperature_degC(float target_temperature_degC) {
    target_temperature_degC_ = target_temperature_degC;
    return *this;
  }

  ClimateCommand &vane(SettingsSetRequestPacket::VaneByte vane) {
    vane_ = vane;
    return *this;
  }

  ClimateCommand &horizontal_vane(SettingsSetRequestPacket::HorizontalVaneByte horizontal_vane) {
    horizontal_vane_ = horizontal_vane;
    return *this;
  }

 private:
  std::optional<SettingsSetRequestPacket::FanByte> fan_speed_ = std::nullopt;
  std::optional<bool> power_ = std::nullopt;
  std::optional<SettingsSetRequestPacket::ModeByte> mode_ = std::nullopt;
  std::optional<float> target_temperature_degC_ = std::nullopt;
  std::optional<SettingsSetRequestPacket::VaneByte> vane_ = std::nullopt;
  std::optional<SettingsSetRequestPacket::HorizontalVaneByte> horizontal_vane_ = std::nullopt;
};

class Heatpump : public ITPPacketReader {
 public:
  Heatpump(ITPByteProvider *byte_provider, ITPSystemState *sys_state);

  // Called to tick sending queued requests and reading bytes
  void loop();

  // Enqueues a request to be sent to the heatpump
  void enqueue_request(std::unique_ptr<RequestContext> req);

  void enable_zones(bool enable = true) { zones_enabled_ = enable; };

  // Wait this long between completion of an update and the start of the next update
  void set_update_interval(uint32_t interval_ms) { update_interval_ms_ = interval_ms; };

  // Checks to see if there is room in command_tasks_ then executes comand and stores the Task
  bool send_command(ClimateCommand command);

  bool reset_filter();

  bool set_remote_temperature(float degC);
  bool use_internal_temperature();
  bool set_zone_active(uint8_t zone, bool active = true);

 private:
  friend class ClimateCommand;

  ITPByteProvider &byte_provider_;  // UART for Heatpump
  ITPSystemState &sys_state_;       // System cache / notifier

  std::queue<std::unique_ptr<RequestContext>> request_queue_;
  Task hp_task_;  // Currently running task (for connecting and getting updates)
  std::unique_ptr<RequestContext> current_request_ctx_ = nullptr;  // Currently in-flight request to heatpump
  uint32_t update_completed_millis_ = 0;
  uint32_t packet_sent_millis_ = 0;

  // The last set request that timed out, while its answer may still arrive
  struct UnansweredSet {
    uint8_t command;
    uint32_t sent_millis;
  };
  std::optional<UnansweredSet> unanswered_set_ = std::nullopt;
  bool dropped_set_response_ = false;  // Has the current request had one dropped?
  bool may_answer_unanswered_set_(const RawPacket &response) const;

  bool connected_ = false;
  uint8_t consecutive_timeouts_ = 0;  // Requests timed out since the last response

  uint8_t settings_commands_pending_ = 0;  // ClimateCommands still waiting for a response
  bool settings_acknowledged_ = false;     // Has one ever been acknowledged?
  uint32_t settings_acknowledged_millis_ = 0;
  uint32_t settings_requests_ = 0;                             // Settings set requests so far, from any source
  uint32_t last_settings_request_[SETTINGS_GROUP_COUNT] = {};  // Number of the last one for each SettingsGroup

  void note_settings_request_(const SettingsSetRequestPacket &packet);
  uint8_t settings_replaced_since_(uint32_t request_number, uint8_t groups) const;  // Returns SettingsGroups
  void settings_command_finished_(bool acknowledged);
  void check_settings_outcome_();

  bool zones_enabled_ = false;

  // Interval at which the Heatpump class will generate it own update queries to the heatpump (if the case isn't
  // newer)
  uint32_t update_interval_ms_ = 6000;

  void write_raw_packet_(const RawPacket &packet_to_send) const;  // Write out packet to heatpump UART

  Task do_update_queries();  // Creates and enqueues Awaiters, and then processes the results
  Task do_connect();

  // Tasks for currently-in-flight-commands (held so that the coroutine frame lives)
  std::vector<Task> command_tasks_;
  // Returns true if command_tasks_ is smaller than MAX_INFLIGHT_COMMANDS
  bool check_command_queue_();

  // Creates the appropriate coroutine structure for a packet and enqueues it
  template<class ResponsePacket> Task enqueue_packet(Packet packet) {
    std::unique_ptr<RequestContext> req = std::make_unique<RequestContext>(packet);

    std::optional<ResponsePacket> response_pkt =
        co_await RequestAwaiter<ResponsePacket, Heatpump>(std::move(req), *this);

    if (!response_pkt) {
      ITP_LOGW(HEATPUMP_TAG, "No response to enqueued heatpump packet!");
    }
  };

  // Not all equipment seems to support runstate, track how many missed runstate responses so we can stop asking if it's
  // unsupported.
  uint8_t runstate_misses_ = 0;
};

}  // namespace itp_packet