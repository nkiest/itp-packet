#include "itp_heatpump.h"

namespace itp_packet {

SettingsSetRequestPacket ClimateCommand::to_packet() const {
  SettingsSetRequestPacket set_request_packet = SettingsSetRequestPacket();
  if (fan_speed_) {
    set_request_packet.set_fan(*fan_speed_);
  }
  if (power_) {
    set_request_packet.set_power(*power_);
  }
  if (mode_) {
    set_request_packet.set_mode(*mode_);
  }
  if (target_temperature_degC_) {
    set_request_packet.set_target_temperature(*target_temperature_degC_);
  }
  if (vane_) {
    set_request_packet.set_vane(*vane_);
  }
  if (horizontal_vane_) {
    set_request_packet.set_horizontal_vane(*horizontal_vane_);
  }

  return set_request_packet;
}

void ClimateCommand::drop(uint8_t groups) {
  if (groups & SETTINGS_CLIMATE) {
    power_.reset();
    mode_.reset();
    target_temperature_degC_.reset();
  }
  if (groups & SETTINGS_FAN)
    fan_speed_.reset();
  if (groups & SETTINGS_VANE)
    vane_.reset();
  if (groups & SETTINGS_HORIZONTAL_VANE)
    horizontal_vane_.reset();
}

// Static, with its own copy of the command: a coroutine outlives the caller's.
Task ClimateCommand::send(ClimateCommand command, Heatpump &target) {
  target.settings_commands_pending_++;
  bool acknowledged = false;

  for (uint8_t attempt = 1; attempt <= MAX_SETTINGS_ATTEMPTS; attempt++) {
    const SettingsSetRequestPacket packet = command.to_packet();
    const uint8_t groups = settings_groups(packet);

    auto context = std::make_unique<RequestContext>(packet);
    context->repeated_if_unanswered = true;
    RequestAwaiter<SetResponsePacket, Heatpump> request(std::move(context), target);
    target.sys_state_.expect_settings(packet);
    const uint32_t request_number = target.settings_requests_;

    if (co_await request) {
      acknowledged = true;
      break;
    }
    ITP_LOGW(HEATPUMP_TAG, "No response from set request! (Attempt %u of %u)", (unsigned) attempt,
             (unsigned) MAX_SETTINGS_ATTEMPTS);

    // Don't let a repeat overwrite a newer request, from us or from the thermostat.
    const uint8_t replaced = target.settings_replaced_since_(request_number, groups);
    command.drop(replaced);
    if (replaced == groups)
      break;  // Nothing left to repeat
  }

  if (!acknowledged)
    target.sys_state_.settings_unacknowledged(settings_groups(command.to_packet()));
  target.settings_command_finished_(acknowledged);
}

Heatpump::Heatpump(ITPByteProvider *byte_provider, ITPSystemState *sys_state)
    : ITPPacketReader(byte_provider, "Heatpump"), byte_provider_{*byte_provider}, sys_state_{*sys_state} {}

void Heatpump::loop() {
  // If we're disconnected try to connect
  // If we're connected, periodically ask for updates
  if (!connected_ && !hp_task_.is_running()) {
    hp_task_ = do_connect();
  } else if (connected_ && !hp_task_.is_running() && itp_millis() - update_completed_millis_ > update_interval_ms_) {
    ITP_LOGD(HEATPUMP_TAG, "Starting new update_task");
    hp_task_ = do_update_queries();
  }

  if (current_request_ctx_) {
    // If there's a request in-flight, but it's been too long, timeout
    if (itp_millis() - packet_sent_millis_ > 1000) {
      ITP_LOGW(HEATPUMP_TAG,
               "Timed out waiting for %x packet! Please check connection to heat pump as this often "
               "indicates a communication issue.",
               current_request_ctx_->request.get_packet_type());
      const RawPacket &request = current_request_ctx_->request.raw_packet();
      // If a response was dropped it may have been this request's own, so don't wait for another
      if (request.get_packet_type() == static_cast<uint8_t>(PacketType::SET_REQUEST) && !dropped_set_response_)
        unanswered_set_ = UnansweredSet{request.get_command(), packet_sent_millis_};
      current_request_ctx_->handle.resume();
      current_request_ctx_ = nullptr;

      // A unit that has stopped answering altogether (restarted, unplugged) needs the connect handshake again
      // before it will answer anything, so go back to connecting.
      if (connected_ && ++consecutive_timeouts_ >= MAX_CONSECUTIVE_TIMEOUTS) {
        ITP_LOGW(HEATPUMP_TAG, "No response to %u requests in a row, reconnecting to heat pump.",
                 (unsigned) consecutive_timeouts_);
        connected_ = false;
        consecutive_timeouts_ = 0;
        sys_state_.set_connected(false);
      }
    }

    // Otherwise, try to read a response packet
    else if (std::optional<RawPacket> pkt = check_for_packet()) {
      if (pkt->is_response_to(current_request_ctx_->request.raw_packet()) && !may_answer_unanswered_set_(*pkt)) {
        // If we get the response, read it into the context and resume the awaiter
        consecutive_timeouts_ = 0;
        current_request_ctx_->raw_response = pkt;
        current_request_ctx_->handle.resume();
        current_request_ctx_ = nullptr;
      } else {
        // Anything else is the late response to a request that already timed out. Taking it as this request's
        // response would leave every following request one response behind, so drop it and keep waiting.
        ITP_LOGW(HEATPUMP_TAG, "Discarding unexpected %x packet while waiting for response to %x packet.",
                 pkt->get_packet_type(), current_request_ctx_->request.get_packet_type());
        if (pkt->get_packet_type() == static_cast<uint8_t>(PacketType::SET_RESPONSE)) {
          unanswered_set_.reset();
          dropped_set_response_ = true;
        }
      }
    }
    // If we don't get one and haven't timed out, we'll keep waiting...
  } else if (!request_queue_.empty()) {
    // Otherwise if there's a request in the queue, pop and send.
    current_request_ctx_ = std::move(request_queue_.front());
    request_queue_.pop();  // Pop empty pointer (we're holding it in current_request_ctx_ now)

    // The heat pump only speaks when spoken to, so anything already waiting was meant for an earlier request.
    size_t discarded = 0;
    while (unanswered_set_) {
      const std::optional<RawPacket> stale = check_for_packet();
      if (!stale)
        break;
      discarded += stale->get_length();
      // The missing set response has arrived after all, so the next one is this request's own
      if (stale->get_packet_type() == static_cast<uint8_t>(PacketType::SET_RESPONSE))
        unanswered_set_.reset();
    }
    discarded += discard_pending_bytes();
    if (discarded > 0) {
      ITP_LOGW(HEATPUMP_TAG, "Discarded %u stale byte(s) from heat pump before sending request.", (unsigned) discarded);
    }

    dropped_set_response_ = false;
    write_raw_packet_(current_request_ctx_->request.raw_packet());
    packet_sent_millis_ = itp_millis();
  }
}

// A set response can be the late answer to another set request that timed out. Taking it for the answer to a command
// that got lost would stop that one from being repeated. Taking a real answer for a late one only repeats it once more.
bool Heatpump::may_answer_unanswered_set_(const RawPacket &response) const {
  return response.get_packet_type() == static_cast<uint8_t>(PacketType::SET_RESPONSE) && unanswered_set_ &&
         current_request_ctx_->repeated_if_unanswered &&
         current_request_ctx_->request.raw_packet().get_command() != unanswered_set_->command &&
         itp_millis() - unanswered_set_->sent_millis < LATE_SET_RESPONSE_MS;
}

void Heatpump::enqueue_request(std::unique_ptr<RequestContext> req) {
  const RawPacket &raw = req->request.raw_packet();
  if (raw.get_packet_type() == static_cast<uint8_t>(PacketType::SET_REQUEST) &&
      raw.get_command() == static_cast<uint8_t>(SetCommand::SETTINGS)) {
    note_settings_request_(SettingsSetRequestPacket(RawPacket(raw)));
  }
  request_queue_.push(std::move(req));
}

void Heatpump::note_settings_request_(const SettingsSetRequestPacket &packet) {
  settings_requests_++;
  const uint8_t groups = settings_groups(packet);
  for (uint8_t i = 0; i < SETTINGS_GROUP_COUNT; i++) {
    if (groups & (1 << i))
      last_settings_request_[i] = settings_requests_;
  }
}

uint8_t Heatpump::settings_replaced_since_(uint32_t request_number, uint8_t groups) const {
  uint8_t replaced = 0;
  for (uint8_t i = 0; i < SETTINGS_GROUP_COUNT; i++) {
    if ((groups & (1 << i)) && last_settings_request_[i] != request_number)
      replaced |= 1 << i;
  }
  return replaced;
}

void Heatpump::settings_command_finished_(bool acknowledged) {
  if (acknowledged) {
    settings_acknowledged_ = true;
    settings_acknowledged_millis_ = itp_millis();
  }
  // With more commands waiting, the last one to finish starts the check.
  if (--settings_commands_pending_ == 0)
    check_settings_outcome_();
}

void Heatpump::check_settings_outcome_() {
  if (sys_state_.is_settings_check_planned())
    return;  // The last command changed nothing in what's expected

  // An acknowledged command can still be refused (e.g. a locked setting), but may also take a moment to show up.
  const uint32_t since_acknowledged = itp_millis() - settings_acknowledged_millis_;
  const bool settling = settings_acknowledged_ && since_acknowledged < SETTINGS_SETTLE_MS;
  sys_state_.check_expected_settings(settling ? SETTINGS_SETTLE_MS - since_acknowledged : 0);
}

Task Heatpump::do_connect() {
  // Send connect packet
  std::unique_ptr<RequestContext> connect_req = std::make_unique<RequestContext>(ConnectRequestPacket::instance());
  std::optional<ConnectResponsePacket> connect_res =
      co_await RequestAwaiter<ConnectResponsePacket, Heatpump>(std::move(connect_req), *this);

  if (connect_res) {
    connected_ = true;  // Connected!
    sys_state_.set_connected(true);

    // Once we're connected, try once to discover
    std::unique_ptr<RequestContext> disc_req = std::make_unique<RequestContext>(CapabilitiesRequestPacket::instance());
    std::optional<CapabilitiesResponsePacket> disc_res =
        co_await RequestAwaiter<CapabilitiesResponsePacket, Heatpump>(std::move(disc_req), *this);

    if (disc_res) {
      ITP_LOGV(HEATPUMP_TAG, "Received %s", disc_res->to_string().c_str());
      sys_state_.cache_heatpump_packet(*disc_res);
    } else {
      ITP_LOGI(HEATPUMP_TAG, "Capability packets not supported.");
    }
  }
}

// TODO: Lots of repetitive code here, it would be nice to use a sub-function, but co_await is making that tricky...

Task Heatpump::do_update_queries() {
  // If we don't get a RunState response 5 times in a row, presume the equipment doesn't support it.
  if (runstate_misses_ < 5) {
    // Check cache first
    std::optional<RunStateGetResponsePacket> runstate_res =
        sys_state_.check_heatpump_cache<RunStateGetResponsePacket>();
    // If not in cache, try requesting from heatpump
    if (!runstate_res) {
      // Runstate
      std::unique_ptr<RequestContext> runstate_req =
          std::make_unique<RequestContext>(GetRequestPacket::get_runstate_instance());
      runstate_res = co_await RequestAwaiter<RunStateGetResponsePacket, Heatpump>(std::move(runstate_req), *this);

      // If we received it, cache it (cache will notify subscribed receivers)
      if (runstate_res) {
        ITP_LOGV(HEATPUMP_TAG, "Received %s", runstate_res->to_string().c_str());
        runstate_misses_ = 0;  // Reset in case we do miss one or two spurriously
        sys_state_.cache_heatpump_packet(runstate_res.value());
      } else {
        runstate_misses_++;
        if (runstate_misses_ < 5) {
          ITP_LOGW(HEATPUMP_TAG, "RunState Packet not received! (Attempt %i of 5)", runstate_misses_);
        } else {
          ITP_LOGI(HEATPUMP_TAG, "RunState Packet not received in (5) attempts; probably not supported by heat pump.");
        }
      }
    } else {
      ITP_LOGV(HEATPUMP_TAG, "Cache hit %s", runstate_res->to_string().c_str());
    }
  }

  // Settings & Status processed together for mode logic to work
  std::optional<SettingsGetResponsePacket> settings_res = sys_state_.check_heatpump_cache<SettingsGetResponsePacket>();
  if (!settings_res) {
    std::unique_ptr<RequestContext> settings_req =
        std::make_unique<RequestContext>(GetRequestPacket::get_settings_instance());
    settings_res = co_await RequestAwaiter<SettingsGetResponsePacket, Heatpump>(std::move(settings_req), *this);

    if (settings_res) {
      ITP_LOGV(HEATPUMP_TAG, "Received %s", settings_res->to_string().c_str());
      sys_state_.cache_heatpump_packet(settings_res.value());
    } else {
      ITP_LOGW(HEATPUMP_TAG, "Settings Packet not received!");
    }
  } else {
    ITP_LOGV(HEATPUMP_TAG, "Cache hit %s", settings_res->to_string().c_str());
  }

  std::optional<StatusGetResponsePacket> status_res = sys_state_.check_heatpump_cache<StatusGetResponsePacket>();
  if (!status_res) {
    std::unique_ptr<RequestContext> status_req =
        std::make_unique<RequestContext>(GetRequestPacket::get_status_instance());
    status_res = co_await RequestAwaiter<StatusGetResponsePacket, Heatpump>(std::move(status_req), *this);
    if (status_res) {
      ITP_LOGV(HEATPUMP_TAG, "Received %s", status_res->to_string().c_str());
      sys_state_.cache_heatpump_packet(status_res.value());
    } else {
      ITP_LOGW(HEATPUMP_TAG, "Status Packet not received!");
    }
  } else {
    ITP_LOGV(HEATPUMP_TAG, "Cache hit %s", status_res->to_string().c_str());
  }

  // Current temp
  std::optional<CurrentTempGetResponsePacket> temp_res =
      sys_state_.check_heatpump_cache<CurrentTempGetResponsePacket>();
  if (!temp_res) {
    std::unique_ptr<RequestContext> temp_req =
        std::make_unique<RequestContext>(GetRequestPacket::get_current_temp_instance());
    temp_res = co_await RequestAwaiter<CurrentTempGetResponsePacket, Heatpump>(std::move(temp_req), *this);

    if (temp_res) {
      ITP_LOGV(HEATPUMP_TAG, "Received %s", temp_res->to_string().c_str());
      sys_state_.cache_heatpump_packet(temp_res.value());
    } else {
      ITP_LOGW(HEATPUMP_TAG, "Current Temperature Packet not received!");
    }
  } else {
    ITP_LOGV(HEATPUMP_TAG, "Cache hit %s", temp_res->to_string().c_str());
  }

  // Error Info
  std::optional<ErrorStateGetResponsePacket> error_res = sys_state_.check_heatpump_cache<ErrorStateGetResponsePacket>();
  if (!error_res) {
    std::unique_ptr<RequestContext> error_req =
        std::make_unique<RequestContext>(GetRequestPacket::get_error_info_instance());
    error_res = co_await RequestAwaiter<ErrorStateGetResponsePacket, Heatpump>(std::move(error_req), *this);

    if (error_res) {
      ITP_LOGV(HEATPUMP_TAG, "Received %s", error_res->to_string().c_str());
      sys_state_.cache_heatpump_packet(error_res.value());
    } else {
      ITP_LOGW(HEATPUMP_TAG, "Error Info Packet not received!");
    }
  } else {
    ITP_LOGV(HEATPUMP_TAG, "Cache hit %s", error_res->to_string().c_str());
  }

  // Zones (may not work on all units)
  if (zones_enabled_) {
    std::optional<ZoneGetResponsePacket> zone_res = sys_state_.check_heatpump_cache<ZoneGetResponsePacket>();
    if (!zone_res) {
      std::unique_ptr<RequestContext> zone_req =
          std::make_unique<RequestContext>(GetRequestPacket::get_zone_instance());
      zone_res = co_await RequestAwaiter<ZoneGetResponsePacket, Heatpump>(std::move(zone_req), *this);

      if (zone_res) {
        ITP_LOGV(HEATPUMP_TAG, "Received %s", zone_res->to_string().c_str());
        sys_state_.cache_heatpump_packet(zone_res.value());
      } else {
        ITP_LOGI(HEATPUMP_TAG, "Zone info packet not received (may not be supported).");
      }
    } else {
      ITP_LOGV(HEATPUMP_TAG, "Cache hit %s", zone_res->to_string().c_str());
    }
  }

  update_completed_millis_ = itp_millis();
}

void Heatpump::write_raw_packet_(const RawPacket &packet_to_send) const {
  byte_provider_.write_array(packet_to_send.get_bytes(), packet_to_send.get_length());
}

bool Heatpump::check_command_queue_() {
  // Clear finished tasks
  std::erase_if(command_tasks_, [](const Task &t) { return !t.is_running(); });
  return command_tasks_.size() < MAX_INFLIGHT_COMMANDS;
}

bool Heatpump::send_command(ClimateCommand cmd) {
  if (check_command_queue_()) {
    command_tasks_.push_back(ClimateCommand::send(cmd, *this));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    // It won't be sent, but it still replaces older commands, and receivers may already show it.
    const SettingsSetRequestPacket packet = cmd.to_packet();
    note_settings_request_(packet);
    sys_state_.expect_settings(packet);
    sys_state_.settings_unacknowledged(settings_groups(packet));
    if (settings_commands_pending_ == 0)
      check_settings_outcome_();
    return false;
  }
}

bool Heatpump::reset_filter() {
  if (check_command_queue_()) {
    SetRunStatePacket set_packet = SetRunStatePacket();
    set_packet.set_filter_reset(true);
    command_tasks_.push_back(enqueue_packet<SetResponsePacket>(set_packet));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

bool Heatpump::set_remote_temperature(float degC) {
  if (check_command_queue_()) {
    RemoteTemperatureSetRequestPacket set_packet = RemoteTemperatureSetRequestPacket();
    set_packet.set_remote_temperature(degC);
    command_tasks_.push_back(enqueue_packet<SetResponsePacket>(set_packet));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

bool Heatpump::use_internal_temperature() {
  if (check_command_queue_()) {
    RemoteTemperatureSetRequestPacket set_packet = RemoteTemperatureSetRequestPacket();
    set_packet.set_use_internal_temperature(true);
    command_tasks_.push_back(enqueue_packet<SetResponsePacket>(set_packet));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

bool Heatpump::set_zone_active(uint8_t zone, bool active) {
  if (check_command_queue_()) {
    ZoneSetRequestPacket set_packet = ZoneSetRequestPacket();
    set_packet.set_zone_active(zone, active);
    command_tasks_.push_back(enqueue_packet<SetResponsePacket>(set_packet));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

}  // namespace itp_packet