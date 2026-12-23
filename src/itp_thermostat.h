#pragma once

#include "itp_requests.h"
#include "itp_heatpump.h"
#include "itp_mhk.h"
#include "itp_shim.h"
#include <coroutine>
#include <functional>
#include <queue>
#include <variant>
#include <expected>

namespace itp_packet {

static constexpr char THERMOSTAT_TAG[] = "mitsubishi_itp.thermostat";

class Thermostat : public ITPPacketReader {
 public:
  Thermostat(ITPByteProvider *byte_provider, Heatpump *connected_heatpump, ITPSystemState *sys_state);
  void loop();

  void intercept_remote_temperatures(bool do_intercept) { intercept_remote_temp_ = do_intercept; };
  void mhk_fahrenheit_correction(bool do_mhk_f_correction) { mhk_fahrenheit_correction_ = do_mhk_f_correction; };
  bool mhk_fahrenheit_correction_is_on() const { return mhk_fahrenheit_correction_; }
  void enchanced_mhk(bool enable_enhanced_mhk) { enhanced_mhk_ = enable_enhanced_mhk; };
  void set_timestruct_source(std::function<tm()> source_function) { get_timestruct_ = source_function; };

  void set_cooldry_setpoint(float degC) { cooldry_setpoint_ = degC; }
  float get_cooldry_setpoint() const { return cooldry_setpoint_; }
  void set_heat_setpoint(float degC) { heat_setpoint_ = degC; }
  float get_heat_setpoint() const { return heat_setpoint_; }
  void set_auto_mode(uint8_t mode_byte) { auto_mode_ = mode_byte; }
  uint8_t get_auto_mode() const { return auto_mode_; }

 protected:
  struct NoOpResponseModifier {
    template<class T> void operator()(T &) const {}
  };

  template<class RequestType, class ResponseType, class ResponseModifier = NoOpResponseModifier>
  Task send_to_heatpump(RawPacket &raw_request_packet, ResponseModifier response_modifier = ResponseModifier{}) {
    RequestType typed_request(std::move(raw_request_packet));
    sys_state_.cache_thermostat_packet(typed_request);
    if constexpr (std::is_same_v<RequestType, SettingsSetRequestPacket>) {
      sys_state_.thermostat_changes_settings(settings_groups(typed_request), SETTINGS_SETTLE_MS);
    }
    ITP_LOGD(THERMOSTAT_TAG, "Receiving from thermostat %s", typed_request.to_string().c_str());
    std::unique_ptr<RequestContext> req = std::make_unique<RequestContext>(typed_request);

    std::optional<ResponseType> response_pkt =
        co_await RequestAwaiter<ResponseType, Heatpump>(std::move(req), connected_heatpump_);

    if (response_pkt) {
      sys_state_.cache_heatpump_packet(
          *response_pkt);  // Send to SystemState to be cached/forwarded (if it's of the appropriate type)

      response_modifier(*response_pkt);  // Default does nothing, but can modify response

      // If temperature correction is on, adjust temperatures
      if (mhk_fahrenheit_correction_) {
        response_pkt = ResponseType(adjust_mhk_temperature(response_pkt->raw_packet()));
      }

      ITP_LOGD(THERMOSTAT_TAG, "Sending to thermostat %s", response_pkt.value().to_string().c_str());
      write_raw_packet_(response_pkt.value().raw_packet());  // Send to thermostat ASAP

    } else {
      ITP_LOGW(THERMOSTAT_TAG, "No response to thermostat packet");
    }
  }

 private:
  Heatpump &connected_heatpump_;  // Heat pump responsible for handling incoming packets
  ITPSystemState &sys_state_;
  Task in_flight_request_;  // Packet currently out for processing by MITP/Heatpump

  Task handle_thermostat_request(RawPacket &raw_request_packet);

  Task send_immediately(Packet packet);

  RawPacket adjust_mhk_temperature(RawPacket &raw_pkt);

  void write_raw_packet_(const RawPacket &packet_to_send) const;

  RawPacket keep_adapter_setpoint(RawPacket &raw_pkt);

  void handle_state_upload(RawPacket &raw_pkt);
  ThermostatStateDownloadResponsePacket get_state_download_response();

  bool intercept_remote_temp_ = false;
  bool mhk_fahrenheit_correction_ = false;
  bool enhanced_mhk_ = false;
  // Empty until the application has a valid time (see set_timestruct_source). An MHK2 adopts any time it is sent,
  // so without a source the state download normally carries no time and the MHK keeps its own clock.
  std::function<tm()> get_timestruct_;
  // An MHK2 shows WAIT, with no controls, while the state downloads carry no time. With no time source it is
  // sent a clock started from the first time it reports after connecting, so its clock carries on from where it
  // was. The clock starts from a placeholder instead if the MHK reports none, or reports nothing in time.
  static constexpr uint32_t FALLBACK_CLOCK_TIMEOUT_MS = 30000;  // An MHK2 reports within 15 s of its Hello
  bool fallback_clock_set_ = false;
  tm fallback_clock_{};                         // The fallback clock as of...
  uint32_t fallback_clock_millis_ = 0;          // ...this itp_millis()
  bool fallback_clock_awaited_ = false;         // A state download has gone out with no time...
  uint32_t fallback_clock_awaited_millis_ = 0;  // ...first at this itp_millis()
  void start_fallback_clock_(const tm &from);
  tm fallback_clock_now_();

  float cooldry_setpoint_ = NAN;
  float heat_setpoint_ = NAN;
  uint8_t auto_mode_ = 0x00;

  // Setpoints the MHK last uploaded, i.e. what it will keep sending until it adopts a state download
  MHKState mhk_state_;
};

}  // namespace itp_packet
