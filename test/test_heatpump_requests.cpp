// Host tests for how Heatpump pairs responses with requests, run against a simulated unit.
// Build and run with test/run.sh.
#include <cstdint>
#include <deque>
#include <vector>

#include <gtest/gtest.h>

#include "host.h"
#include "itp_shim.h"
#include "itp_packets.h"
#include "itp_heatpump.h"

using namespace itp_packet;
using itp_test::now_ms;

namespace {

// Payload byte the simulated unit stamps on every response, so each one is distinct (the system state only
// forwards a packet to receivers when it differs from the last one of its type) and can be told apart in a test.
const uint8_t PL_MARKER = 15;

RawPacket response_for(uint8_t request_type, uint8_t command, uint8_t marker) {
  RawPacket response(static_cast<PacketType>(request_type + 0x20), 16);
  response.set_payload_byte(0, command);
  response.set_payload_byte(PL_MARKER, marker);
  return response;
}

// A heat pump on the other end of the UART: answers every request after response_delay_ms.
struct SimulatedUnit : ITPByteProvider {
  struct Pending {
    uint32_t due_ms;
    RawPacket response;
  };

  std::deque<uint8_t> rx;        // Bytes that have arrived and are waiting to be read
  std::vector<Pending> pending;  // Responses still "in transit"
  uint32_t response_delay_ms = 20;
  int late_request = -1;       // Number of the one request to answer after the library's 1000 ms timeout
  bool silent = false;         // Unplugged or powered off: requests go unanswered
  bool needs_connect = false;  // Restarted: answers nothing until it has had a connect request
  int requests = 0;
  int connect_requests = 0;
  bool ignore_zone_requests = false;  // Like equipment without zones: that one request never gets an answer
  int ignored = 0;
  uint8_t next_marker = 1;

  size_t available() override { return rx.size(); }
  bool read_byte(uint8_t *data) override { return read_array(data, 1); }
  bool read_array(uint8_t *data, size_t len) override {
    if (rx.size() < len)
      return false;
    for (size_t i = 0; i < len; i++) {
      data[i] = rx.front();
      rx.pop_front();
    }
    return true;
  }
  void write_array(const uint8_t *data, size_t len) override {
    requests++;
    const bool is_connect = data[PACKET_HEADER_INDEX_PACKET_TYPE] == static_cast<uint8_t>(PacketType::CONNECT_REQUEST);
    if (is_connect)
      connect_requests++;
    if (silent)
      return;
    if (is_connect)
      needs_connect = false;
    else if (needs_connect)
      return;
    if (ignore_zone_requests &&
        data[PACKET_HEADER_INDEX_PACKET_TYPE] == static_cast<uint8_t>(PacketType::GET_REQUEST) &&
        data[PACKET_HEADER_SIZE] == static_cast<uint8_t>(GetCommand::ZONE_STATE)) {
      ignored++;
      return;
    }
    const uint32_t delay = requests == late_request ? 1200 : response_delay_ms;
    if (next_marker == 0xEE)  // Reserved for the stale packet in IgnoresStaleResponseWhileIdle
      next_marker++;
    pending.push_back(
        {now_ms + delay, response_for(data[PACKET_HEADER_INDEX_PACKET_TYPE], data[PACKET_HEADER_SIZE], next_marker++)});
  }

  void push(const RawPacket &packet) {
    rx.insert(rx.end(), packet.get_bytes(), packet.get_bytes() + packet.get_length());
  }
  // Moves responses that are due onto the wire
  void tick() {
    for (auto it = pending.begin(); it != pending.end();) {
      if (it->due_ms <= now_ms) {
        push(it->response);
        it = pending.erase(it);
      } else {
        ++it;
      }
    }
  }
};

// Counts the update packets that make it through to the application
struct CountingReceiver : ITPPacketReceiver {
  int received = 0;
  bool saw_stale_run_state = false;

  void receive_packet(const CurrentTempGetResponsePacket &) override { received++; }
  void receive_packet(const ErrorStateGetResponsePacket &) override { received++; }
  void receive_packet(const SettingsGetResponsePacket &) override { received++; }
  void receive_packet(const StatusGetResponsePacket &) override { received++; }
  void receive_packet(const RunStateGetResponsePacket &packet) override {
    received++;
    // raw_packet() is not const, so look at a copy
    RunStateGetResponsePacket copy = packet;
    if (copy.raw_packet().get_payload_byte(PL_MARKER) == 0xEE)
      saw_stale_run_state = true;
  }
};

void run(SimulatedUnit &unit, Heatpump &heatpump, uint32_t duration_ms) {
  for (uint32_t end_ms = now_ms + duration_ms; now_ms < end_ms; now_ms += 10) {
    unit.tick();
    heatpump.loop();
  }
}

TEST(RawPacket, IsResponseTo) {
  RawPacket get_settings(PacketType::GET_REQUEST, 16);
  get_settings.set_payload_byte(0, static_cast<uint8_t>(GetCommand::SETTINGS));
  RawPacket set_settings(PacketType::SET_REQUEST, 16);
  set_settings.set_payload_byte(0, static_cast<uint8_t>(SetCommand::SETTINGS));
  RawPacket connect(PacketType::CONNECT_REQUEST, 2);
  RawPacket unknown(static_cast<PacketType>(0x33), 16);

  const uint8_t settings = static_cast<uint8_t>(GetCommand::SETTINGS);
  const uint8_t status = static_cast<uint8_t>(GetCommand::STATUS);
  const uint8_t get_request = static_cast<uint8_t>(PacketType::GET_REQUEST);
  const uint8_t set_request = static_cast<uint8_t>(PacketType::SET_REQUEST);
  const uint8_t connect_request = static_cast<uint8_t>(PacketType::CONNECT_REQUEST);

  EXPECT_TRUE(response_for(get_request, settings, 0).is_response_to(get_settings)) << "get response, same command";
  EXPECT_FALSE(response_for(get_request, status, 0).is_response_to(get_settings)) << "get response, other command";
  EXPECT_FALSE(response_for(set_request, 0, 0).is_response_to(get_settings)) << "set response to a get request";
  EXPECT_TRUE(response_for(set_request, 0, 0).is_response_to(set_settings)) << "set response to a set request";
  EXPECT_FALSE(response_for(get_request, settings, 0).is_response_to(set_settings)) << "get response to a set request";
  EXPECT_TRUE(response_for(connect_request, 0, 0).is_response_to(connect)) << "connect response to a connect request";
  EXPECT_FALSE(response_for(get_request, settings, 0).is_response_to(connect)) << "get response to a connect request";
  EXPECT_TRUE(response_for(get_request, settings, 0).is_response_to(unknown)) << "anything to an unknown request type";
}

// A simulated unit, the system state with a receiver counting what gets through, and the Heatpump under test.
class HeatpumpRequests : public itp_test::ClockTest {
 protected:
  void SetUp() override {
    ClockTest::SetUp();
    state.register_receiver(&receiver);
  }
  void run_for(uint32_t duration_ms) { run(unit, heatpump, duration_ms); }

  SimulatedUnit unit;
  ITPSystemState state;
  CountingReceiver receiver;
  Heatpump heatpump{&unit, &state};
};

// One response that arrives after its request timed out must cost that one request, not every request after it.
TEST_F(HeatpumpRequests, LateResponseCostsOnlyItsOwnRequest) {
  run_for(20000);  // Connect and settle into regular updates
  ASSERT_GT(receiver.received, 0) << "no updates before the late response";

  unit.late_request = unit.requests + 1;
  const int requests_before = unit.requests;
  const int received_before = receiver.received;
  run_for(60000);

  const int requests = unit.requests - requests_before;
  const int lost = requests - (receiver.received - received_before);
  EXPECT_GE(requests, 20) << "requests stopped being sent";
  // The late one itself, plus at most one still in flight when the run ends
  EXPECT_LE(lost, 2) << "of " << requests << " requests after the late response";
}

// A packet that turns up while nothing is being requested must not be taken as the answer to the next request,
// even when it is of the right type.
TEST_F(HeatpumpRequests, IgnoresStaleResponseWhileIdle) {
  run_for(20000);
  // Wait for the gap between updates
  while (!unit.pending.empty() || !unit.rx.empty())
    run_for(10);
  run_for(500);

  // Run state is the first request of each update
  unit.push(
      response_for(static_cast<uint8_t>(PacketType::GET_REQUEST), static_cast<uint8_t>(GetCommand::RUN_STATE), 0xEE));
  const int received_before = receiver.received;
  run_for(20000);

  EXPECT_GT(receiver.received, received_before) << "updates stopped after the stale packet";
  EXPECT_FALSE(receiver.saw_stale_run_state) << "the stale packet was used";
}

// A unit that stops answering must be noticed, reported as disconnected, and sent the connect handshake again.
TEST_F(HeatpumpRequests, ReconnectsAfterSilence) {
  run_for(20000);
  ASSERT_TRUE(state.is_connected());
  EXPECT_EQ(unit.connect_requests, 1);

  // The unit loses power: nothing is answered
  unit.silent = true;
  const uint32_t silent_from = now_ms;
  while (state.is_connected() && now_ms - silent_from < 300000)
    run_for(10);
  EXPECT_FALSE(state.is_connected()) << "a silent unit was not reported as disconnected";
  EXPECT_GE(now_ms - silent_from, MAX_CONSECUTIVE_TIMEOUTS * 1000u)
      << "disconnected before MAX_CONSECUTIVE_TIMEOUTS requests had timed out";

  run_for(30000);
  EXPECT_GT(unit.connect_requests, 2) << "connect requests were not retried while it was silent";
  EXPECT_FALSE(state.is_connected());

  // Power returns: like a real unit after a restart, it answers nothing until it gets a connect request
  unit.silent = false;
  unit.needs_connect = true;
  const int received_before = receiver.received;
  run_for(30000);
  EXPECT_TRUE(state.is_connected()) << "did not reconnect once the unit answered again";
  EXPECT_GT(receiver.received, received_before) << "updates did not resume after reconnecting";
}

// A unit that never answers one kind of request (zones, on most equipment) must not be taken for a dead one.
TEST_F(HeatpumpRequests, UnansweredRequestTypeStaysConnected) {
  heatpump.enable_zones(true);
  unit.ignore_zone_requests = true;

  run_for(600000);
  EXPECT_GT(unit.ignored, MAX_CONSECUTIVE_TIMEOUTS) << "zone requests should have gone unanswered";
  EXPECT_TRUE(state.is_connected());
  EXPECT_EQ(unit.connect_requests, 1) << "it tried to reconnect";
}

// A unit that keeps its settings, and can lose or refuse the commands that change them
struct UnitWithSettings : ITPByteProvider {
  std::deque<uint8_t> rx;
  std::vector<RawPacket> settings_sets;  // Settings commands sent to it, including lost ones
  uint8_t fan = 2;
  uint8_t vane = 0;
  int lose = 0;         // Settings commands still to lose
  bool refuse = false;  // Acknowledge settings commands without acting on them
  uint32_t takes_ms = 0;  // From acknowledging a new fan speed to reporting it
  uint32_t fan_from = 0;
  uint8_t next_fan = 0;
  int late_remote = 0;  // Remote temperatures still to answer after the library's 1000 ms timeout
  int lose_remote = 0;  // Remote temperatures still to lose
  std::vector<std::pair<uint32_t, RawPacket>> late;

  size_t available() override {
    for (auto it = late.begin(); it != late.end();) {
      if (it->first <= itp_millis()) {
        rx.insert(rx.end(), it->second.get_bytes(), it->second.get_bytes() + it->second.get_length());
        it = late.erase(it);
      } else {
        ++it;
      }
    }
    return rx.size();
  }
  bool read_byte(uint8_t *data) override { return read_array(data, 1); }
  bool read_array(uint8_t *data, size_t len) override {
    if (rx.size() < len)
      return false;
    std::copy_n(rx.begin(), len, data);
    rx.erase(rx.begin(), rx.begin() + len);
    return true;
  }
  void write_array(const uint8_t *data, size_t len) override {
    const uint8_t type = data[PACKET_HEADER_INDEX_PACKET_TYPE];
    const uint8_t command = data[PACKET_HEADER_SIZE];
    if (fan_from && itp_millis() >= fan_from) {
      fan = next_fan;
      fan_from = 0;
    }
    if (type == static_cast<uint8_t>(PacketType::SET_REQUEST) &&
        command == static_cast<uint8_t>(SetCommand::SETTINGS)) {
      settings_sets.emplace_back(data, len);
      if (lose > 0) {
        lose--;
        return;
      }
      if (!refuse && (data[PACKET_HEADER_SIZE + 1] & 0x08)) {
        next_fan = data[PACKET_HEADER_SIZE + 6];
        fan_from = itp_millis() + takes_ms;
        if (!takes_ms) {
          fan = next_fan;
          fan_from = 0;
        }
      }
      if (!refuse && (data[PACKET_HEADER_SIZE + 1] & 0x10))
        vane = data[PACKET_HEADER_SIZE + 7];
    }
    RawPacket response(static_cast<PacketType>(type + 0x20), 16);
    response.set_payload_byte(0, command);
    if (type == static_cast<uint8_t>(PacketType::GET_REQUEST) && command == static_cast<uint8_t>(GetCommand::SETTINGS))
      response.set_payload_byte(6, fan);
    if (type == static_cast<uint8_t>(PacketType::SET_REQUEST)) {
      response.set_payload_byte(0, 0);  // A set response holds a result code there, not the command
      if (command == static_cast<uint8_t>(SetCommand::REMOTE_TEMPERATURE)) {
        if (lose_remote > 0) {
          lose_remote--;
          return;
        }
        if (late_remote > 0) {
          late_remote--;
          late.emplace_back(itp_millis() + 1200, response);
          return;
        }
      }
    }
    rx.insert(rx.end(), response.get_bytes(), response.get_bytes() + response.get_length());
  }
};

// Passes a request on to the heat pump the way Thermostat does
Task forward(Heatpump &heatpump, ITPSystemState &state, SettingsSetRequestPacket packet) {
  state.thermostat_changes_settings(settings_groups(packet), SETTINGS_SETTLE_MS);
  auto request = std::make_unique<RequestContext>(packet);
  co_await RequestAwaiter<SetResponsePacket, Heatpump>(std::move(request), heatpump);
}

struct FanReceiver : ITPPacketReceiver {
  std::vector<uint8_t> fans;
  void receive_packet(const SettingsGetResponsePacket &packet) override { fans.push_back(packet.get_fan()); }
};

class SettingsCommand : public itp_test::ClockTest {
 protected:
  void SetUp() override {
    ClockTest::SetUp();
    state.register_receiver(&receiver);
    run(10000);
    ASSERT_EQ(receiver.fans, std::vector<uint8_t>{2});
    receiver.fans.clear();
  }
  void run(uint32_t duration_ms) {
    for (uint32_t end_ms = now_ms + duration_ms; now_ms < end_ms; now_ms += 10)
      heatpump.loop();
  }
  void send_fan(SettingsSetRequestPacket::FanByte fan) {
    ASSERT_TRUE(heatpump.send_command(ClimateCommand().fan_speed(fan)));
  }

  UnitWithSettings unit;
  ITPSystemState state;
  FanReceiver receiver;
  Heatpump heatpump{&unit, &state};
};

TEST_F(SettingsCommand, IsRepeatedWhenItGetsNoResponse) {
  unit.lose = 2;
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 3u);
  EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_3);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{SettingsSetRequestPacket::FAN_3});
}

TEST_F(SettingsCommand, IsRepeatedWhenOnlyALateAnswerToAnotherRequestArrives) {
  unit.late_remote = 1;
  unit.lose = 1;
  ASSERT_TRUE(heatpump.set_remote_temperature(21.0f));
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 2u);
  EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_3);
}

TEST_F(SettingsCommand, IsRepeatedOnceMoreWhenAnotherRequestBeforeItWasLost) {
  unit.lose_remote = 1;
  ASSERT_TRUE(heatpump.set_remote_temperature(21.0f));
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 2u) << "the first answer could have been the lost request's";
  EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_3);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{SettingsSetRequestPacket::FAN_3});
}

TEST_F(SettingsCommand, IsNotRepeatedLongAfterAnotherRequestWasLost) {
  unit.lose_remote = 1;
  ASSERT_TRUE(heatpump.set_remote_temperature(21.0f));
  run(LATE_SET_RESPONSE_MS + 100);
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 1u);
}

TEST_F(SettingsCommand, IsNotRepeatedAfterALateAnswerCameInBetween) {
  unit.late_remote = 1;
  ASSERT_TRUE(heatpump.set_remote_temperature(21.0f));
  run(2000);  // The answer arrives with no request waiting for one
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 1u);
  EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_3);
}

TEST_F(SettingsCommand, FromTheThermostatTakesTheFirstAnswer) {
  unit.lose_remote = 1;
  ASSERT_TRUE(heatpump.set_remote_temperature(21.0f));
  SettingsSetRequestPacket packet;
  packet.set_fan(SettingsSetRequestPacket::FAN_3);
  Task relayed = forward(heatpump, state, packet);
  run(1100);
  EXPECT_FALSE(relayed.is_running());
  EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_3);
}

TEST_F(SettingsCommand, ReceiversAreToldTheSettingsWhenItIsLostForGood) {
  unit.lose = 100;
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(30000);
  EXPECT_EQ(unit.settings_sets.size(), MAX_SETTINGS_ATTEMPTS);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{2});  // Once, not on every update
}

TEST_F(SettingsCommand, ReceiversAreToldTheSettingsWhenItIsRefused) {
  unit.refuse = true;
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(SETTINGS_SETTLE_MS - 1000);
  EXPECT_TRUE(receiver.fans.empty());  // The unit may still be about to act on it
  run(20000);
  EXPECT_EQ(unit.settings_sets.size(), 1u);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{2});
}

TEST_F(SettingsCommand, ReceiversAreNotToldAgainWhenTheReportShowsIt) {
  send_fan(SettingsSetRequestPacket::FAN_1);  // What it's already on, so the report doesn't change
  run(30000);
  EXPECT_TRUE(receiver.fans.empty());
}

TEST_F(SettingsCommand, IsNotRepeatedOverANewerOne) {
  unit.lose = 1;
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(100);
  send_fan(SettingsSetRequestPacket::FAN_2);
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 2u);
  EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_2);
}

TEST_F(SettingsCommand, IsNotRepeatedOverANewerOneFromTheThermostat) {
  unit.lose = 1;
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(100);
  Task task = forward(heatpump, state, SettingsSetRequestPacket().set_fan(SettingsSetRequestPacket::FAN_2));
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 2u);
  EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_2);
}

TEST_F(SettingsCommand, ReceiversAreToldWhenTheThermostatRestatesTheOldSettings) {
  for (const int lost : {1, 0}) {  // Before our command got through, and after
    receiver.fans.clear();
    unit.lose = lost;
    send_fan(SettingsSetRequestPacket::FAN_3);
    run(50);
    Task task = forward(heatpump, state, SettingsSetRequestPacket().set_fan(SettingsSetRequestPacket::FAN_1));
    run(30000);
    EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_1);
    EXPECT_EQ(receiver.fans, std::vector<uint8_t>{2});
  }
}

TEST_F(SettingsCommand, AnEmptyOneIsNotRepeated) {
  unit.lose = 100;
  ASSERT_TRUE(heatpump.send_command(ClimateCommand()));
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 1u);
}

TEST_F(SettingsCommand, KeepsRepeatingWhatANewerOneDoesNotChange) {
  unit.lose = 1;
  ASSERT_TRUE(heatpump.send_command(
      ClimateCommand().fan_speed(SettingsSetRequestPacket::FAN_3).vane(SettingsSetRequestPacket::VANE_1)));
  run(100);
  ASSERT_TRUE(heatpump.send_command(ClimateCommand().vane(SettingsSetRequestPacket::VANE_4)));
  run(10000);
  EXPECT_EQ(unit.settings_sets.size(), 3u);
  EXPECT_EQ(unit.fan, SettingsSetRequestPacket::FAN_3);
  EXPECT_EQ(unit.vane, SettingsSetRequestPacket::VANE_4);
}

TEST_F(SettingsCommand, ALostOneDoesNotCutShortTheWaitForAnAcknowledgedOne) {
  unit.refuse = true;
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(100);
  unit.lose = 100;
  ASSERT_TRUE(heatpump.send_command(ClimateCommand().vane(SettingsSetRequestPacket::VANE_4)));
  run(SETTINGS_SETTLE_MS - 1000);
  EXPECT_TRUE(receiver.fans.empty());
  run(20000);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{2});
}

TEST_F(SettingsCommand, RepeatingARefusedOneDoesNotPutOffTheReport) {
  unit.refuse = true;
  for (int i = 0; i < 3; i++) {
    send_fan(SettingsSetRequestPacket::FAN_3);
    run(SETTINGS_SETTLE_MS - 2000);
  }
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{2});
}

TEST_F(SettingsCommand, RepeatingAnotherOneDoesNotPutOffTheReport) {
  unit.refuse = true;
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(500);
  unit.refuse = false;
  for (int i = 0; i < 4; i++) {
    ASSERT_TRUE(heatpump.send_command(ClimateCommand().vane(SettingsSetRequestPacket::VANE_AUTO)));
    run(SETTINGS_SETTLE_MS - 2000);
  }
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{2});
}

TEST_F(SettingsCommand, ADifferentOneGetsItsOwnTimeToShowUp) {
  unit.refuse = true;
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(SETTINGS_SETTLE_MS - 2000);
  send_fan(SettingsSetRequestPacket::FAN_2);
  run(SETTINGS_SETTLE_MS - 1000);
  EXPECT_TRUE(receiver.fans.empty());
  run(10000);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{2});
}

// The check planned after a command that was never acknowledged has no wait. The next one must get its own.
TEST_F(SettingsCommand, RepeatingALostOneGetsItsOwnTimeToShowUp) {
  unit.lose = MAX_SETTINGS_ATTEMPTS;
  unit.takes_ms = SETTINGS_SETTLE_MS - 2000;
  run(3000);  // Between two updates, so the next report comes after the repeat
  send_fan(SettingsSetRequestPacket::FAN_3);
  while (unit.settings_sets.size() < MAX_SETTINGS_ATTEMPTS)
    run(10);
  run(1100);  // The last attempt times out
  EXPECT_TRUE(receiver.fans.empty()) << "a report came in before the repeat, so this tests nothing";
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(20000);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{SettingsSetRequestPacket::FAN_3});
}

// An acknowledged command of another kind has already started a wait. That one isn't for the lost command.
TEST_F(SettingsCommand, RepeatingALostOneGetsItsOwnTimeToShowUpAfterAnotherCommand) {
  unit.takes_ms = SETTINGS_SETTLE_MS - 2000;
  run(1000);
  ASSERT_TRUE(heatpump.send_command(ClimateCommand().vane(SettingsSetRequestPacket::VANE_AUTO)));
  run(3000);
  unit.lose = MAX_SETTINGS_ATTEMPTS;
  const size_t before = unit.settings_sets.size();
  send_fan(SettingsSetRequestPacket::FAN_3);
  while (unit.settings_sets.size() < before + MAX_SETTINGS_ATTEMPTS)
    run(10);
  run(1100);  // The last attempt times out
  EXPECT_TRUE(receiver.fans.empty()) << "a report came in before the repeat, so this tests nothing";
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(25000);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{SettingsSetRequestPacket::FAN_3});
}

TEST_F(SettingsCommand, RepeatingOneTheQueueHadNoRoomForGetsItsOwnTimeToShowUp) {
  unit.takes_ms = SETTINGS_SETTLE_MS - 2000;
  for (size_t i = 0; i < MAX_INFLIGHT_COMMANDS; i++)
    ASSERT_TRUE(heatpump.set_remote_temperature(20.0f));
  EXPECT_FALSE(heatpump.send_command(ClimateCommand().fan_speed(SettingsSetRequestPacket::FAN_3)));
  run(500);
  EXPECT_TRUE(receiver.fans.empty()) << "a report came in before the repeat, so this tests nothing";
  send_fan(SettingsSetRequestPacket::FAN_3);
  run(25000);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{SettingsSetRequestPacket::FAN_3});
}

TEST_F(SettingsCommand, ReceiversAreToldTheSettingsWhenTheQueueIsFull) {
  for (size_t i = 0; i < MAX_INFLIGHT_COMMANDS; i++)
    ASSERT_TRUE(heatpump.set_remote_temperature(20.0f));
  EXPECT_FALSE(heatpump.send_command(ClimateCommand().fan_speed(SettingsSetRequestPacket::FAN_3)));
  run(20000);
  EXPECT_EQ(receiver.fans, std::vector<uint8_t>{2});
}

}  // namespace
