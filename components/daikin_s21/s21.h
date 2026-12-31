#pragma once

#include <bitset>
#include <ranges>
#include <span>
#include <string_view>
#include <vector>
#include "esphome/components/climate/climate.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "daikin_s21_queries.h"
#include "daikin_s21_types.h"

namespace esphome::daikin_s21 {

class DaikinS21 final : public PollingComponent, public uart::UARTDevice {
 public:
  DaikinS21();

  void setup();
  void loop();
  void update() { this->trigger_cycle(); };
  void dump_config();
  void set_angle_scale(const uint8_t scale) { this->angle_scale = scale; }
  void set_debug_comms(const bool set) { this->debug_comms = set; }
  void set_debug_protocol(const bool set) { this->debug_protocol = set; }

  // external command action
  void set_climate_settings(DaikinClimateSettings climate);
  void set_swing_mode(climate::ClimateSwingMode swing);
  void set_humidity_mode(DaikinHumidityMode humidity);
  void set_mode(DaikinMode mode, bool enable);
  void set_brightness_mode(DaikinLEDBrightnessMode brightness);
  void set_demand_control(uint8_t percent);
  void set_vertical_swing_mode(DaikinVerticalSwingMode swing);

  void request_readout(const ReadoutRequest request) { this->readout_requests.set(request); }
  void set_vertical_angle_setpoints(const climate::ClimateAction action, const VerticalAngleSetpoints &&setpoints) { this->angle_setpoints.get(action) = setpoints; }
  void add_debug_query(std::string_view query_str);

  // callbacks called when a query cycle is complete
  CallbackManager<void(void)> update_callbacks{};

  // value accessors
  bool is_ready() const { return this->ready.all(); }
  auto get_climate() const { return this->climate.value(); }
  auto get_climate_mode() const { return this->climate.value().mode; }
  auto get_climate_action() const { return this->action; }
  auto get_swing_mode() const { return this->swing_humidity.value().swing; }
  auto get_humidity_mode() const { return this->swing_humidity.value().humidity; }
  auto get_demand_control() const { return this->demand_econo.value().demand; }
  auto get_temp_setpoint() const { return this->climate.value().setpoint; }
  auto get_temp_inside() const { return this->temp_inside; }
  auto get_temp_target() const { return this->temp_target; }
  auto get_temp_outside() const { return this->temp_outside; }
  auto get_temp_coil() const { return this->temp_coil; }
  auto get_temp_discharge() const { return static_cast<float>(this->temp_discharge_raw) * 0.5F; }  // FX00, 0.5C/bit
  auto get_temp_outdoor_exchanger() const { return (static_cast<float>(this->temp_outdoor_exchanger_raw) - 0x40) * 0.5F; }  // FX10
  auto get_eev_opening() const { return this->eev_opening; }  // FX70, pulses
  auto get_fan_rpm_setpoint() const { return this->fan_rpm_setpoint; }
  auto get_fan_rpm() const { return this->fan_rpm; }
  auto get_swing_vertical_angle_setpoint() const { return static_cast<float>(this->vertical_angle_setpoint) / this->angle_scale; }
  auto get_swing_vertical_angle() const { return static_cast<float>(this->vertical_angle) / this->angle_scale; }
  auto get_ir_counter() const { return this->ir_counter; }
  auto get_energy_consumption_total() const { return this->energy_.total.value(); }
  auto get_energy_consumption_cooling() const { return this->energy_.cooling.value(); }
  auto get_energy_consumption_heating() const { return this->energy_.heating.value(); }
  auto get_vertical_swing_mode() const { return this->louvres.mode; }
  auto get_outdoor_capacity() const { return this->outdoor_capacity; }
  auto get_unit_power_watts() const { return this->unit_power * 10; }
  auto get_compressor_frequency() const { return this->compressor_hz; }
  auto get_humidity() const { return this->humidity; }
  auto get_demand_pull() const { return this->demand_pull; }
  auto get_unit_state() const { return this->unit_state; }
  auto get_system_state() const { return this->system_state; }
  auto get_software_version() const { return this->software_version.data(); }
  auto get_software_revision() const { return this->software_revision.data(); }
  auto get_model_name() const { return this->model_name.data(); }
  bool get_active() const { return this->active; }
  bool get_serial_error() const { return this->serial_error; }
  bool get_mode(DaikinMode mode) const;
  DaikinLEDBrightnessMode get_brightness_mode() const;

  std::span<const uint8_t> get_query_result(std::string_view query_str);
  auto get_cycle_interval_ms() const { return std::max(this->cycle_time_ms, this->is_free_run() ? 0 : this->get_update_interval()); }
  auto get_angle_scale() const { return this->angle_scale; }

  // query handlers
  void handle_state_basic(std::span<const uint8_t> payload);
  void handle_state_error_status(std::span<const uint8_t> payload);
  void handle_state_swing_humidity_modes(std::span<const uint8_t> payload);
  void handle_state_special_modes(std::span<const uint8_t> payload);
  void handle_state_demand_and_econo(std::span<const uint8_t> payload);
  void handle_state_inside_outside_temperature(std::span<const uint8_t> payload);
  void handle_state_model_code_v2(std::span<const uint8_t> payload);
  void handle_state_ir_counter(std::span<const uint8_t> payload);
  void handle_state_energy_consumption_total(std::span<const uint8_t> payload);
  void handle_state_energy_consumption_climate_modes(std::span<const uint8_t> payload);
  void save_energy_state_();  // persist the energy accumulators (coalesced to flash)
  void handle_state_vertical_swing_mode(std::span<const uint8_t> payload);
  void handle_state_outdoor_capacity(std::span<const uint8_t> payload);
  void handle_state_model_name(std::span<const uint8_t> payload);
  void handle_state_unit_power(std::span<const uint8_t> payload);
  void handle_state_software_revision(std::span<const uint8_t> payload);
  void handle_state_model_v3(std::span<const uint8_t> payload);
  void handle_env_power_on_off(std::span<const uint8_t> payload);
  void handle_env_indoor_unit_mode(std::span<const uint8_t> payload);
  void handle_env_temperature_setpoint(std::span<const uint8_t> payload);
  void handle_env_swing_mode(std::span<const uint8_t> payload);
  void handle_env_fan_mode(std::span<const uint8_t> payload);
  void handle_env_inside_temperature(std::span<const uint8_t> payload);
  void handle_env_liquid_temperature(std::span<const uint8_t> payload);
  void handle_env_fan_speed_setpoint(std::span<const uint8_t> payload);
  void handle_env_fan_speed(std::span<const uint8_t> payload);
  void handle_env_vertical_swing_angle_setpoint(std::span<const uint8_t> payload);
  void handle_env_vertical_swing_angle(std::span<const uint8_t> payload);
  void handle_env_target_temperature(std::span<const uint8_t> payload);
  void handle_env_outside_temperature(std::span<const uint8_t> payload);
  void handle_env_discharge_temperature(std::span<const uint8_t> payload);
  void handle_env_outdoor_exchanger_temperature(std::span<const uint8_t> payload);
  void handle_env_eev_opening(std::span<const uint8_t> payload);
  void handle_env_indoor_frequency_command_signal(std::span<const uint8_t> payload);
  void handle_env_compressor_frequency(std::span<const uint8_t> payload);
  void handle_env_indoor_humidity(std::span<const uint8_t> payload);
  void handle_env_compressor_on_off(std::span<const uint8_t> payload);
  void handle_env_unit_state(std::span<const uint8_t> payload);
  void handle_env_system_state(std::span<const uint8_t> payload);
  void handle_misc_model_v0(std::span<const uint8_t> payload);
  void handle_misc_software_version(std::span<const uint8_t> payload);

 protected:
  void dump_state();

  // serial state
  enum class SerialResult : uint8_t {
    Ack,
    Nak,
    Timeout,
    Error,
  };
  void send_frame(std::string_view cmd, std::span<const uint8_t> payload = {});
  void serial_timeout_handler();
  void handle_serial_result(SerialResult result);

  // communication state
  void handle_serial_idle();
  void louvre_runtime();
  void louvre_terminate();
  void louvre_start_pause_seek();
  /** @brief Is this unit known to have no vane setpoint command? */
  bool is_known_unit_without_vane_setpoints() const;
  bool is_free_run() const { return this->get_update_interval() == SCHEDULER_DONT_RUN; }
  void trigger_cycle();
  void start_cycle();
  void reset_queries();
  DaikinQueryState& get_query(const DaikinQueryParams &query);
  void enable_query(const DaikinQueryParams &query);
  void ready_state_machine();
  void check_ready_protocol_detection();
  void check_ready_optional_features();
  void check_ready_sensor_readout();
  void check_ready_model_detection();
  void check_ready_active_source();
  void check_ready_powerful_source();
  void send_command(std::string_view command, std::span<const uint8_t> payload);

  // serial
  FixedVector<uint8_t> response{};
  enum class CommState : uint8_t {
    CommandAck,
    QueryAck,
    QueryStx,
    QueryEtx,
    DelayAck,
    DelayIdle,
  };
  CommState comm_state{CommState::DelayIdle};

  // communications
  enum ReadyCommand : uint8_t {
    ReadyProtocolDetection,
    ReadyOptionalFeatures,
    ReadySensorReadout,
    ReadyModelDetection,
    ReadyActiveSource,
    ReadyPowerfulSource,
    ReadyCount, // just for bitset sizing
  };
  std::bitset<ReadyCount> ready{};
  ReadoutRequests readout_requests{1<<ReadoutBasic};
  std::string_view current_command{};
  std::vector<DaikinQueryState> queries{}; // pool of possible queries, can't be touched during a query cycle
  decltype(queries)::iterator active_query{queries.begin()};  // current active query, valid for lifetime of query cycle
  bool seek_poll_in_flight{};  // the query in flight is a fast angle poll of an emulated setpoint seek, it does not advance the cycle
  size_t cycle_query_index{};  // index of the next cycle query while a fast angle poll is in flight
  uint32_t cycle_time_start_ms{};
  uint32_t cycle_time_ms{};
  bool cycle_triggered{};
  bool cycle_active{};

  // combined states
  LouvreState louvres{};
  bool pause_seek_slot{};  /**< Alternates the fast angle sampling while an emulated setpoint seek runs. */

  // settings
  CommandState<DaikinClimateSettings> climate{};
  CommandState<DaikinSwingHumiditySettings> swing_humidity{};
  CommandState<DaikinSpecialModes> special_modes{};
  CommandState<DaikinDemandEcono> demand_econo{};
  CommandState<DaikinVerticalSwingMode> vertical_swing{};

  // current values
  uint16_t unit_power{};  // W/10
  DaikinC10 temp_inside{};
  DaikinC10 temp_target{};
  DaikinC10 temp_outside{};
  DaikinC10 temp_coil{};
  uint8_t temp_discharge_raw{};          // FX00, 0.5C per bit
  uint8_t temp_outdoor_exchanger_raw{};  // FX10, (raw - 0x40) / 2 C
  uint16_t eev_opening{};                // FX70, pulses
  uint16_t fan_rpm_setpoint{};  // not supported
  uint16_t fan_rpm{};
  uint16_t compressor_hz{};
  int16_t vertical_angle_setpoint{};  /**< Vertical louvre angle setpoint, scaled by angle_scale. */
  int16_t vertical_angle{};           /**< Vertical louvre angle, scaled by angle_scale. */
  uint16_t ir_counter{};
  // energy accumulators, persisted as one blob so totals survive reboots and power loss
  struct EnergyCounters {
    TotalIncreasing<uint16_t> total;    // kWh*10
    TotalIncreasing<uint32_t> cooling;  // kWh*10
    TotalIncreasing<uint32_t> heating;  // kWh*10
  } energy_{};
  static_assert(std::is_trivially_copyable_v<EnergyCounters>, "persisted verbatim to flash");
  ESPPreferenceObject energy_pref_{};
  uint8_t humidity{50};
  uint8_t demand_pull{};
  climate::ClimateAction action_reported{}; // raw readout, last action if idle
  climate::ClimateAction action{}; // corrected at end of cycle
  DaikinUnitState unit_state{};
  DaikinSystemState system_state{};
  bool active{};      // actively using the compressor
  bool serial_error{};

  // protocol support and other static values
  ProtocolVersion protocol_version{ProtocolUndetected};
  DaikinModel modelV0{ModelUnknown};
  DaikinModel modelV2{ModelUnknown};
  DaikinModel modelV3{ModelUnknown};
  std::array<char, 8+1> software_version{"unknown"};
  std::array<char, 8+1> software_revision{"unknown"};
  std::array<char, 22+1> model_name{"unknown"};
  uint8_t outdoor_capacity{};

  // config
  uint8_t angle_scale{1};
  bool debug_comms{};
  bool debug_protocol{};
  struct VerticalModeAngleSetpoints {
    VerticalAngleSetpoints cool{};
    VerticalAngleSetpoints fan_only{};
    VerticalAngleSetpoints heat{};

    VerticalAngleSetpoints& get(climate::ClimateAction action);
  } angle_setpoints{};

  struct {
    // for alternate readout
    bool fan_mode_query{};
    bool inside_temperature_query{};
    bool outside_temperature_query{};
    bool humidity_query{};
    bool unit_system_state_queries{};
    ActiveSource active_source{ActiveSourceUnknown};
    PowerfulSource powerful_source{PowerfulSourceUnknown};
    // supported
    bool fan{};
    bool swing{};
    bool horiz_swing{};
    char model_info{'?'};
    bool dry{};
    bool demand{};
    bool powerful{};
    bool econo{};
    bool streamer{};
    uint8_t s_humd{}; // bitfield of supported humidity modes, see protocol docs
    // unsupported
    bool ac_led{};
    bool laundry{};
    bool elec{};
    bool temp_range{};
    bool motion_detect{};
    bool ac_japan{};
  } support;
};

} // namespace esphome::daikin_s21
