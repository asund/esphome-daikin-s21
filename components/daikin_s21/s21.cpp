#include <cinttypes>
#include <numeric>
#include <ranges>
#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "daikin_s21_queries.h"
#include "daikin_s21_types.h"
#include "s21.h"
#include "utils.h"

using namespace esphome;

namespace esphome::daikin_s21 {

static const char * const TAG = "daikin_s21";

constexpr uint32_t TIMER_ID_SERIAL_EVENT = 0;

constexpr uint32_t ack_delay_period_ms{45};      // official remote delay time before ACKing a response
constexpr uint32_t next_tx_delay_period_ms{35};  // official remote delay time between commands
constexpr uint32_t error_delay_period_ms{3000};  // cooldown time when something goes wrong
constexpr uint32_t rx_timout_period_ms{250};     // waiting for a response from the unit

/**
 * Function template for looking up an index enum value from an encoding.
 *
 * Encoding is checked and the first index is returned if out of range.
 *
 * @tparam T enum type
 * @tparam &encoding_table encoding table
 * @param encoding encoding to look up
 * @return associated index enum value
 */
template <typename T, const auto &encoding_table>
constexpr T encoding_to_enum(const uint8_t encoding) {
  const auto iter = std::ranges::find(encoding_table, encoding);
  if (iter != std::ranges::end(encoding_table)) {
    return static_cast<T>(std::ranges::distance(std::begin(encoding_table), iter));
  }
  return static_cast<T>(0);
}

/**
 * Function template for looking up an encoding from an index enum value for enums outside of our control.
 *
 * Index is checked and the first value is returned if out of range.
 *
 * @tparam T enum type
 * @tparam &encoding_table encoding table
 * @param index index to look up
 * @return associated encoding
 */
template <typename T, const auto &encoding_table>
constexpr uint8_t enum_to_encoding(const T index) {
  if (index < encoding_table.size()) {
    return encoding_table[index];
  }
  return encoding_table[0];
}

constexpr uint8_t climate_mode_to_s21(const climate::ClimateMode mode) {
  switch (mode) {
      break;
    case climate::CLIMATE_MODE_HEAT:
      return '4';
    case climate::CLIMATE_MODE_COOL:
      return '3';
    case climate::CLIMATE_MODE_FAN_ONLY:
      return '6';
    case climate::CLIMATE_MODE_DRY:
      return '2';
    case climate::CLIMATE_MODE_OFF:
    case climate::CLIMATE_MODE_HEAT_COOL:
    case climate::CLIMATE_MODE_AUTO:
    default:
      return '1';
  }
}

constexpr climate::ClimateMode s21_to_climate_mode(const uint8_t mode) {
  switch (mode) {
    case '2': // dry
      return climate::CLIMATE_MODE_DRY;
    case '3': // cool
      return climate::CLIMATE_MODE_COOL;
    case '4': // heat
      return climate::CLIMATE_MODE_HEAT;
    case '6': // fan_only
      return climate::CLIMATE_MODE_FAN_ONLY;
    case '0': // heat_cool cooling
    case '1': // heat_cool setting
    case '7': // heat_cool heating
    default:
      return climate::CLIMATE_MODE_HEAT_COOL;
  }
}

constexpr DaikinFanMode s21_to_fan_mode(const uint8_t mode) {
  const auto iter = std::ranges::find(supported_daikin_fan_modes, mode, [](const auto &elem){ return std::get<uint8_t>(elem); });
  if (iter != std::ranges::end(supported_daikin_fan_modes)) {
    return static_cast<DaikinFanMode>(std::ranges::distance(std::begin(supported_daikin_fan_modes), iter));
  }
  return DaikinFanAuto;
}

constexpr uint8_t fan_mode_to_s21(const DaikinFanMode mode) {
  return std::get<uint8_t>(supported_daikin_fan_modes[mode]);
}

constexpr climate::ClimateAction s21_to_climate_action(const uint8_t action) {
  switch (action) {
    case '2': // dry
      return climate::CLIMATE_ACTION_DRYING;
    case '0': // heat_cool cooling
    case '3': // cool
      return climate::CLIMATE_ACTION_COOLING;
    case '4': // heat
    case '7': // heat_cool heating
      return climate::CLIMATE_ACTION_HEATING;
    case '6': // fan_only
      return climate::CLIMATE_ACTION_FAN;
    case '1': // heat_cool
    default:
      return climate::CLIMATE_ACTION_IDLE;
  }
}

constexpr bool is_vertical_setpoint_action(const climate::ClimateAction action) {
  return (action == climate::CLIMATE_ACTION_COOLING) || (action == climate::CLIMATE_ACTION_HEATING) || (action == climate::CLIMATE_ACTION_FAN) || (action == climate::CLIMATE_ACTION_DRYING);
}

static constexpr std::array<uint8_t, climate::CLIMATE_SWING_HORIZONTAL + 1> climate_swing_encodings = {{
  '0',  // CLIMATE_SWING_OFF
  '7',  // CLIMATE_SWING_BOTH
  '1',  // CLIMATE_SWING_VERTICAL
  '2',  // CLIMATE_SWING_HORIZONTAL
}};
constexpr auto s21_to_climate_swing_mode = encoding_to_enum<climate::ClimateSwingMode, climate_swing_encodings>;
constexpr auto climate_swing_mode_to_s21 = enum_to_encoding<climate::ClimateSwingMode, climate_swing_encodings>;

constexpr bool is_horizontal_active(const climate::ClimateSwingMode mode) {
  return (mode == climate::CLIMATE_SWING_HORIZONTAL) || (mode == climate::CLIMATE_SWING_BOTH);
}

constexpr bool is_vertical_active(const climate::ClimateSwingMode mode) {
  return (mode == climate::CLIMATE_SWING_VERTICAL) || (mode == climate::CLIMATE_SWING_BOTH);
}

static constexpr std::array<uint8_t, DaikinHumidityModeCount> humid_heat_encodings = {{
  '0',  // off
  0x38, // humid heat low
  0x39, // humid heat standard
  0x3A, // humid heat high
  0xFF, // continuous
}};
constexpr auto s21_to_humid_heat_mode = encoding_to_enum<DaikinHumidityMode, humid_heat_encodings>;

static constexpr std::array<uint8_t, DaikinHumidityModeCount> dry_cool_encodings = {{
  '0',  // off
  0x3A, // dry cool low
  0x3B, // dry cool standard
  0x3C, // dry cool high
  0xFF, // continuous
}};
constexpr auto s21_to_dry_cool_mode = encoding_to_enum<DaikinHumidityMode, dry_cool_encodings>;

static constexpr std::array<uint8_t, DaikinVerticalSwingModeCount> vertical_swing_mode_encodings = {{
  '0',
  '1',
  '2',
  '3',
  '4',
  '5',
  '?',
}};
constexpr auto s21_to_vertical_swing_mode = encoding_to_enum<DaikinVerticalSwingMode, vertical_swing_mode_encodings>;

/**
 * Indoor units that acknowledge the vertical setpoint command (DR) without acting on it: they have no
 * vane presets to write, so their fixed positions can only be reached by swinging the louvre and stopping
 * it at the configured angle. Keyed on the model code read from FC (modelV2) and the protocol version, the
 * only identifiers every unit reports -- FU05 (model name) reads empty on these units.
 *
 * Add entries as units are reported. Replace this list with a protocol capability flag if one is ever
 * identified for vane preset support.
 */
struct VaneSetpointUnsupportedUnit {
  DaikinModel model;        /**< Model code reported for FC. */
  ProtocolVersion protocol; /**< Protocol version the unit reports. */
};
static constexpr std::array vane_setpoint_unsupported_units{
  VaneSetpointUnsupportedUnit{0x1AAE, Protocol340},  // FTXM35B2V1B
  VaneSetpointUnsupportedUnit{0x1348, Protocol340},  // FTXM12WVJU9
};

constexpr bool is_vertical_setpoint(const DaikinVerticalSwingMode mode) {
  return (mode >= DaikinVerticalSwingTop) && (mode <= DaikinVerticalSwingBottom);
}

static constexpr std::array<const char *, ActiveSourceCount> active_source_strings = {{
  "unknown",
  "Rg",
  "RzB2",
  "assumed on",
}};

static constexpr std::array<const char *, PowerfulSourceCount> powerful_source_strings = {{
  "unknown",
  "F6",
  "RzB2",
  "disabled",
}};

/**
 * Apply the characteristics of a new vertical swing mode to a climate swing mode
 */
constexpr void apply_vertical_swing_mode(const DaikinVerticalSwingMode vertical_swing, climate::ClimateSwingMode &swing) {
  if (vertical_swing == DaikinVerticalSwingOn) {
    if (swing == climate::CLIMATE_SWING_OFF) {
      swing = climate::CLIMATE_SWING_VERTICAL;
    } else if (swing == climate::CLIMATE_SWING_HORIZONTAL) {
      swing = climate::CLIMATE_SWING_BOTH;
    }
  } else {
    if (swing == climate::CLIMATE_SWING_VERTICAL) {
      swing = climate::CLIMATE_SWING_OFF;
    } else if (swing == climate::CLIMATE_SWING_BOTH) {
      swing = climate::CLIMATE_SWING_HORIZONTAL;
    }
  }
}

/**
 * Apply the characteristics of a new climate swing mode to a vertical swing mode
 */
constexpr void apply_swing_mode(const climate::ClimateSwingMode swing, DaikinVerticalSwingMode &vertical_swing) {
  if (is_vertical_active(swing)) {
    vertical_swing = DaikinVerticalSwingOn;
  } else if (vertical_swing == DaikinVerticalSwingOn) { // don't overwrite discrete steps
    vertical_swing = DaikinVerticalSwingOff;
  }
}

/**
 * Convert reversed ASCII number to an integer
 *
 * @param bytes ASCII bytes of format <ones><tens><hundreds>[<neg/pos>,<thousands>]
 * @param base base used for conversion
 * @return unsigned integer representation of string, two's complement representation for signed values
 */
auto bytes_to_num(std::span<const uint8_t> bytes, const int base = 10) {
  static_assert(sizeof(unsigned long) >= sizeof(uint32_t));
  std::array<char, 8+1> buffer{};
  std::ranges::reverse_copy(bytes, buffer.begin());
  return std::strtoul(buffer.data(), nullptr, base);  // strtoul rules are better for us than std::from_chars -- leading 0, leading +, etc.
}

constexpr uint8_t STX{2};
constexpr uint8_t ETX{3};
constexpr uint8_t ACK{6};
constexpr uint8_t NAK{21};

constexpr bool is_control_character(const uint8_t ch) {
  return (ch == STX) || (ch == ETX) || (ch == ACK) || (ch == NAK);
}

constexpr auto supported_queries{std::to_array<DaikinQueryParams>({
  {"F1", ReadoutBasic, Protocol0, false, 4, &DaikinS21::handle_state_basic},
  {"F2", ReadoutBasic, Protocol0, true, 4}, // optional features
  // QueryStateOnOffTimer{"F3", 4, nullptr}, // unused, use home assistant for scheduling
  {"F4", ReadoutErrorStatus, Protocol0, false, 4, &DaikinS21::handle_state_error_status},
  {"F5", ReadoutSwingHumidty, Protocol0, false, 4, &DaikinS21::handle_state_swing_humidity_modes},
  {"F6", (1<<ReadoutPowerful)|(1<<ReadoutSpecialModes), Protocol2, false, 4, &DaikinS21::handle_state_special_modes},
  {"F7", ReadoutDemandAndEcono, Protocol2, false, 4, &DaikinS21::handle_state_demand_and_econo},
  {"F8", ReadoutInit, Protocol0, true, 4},  // old protocol version
  {"F9", 0U, Protocol0, false, 4, &DaikinS21::handle_state_inside_outside_temperature},
  // {"FA", 0U, Protocol2, false, 4}, // unknown
  // {"FB", 0U, Protocol2, false, 4}, // timer lamp
  {"FC", ReadoutBasic, Protocol2, true, 4, &DaikinS21::handle_state_model_code_v2},
  {"FG", ReadoutIRCounter, Protocol2, false, 4, &DaikinS21::handle_state_ir_counter},
  {"FK", ReadoutBasic, Protocol2, true, 4}, // v2 optional features
  // {"FL", 0U, Protocol2, false, 4}, // unknown
  {"FM", ReadoutEnergyConsumptionTotal, Protocol2, false, 4, &DaikinS21::handle_state_energy_consumption_total},
  // {"FN", 0U, Protocol2, false, 4}, // unknown, ITELC = daikin intelligent touch controller?
  // {"FP", 0U, Protocol2, false, 4}, // unknown
  // {"FQ", 0U, Protocol2, false, 4}, // unknown
  {"FR", ReadoutVerticalSwingMode, Protocol2, false, 4, &DaikinS21::handle_state_vertical_swing_mode},
  // {"FS", 0U, Protocol2, false, 4}, // wifi mode
  {"FT", ReadoutOutdoorCapacity, Protocol2, true, 4, &DaikinS21::handle_state_outdoor_capacity},
  {"FU00", ReadoutBasic, Protocol3, true, 32},  // v3 optional features
  // {"FU02", 0U, Protocol3, true, 32}, // allowed temperature ranges
  {"FU04", ReadoutEnergyConsumptionClimateModes, Protocol320, false, 32, &DaikinS21::handle_state_energy_consumption_climate_modes},
  {"FU05", ReadoutBasic, Protocol340, true, 32, &DaikinS21::handle_state_model_name},
  // {"FU15", 0U, Protocol340, true, 32}, // production information
  // {"FU25", 0U, Protocol340, true, 32}, // production order
  // {"FU35", 0U, Protocol340, true, 32}, // indoor production information
  // {"FU45", 0U, Protocol340, true, 32}, // outdoor production information
  // {"FV", 0U, Protocol3, false, 0}, // unknown
  {"FX00", ReadoutDischargeTemperature, Protocol3, false, 2, &DaikinS21::handle_env_discharge_temperature},
  {"FX10", ReadoutOutdoorExchangerTemperature, Protocol3, false, 2, &DaikinS21::handle_env_outdoor_exchanger_temperature},
  // {"FX20", 0U, Protocol3, false, 4}, // unknown
  // {"FX30", 0U, Protocol3, false, 2}, // unknown
  // {"FX40", 0U, Protocol3, false, 2}, // unknown
  // {"FX50", 0U, Protocol3, false, 2}, // unknown
  {"FX60", ReadoutUnitPower, Protocol320, false, 4, &DaikinS21::handle_state_unit_power},
  {"FX70", ReadoutEevOpening, Protocol3, false, 4, &DaikinS21::handle_env_eev_opening},
  // {"FX80", 0U, Protocol3, false, 4}, // unknown
  // {"FX90", 0U, Protocol3, false, 4}, // unknown
  // {"FXA0", 0U, Protocol3, false, 4}, // unknown
  // {"FXB0", 0U, Protocol3, false, 2}, // unknown
  // {"FXC0", 0U, Protocol3, false, 2}, // unknown
  // {"FXD0", 0U, Protocol340, false, 8}, // unknown
  // {"FXE0", 0U, Protocol340, false, 8}, // unknown
  // {"FXF0", 0U, Protocol340, false, 8}, // unknown
  // {"FX01", 0U, Protocol340, false, 8}, // unknown
  // {"FX11", 0U, Protocol340, false, 8}, // unknown
  // {"FX21", 0U, Protocol340, false, 2}, // unknown
  // {"FX31", 0U, Protocol340, false, 8}, // unknown
  // {"FX41", 0U, Protocol340, false, 8}, // unknown
  // {"FX51", 0U, Protocol340, false, 4}, // unknown
  // {"FX61", 0U, Protocol340, false, 2}, // unknown
  // {"FX71", 0U, Protocol340, false, 2}, // unknown
  // {"FX81", 0U, Protocol340, false, 2}, // unknown
  {"FY00", ReadoutInit, Protocol3, true, 4}, // new protocol version
  {"FY10", ReadoutBasic, Protocol3, true, 8, &DaikinS21::handle_state_software_revision},
  {"FY20", ReadoutBasic, Protocol3, true, 4, &DaikinS21::handle_state_model_v3},  // unknown/unconfirmed
  // {"RA", 0U, Protocol0, false, 1, &DaikinS21::handle_env_power_on_off},  // redundant
  // {"RB", 0U, Protocol0, false, 1, &DaikinS21::handle_env_indoor_unit_mode},  // redundant
  // {"RC", 0U, Protocol0, false, 4, &DaikinS21::handle_env_temperature_setpoint}, // redundant
  // {"RD", 0U, Protocol0, false, 3}, // on timer setting, unused
  // {"RE", 0U, Protocol0, false, 3}, // off timer setting, unused
  // {"RF", 0U, Protocol0, false, 2, &DaikinS21::handle_env_swing_mode}, // redundant
  {"RG", ReadoutBasic, Protocol0, false, 1, &DaikinS21::handle_env_fan_mode},
  {"RH", ReadoutBasic, Protocol0, false, 4, &DaikinS21::handle_env_inside_temperature},
  {"RI", ReadoutTemperatureLiquid, Protocol0, false, 4, &DaikinS21::handle_env_liquid_temperature},
  // {"RK", 0U, Protocol0, false, 3, &DaikinS21::handle_env_fan_speed_setpoint},  // not supported, can translate DaikinFanMode to RPM
  {"RL", ReadoutFanSpeed, Protocol0, false, 3, &DaikinS21::handle_env_fan_speed},
  {"RM", 0U, Protocol0, false, 4, &DaikinS21::handle_env_vertical_swing_angle_setpoint},  // enabled for command driven vertical swing setpoint only
  {"RN", ReadoutSwingAngle, Protocol0, false, 4, &DaikinS21::handle_env_vertical_swing_angle},
  // {"RW", 0U, Protocol0, false, 2}; // unknown, "00" for me
  {"RX", ReadoutTemperatureTarget, Protocol0, false, 4, &DaikinS21::handle_env_target_temperature}, // (not user setpoint, see details)
  {"Ra", ReadoutTemperatureOutside, Protocol0, false, 4, &DaikinS21::handle_env_outside_temperature},
  {"Rb", ReadoutDemand, Protocol0, false, 3, &DaikinS21::handle_env_indoor_frequency_command_signal},
  {"Rd", ReadoutCompressorFrequency, Protocol0, false, 3, &DaikinS21::handle_env_compressor_frequency},
  {"Re", ReadoutHumidity, Protocol0, false, 3, &DaikinS21::handle_env_indoor_humidity},
  {"Rg", ReadoutBasic, Protocol0, false, 1, &DaikinS21::handle_env_compressor_on_off},
  {"RzB2", 0U, Protocol0, false, 2, &DaikinS21::handle_env_unit_state},
  {"RzC3", 0U, Protocol0, false, 2, &DaikinS21::handle_env_system_state},
  // {"Rz52", 0U, ProtocolO, true, 2}, // unknown, "40"for me
  // {"Rz72", 0U, ProtocolO, true, 2}, // unknown, "23" for me
  {"M", ReadoutBasic, ProtocolLessThan2, true, 0, &DaikinS21::handle_misc_model_v0}, // some sort of model? always "3E53" for me, regardless of head unit -- outdoor unit?
  {"V", ReadoutBasic, ProtocolLessThan2, true},  // purportedly another version, always "00C0" for me
  {"VS000M", ReadoutBasic, Protocol0, true, 0, &DaikinS21::handle_misc_software_version},
})};

constexpr const DaikinQueryParams& get_query_params(const std::string_view command) {
  return *std::ranges::find(supported_queries, command, [](const auto &arg){ return arg.command; }); // compile time failure if not found
}

// reference names to queries
constexpr auto QueryStateOptionalFeatures = get_query_params("F2");
constexpr auto QueryStateSpecialModes = get_query_params("F6");
constexpr auto QueryStateOldProtocol = get_query_params("F8");
constexpr auto QueryStateInsideOutsideTemperatures = get_query_params("F9");
constexpr auto QueryStateModelCode = get_query_params("FC");
constexpr auto QueryStateV2OptionalFeatures = get_query_params("FK");
constexpr auto QueryStateV3OptionalFeatures = get_query_params("FU00");
constexpr auto QueryStateNewProtocol = get_query_params("FY00");
constexpr auto QueryStateV3Model = get_query_params("FY20");
constexpr auto QueryEnvFanMode = get_query_params("RG");
constexpr auto QueryEnvInsideTemperature = get_query_params("RH");
constexpr auto QueryEnvVerticalSwingAngleSetpoint = get_query_params("RM");
constexpr auto QueryEnvVerticalSwingAngle = get_query_params("RN");
constexpr auto QueryEnvOutsideTemperature = get_query_params("Ra");
constexpr auto QueryEnvIndoorHumidity = get_query_params("Re");
constexpr auto QueryEnvCompressorOnOff = get_query_params("Rg");
constexpr auto QueryEnvUnitState = get_query_params("RzB2");
constexpr auto QueryEnvSystemState = get_query_params("RzC3");
constexpr auto QueryMiscModel = get_query_params("M");
constexpr auto QueryMiscVersion = get_query_params("V");

DaikinS21::DaikinS21() {
  // populate supported queries
  // this is done in the constructor so debug queries are only ever added to this list
  // see https://codeberg.org/RevK/ESP32-Faikout/wiki/S21-Protocol for documentation
  for (const auto &query : supported_queries) {
    this->queries.emplace_back(query);
  }
}

void DaikinS21::setup() {
  // restore persisted energy accumulators (survives reboots and power loss)
  // constant key: assumes one DaikinS21 per node (one ESP32 per indoor unit)
  this->energy_pref_ = global_preferences->make_preference<EnergyCounters>(fnv1_hash("daikin_s21_energy"));
  this->energy_pref_.load(&this->energy_);  // leaves defaults (unseeded) if nothing stored

  // start 1min periodic state dump timer
  this->set_interval(60*1000, [this](){ this->dump_state(); });

  // allocate serial result buffer
  this->response.init(MAX_RESPONSE_SIZE);

  // kick off initial query scan
  this->reset_queries();  // importantly schedules initial queries
  this->defer([this](){ this->trigger_cycle(); });
  this->disable_loop(); // wait for updates
}

/**
 * ESPHome Component loop
 *
 * Deferred work when an update occurs. Use Component::defer if more work items are added.
 *
 * Runs the serial state machine when waiting for bytes to be received and handles the results.
 */
void DaikinS21::loop() {
  // We're trying the receive data from the unit
  bool bytes_rxd{};
  while (this->available()) {
    uint8_t byte;
    this->read_byte(&byte);
    bytes_rxd = true;

    // handle the byte
    switch (this->comm_state) {
      case CommState::QueryAck:
      case CommState::CommandAck:
        switch (byte) {
          case ACK:
            if (this->comm_state == CommState::QueryAck) {
              this->comm_state = CommState::QueryStx; // query results text to follow
            } else {
              this->comm_state = CommState::DelayIdle;
              this->handle_serial_result(SerialResult::Ack);
              return;
            }
            break;

          case NAK:
            this->comm_state = CommState::DelayIdle;
            this->handle_serial_result(SerialResult::Nak);
            return;

          default:
            ESP_LOGW(TAG, "Rx ACK: Unexpected 0x%02" PRIX8, byte);
            this->comm_state = CommState::DelayIdle;
            this->handle_serial_result(SerialResult::Error);
            return;
        }
        break;

      case CommState::QueryStx:
        switch (byte) {
          case STX:
            this->comm_state = CommState::QueryEtx; // query results payload to follow
            break;

          case ACK:
            ESP_LOGV(TAG, "Rx STX: Repeated ACK, ignoring"); // on rare occasions my unit will do this, not harmful
            break;

          default:
            ESP_LOGW(TAG, "Rx STX: Unexpected 0x%02" PRIX8, byte);
            this->comm_state = CommState::DelayIdle;
            this->handle_serial_result(SerialResult::Error);
            return;
        }
        break;

      case CommState::QueryEtx:
        switch (byte) {
          case ETX: // frame received, validate checksum
            {
              const uint8_t checksum = this->response.back();
              this->response.pop_back();
              uint8_t calc_checksum = std::reduce(this->response.begin(), this->response.end(), 0U);
              // protocol avoids special control characters in the message body by applying an offset
              if (is_control_character(calc_checksum)) {
                calc_checksum += 2;
              }
              if (calc_checksum == checksum) {
                this->comm_state = CommState::DelayAck;
                this->handle_serial_result(SerialResult::Ack);
                return;
              } else {
                ESP_LOGW(TAG, "Rx ETX: Checksum mismatch: 0x%02" PRIX8 " != 0x%02" PRIX8 " (calc from %s)",
                    checksum, calc_checksum, hex_repr(this->response).c_str());
                this->comm_state = CommState::DelayIdle;
                this->handle_serial_result(SerialResult::Error);
                return;
              }
            }
            break;

          default:  // not the end, add to buffer
            this->response.push_back(byte);
            if (this->response.size() > MAX_RESPONSE_SIZE) {
              ESP_LOGW(TAG, "Rx ETX: Overflow %s %s + 0x%02" PRIX8,
                  str_repr(this->response).c_str(), hex_repr(this->response).c_str(), byte);
              this->comm_state = CommState::DelayIdle;
              this->handle_serial_result(SerialResult::Error);
              return;
            }
            break;
        }
        break;

      default:  // delay states, shouldn't get here
        return;
    }
  }
  // Reset rx timeout if bytes received
  if (bytes_rxd) {
    this->set_timeout(TIMER_ID_SERIAL_EVENT, rx_timout_period_ms, [this](){ this->serial_timeout_handler(); });
  }
}

void DaikinS21::dump_config() {
  ESP_LOGCONFIG(TAG, "  Comms Debug: %s", ONOFF(this->debug_comms));
  ESP_LOGCONFIG(TAG, "  Protocol Debug: %s", ONOFF(this->debug_protocol));
  LOG_UPDATE_INTERVAL(this);
}

/**
 * Set the climate settings bundle and trigger a write to the unit.
 */
void DaikinS21::set_climate_settings(const DaikinClimateSettings climate) {
  if (this->get_climate() != climate) {
    ESP_LOGD(TAG, "Mode: %s  Setpoint: %.1f  Fan: %s",
      LOG_STR_ARG(climate::climate_mode_to_string(climate.mode)),
      climate.setpoint.f_degc(),
      daikin_fan_mode_to_cstr(climate.fan));
    this->climate.stage(climate);
    this->trigger_cycle();
    // ensure humidity mode is clamped to operation bounds when changing to dry, nop if not
    this->set_humidity_mode(this->get_humidity_mode());
  }
}

void DaikinS21::set_swing_mode(const climate::ClimateSwingMode swing) {
  if (this->get_swing_mode() != swing) {
    // allow user to request horizontal swing changes when vertical control ends if command mode is active
    if (this->louvres.enabled && this->louvres.command_support) {
      this->louvres.horizontal_swing = is_horizontal_active(swing);
    }
    // apply the new swing mode now
    this->swing_humidity.stage({ swing, this->get_humidity_mode() }); // shares D5 with humidity, stage complete command
    this->trigger_cycle();
  }
}

void DaikinS21::set_humidity_mode(DaikinHumidityMode humidity) {
  // reconcile the new humidty with the current mode
  if (this->get_climate_mode() == climate::CLIMATE_MODE_DRY) {
    humidity = std::clamp(humidity, DaikinHumidityLow, DaikinHumidityHigh); // no off or continous
  }
  if (this->get_humidity_mode() != humidity) {
    this->swing_humidity.stage({ this->get_swing_mode(), humidity }); // shares D5 with swing, stage complete command
    this->trigger_cycle();
  }
}

/**
 * Set the enable value of the specified mode and trigger a write to the unit if it changed.
 */
void DaikinS21::set_mode(const DaikinMode mode, const bool enable) {
  if (mode < DaikinSpecialModesCount) {
    DaikinSpecialModes current = this->special_modes.value(); // local copy to modify
    if (current[mode] != enable) {
      current[mode] = enable;
      this->special_modes.stage(current);
      this->trigger_cycle();
    }
  } else if (mode == ModeEcono) {
    if (this->demand_econo.value().econo != enable) {
      this->demand_econo.stage({ this->get_demand_control(), enable });  // shares D7 with demand control, stage complete command
      this->trigger_cycle();
    }
  }
}

/**
 * Set the LED bitset value of the specified brightness mode and trigger a write to the unit if it changed.
 */
void DaikinS21::set_brightness_mode(const DaikinLEDBrightnessMode brightness) {
  bool led = false;
  bool motion = false;
  switch (brightness) {
    case DaikinLEDBrightnessHigh:
      led = true;
      break;
    case DaikinLEDBrightnessLow:
      motion = true;
      break;
    case DaikinLEDBrightnessOff:
      led = true;
      motion = true;
      break;
    default:
      return;
  }
  DaikinSpecialModes current = this->special_modes.value(); // local copy to modify
  if ((current[ModeSensorLED] != led) || (current[ModeMotionSensor] != motion)) {
    current[ModeSensorLED] = led;
    current[ModeMotionSensor] = motion;
    this->special_modes.stage(current);
    this->trigger_cycle();
  }
}

/**
 * Set the demand control percentage and trigger a write to the unit if it changed.
 */
void DaikinS21::set_demand_control(const uint8_t percent) {
  if (this->get_demand_control() != percent) {
    this->demand_econo.stage({ percent, this->get_mode(ModeEcono) });  // shares D7 with econo, stage complete command
    this->trigger_cycle();
  }
}

/**
 * Set the vertical swing mode and trigger a write to the unit if it changed.
 */
void DaikinS21::set_vertical_swing_mode(const DaikinVerticalSwingMode swing) {
  if (this->louvres.mode != swing) {
    auto climate_swing = this->get_swing_mode();
    // set UI to the commanded choice
    this->louvres.mode = swing;
    // handle the request
    if ((swing == DaikinVerticalSwingOff) || (swing == DaikinVerticalSwingOn)) {
      // A binary selection has no fixed position to reach: end a running emulated seek first. Its stop rule
      // would otherwise stop a continuous swing at the previously requested angle, and the fast sampling
      // would keep running until the timeout.
      this->louvre_terminate();
      // binary setting, delegate to the regular swing mode command
      apply_vertical_swing_mode(swing, climate_swing);
      this->set_swing_mode(climate_swing);
    } else if (this->action_reported != climate::CLIMATE_ACTION_OFF) {  // setpoint mode, ignore when off
      // both paths use the angle query
      auto& angle_query = this->get_query(QueryEnvVerticalSwingAngle);
      auto& angle_setpoint_query = this->get_query(QueryEnvVerticalSwingAngleSetpoint);
      if (this->louvres.enabled == false) { // save current states when enabling to restore when done
        this->louvres.angle_query = angle_query.enabled;
        this->louvres.angle_setpoint_query = angle_setpoint_query.enabled;
      }
      angle_query.enabled = true;
      // A unit that acknowledges the command without acting on it cannot be recognised from the command
      // itself, so known ones are listed by model and protocol: reach their positions by emulation instead.
      if ((this->louvres.command_support_disabled == false) && this->is_known_unit_without_vane_setpoints()) {
        this->louvres.command_support_disabled = true;
        this->louvres.command_support = false;
      }
      if (this->louvres.command_support && (this->louvres.command_support_disabled == false)) {
        // command mode also uses the angle setpoint query
        angle_setpoint_query.enabled = true;
        // use of vertical swing mode command will clear basic swing mode
        if (this->louvres.enabled == false) {
          // remember if horizontal was enabled to reapply afterwards
          this->louvres.horizontal_swing = is_horizontal_active(climate_swing);
        }
        if (is_vertical_active(climate_swing)) {
          // temporarily hide active vertical component so a stale reading doesn't look like a user command to enable oscillation
          apply_vertical_swing_mode(DaikinVerticalSwingOff, climate_swing);
          this->swing_humidity.pending = {climate_swing, this->get_humidity_mode()};
          this->swing_humidity.set_confirm_ms(this->get_cycle_interval_ms());
        }
        // apply the vertical swing mode via command
        this->louvres.command_ms = App.get_loop_component_start_time();
        this->vertical_swing.stage(swing);
        this->trigger_cycle();
        this->louvres.timeout_ms = App.get_loop_component_start_time() + LouvreState::CommandTimeoutMs;
      } else {
        // no setpoint command support, emulate the setpoint by swinging and stopping at the configured angle
        this->louvre_start_pause_seek();
      }
      this->louvres.enabled = true;
    } else {  // TODO future support for comfort mode #184
      // unsupported, clear state
      this->louvres.mode = DaikinVerticalSwingOff;
    }
  } else if ((this->louvres.command_support == false) && (this->louvres.enabled == false) && is_vertical_setpoint(swing)) {
    // reselected the same emulated setpoint, the louvre may have moved since, seek it again
    this->louvre_start_pause_seek();
  }
}

/**
 * Start an emulated vertical setpoint: swing the louvre and stop it at the configured angle.
 *
 * This is how the manufacturer's own remote sets a fixed position on units without a usable setpoint
 * command, and the only way to reach one over S21. The angles of the current action are used, taken
 * from the action the unit reports.
 */
void DaikinS21::louvre_start_pause_seek() {
  if (is_vertical_setpoint(this->louvres.mode) == false) {
    return;
  }
  auto climate_swing = this->get_swing_mode();
  // pick a setpoint, enable vertical swing and wait for it to converge
  this->louvres.pause_setpoint = this->angle_setpoints.get(this->action_reported)[this->louvres.mode - DaikinVerticalSwingTop];
  apply_vertical_swing_mode(DaikinVerticalSwingOn, climate_swing);  // preserve existing horizontal setting
  ESP_LOGD(TAG, "Vertical setpoint control set to %" PRId16 "°", this->louvres.pause_setpoint);
  this->set_swing_mode(climate_swing);
  this->louvres.command_ms = App.get_loop_component_start_time();
  this->louvres.pause_seeking = true;
  this->louvres.pause_seek_started = false;
  this->louvres.enabled = true;
  this->louvres.timeout_ms = App.get_loop_component_start_time() + LouvreState::PauseTimeoutMs;
}

/**
 * Is this unit known to have no vane setpoint command?
 *
 * @return true when model and protocol version of this unit are listed above.
 */
bool DaikinS21::is_known_unit_without_vane_setpoints() const {
  return std::ranges::find_if(vane_setpoint_unsupported_units, [this](const VaneSetpointUnsupportedUnit &unit) {
    return (unit.model == this->modelV2) && (unit.protocol == this->protocol_version);
  }) != vane_setpoint_unsupported_units.end();
}

/**
 * Add debug query to the list, flagging them as such
 *
 * @note important to only call during setup phase so as not to invalidate the query iterator
 */
void DaikinS21::add_debug_query(std::string_view query_str) {
  const auto iter = std::ranges::find(this->queries, query_str, DaikinQueryState::GetCommand);
  if (iter == this->queries.end()) {
    const auto params = new (std::nothrow) DaikinQueryParams(query_str, ReadoutBasic, Protocol0, false, 0, nullptr);
    if (params) {
      auto &query = this->queries.emplace_back(*params);  // add unknown query
      query.is_debug = true;
    }
  } else {
    iter->is_debug = true;  // could exist but not enabled during init
  }
}

/**
 * Get the enable value of the specified mode
 */
bool DaikinS21::get_mode(const DaikinMode mode) const {
  if (mode < DaikinSpecialModesCount) {
    return this->special_modes.value()[mode];
  } else if (mode == ModeEcono) {
    return this->demand_econo.value().econo;
  }
  return false;
}

/**
 * Get the decoded value of the LED brightness mode
 */
DaikinLEDBrightnessMode DaikinS21::get_brightness_mode() const {
  const DaikinSpecialModes current = this->special_modes.value();
  if ((current[ModeSensorLED] == true) && (current[ModeMotionSensor] == true)) {
    return DaikinLEDBrightnessOff;
  } else if ((current[ModeSensorLED] == false) && (current[ModeMotionSensor] == true)) {
    return DaikinLEDBrightnessLow;
  } else {
    return DaikinLEDBrightnessHigh; // default
  }
}

/**
 * Get the result value of a query for external access
 *
 * @param query_str the query value to fetch
 * @return std::span<const uint8_t> the response to that query
 */
std::span<const uint8_t> DaikinS21::get_query_result(std::string_view query_str) {
  const auto iter = std::ranges::find(this->queries, query_str, DaikinQueryState::GetCommand);
  if (iter != this->queries.end()) {
    return iter->value();
  }
  return {};
}

void DaikinS21::dump_state() {
  ESP_LOGD(TAG, "Ready: %lX  Protocol: %" PRIu8 ".%" PRIu8 "  ModelV0: %04" PRIX16 "  ModelV2: %04" PRIX16 "  ModelV3: %04" PRIX16,
      this->ready.to_ulong(),
      this->protocol_version.major,
      this->protocol_version.minor,
      this->modelV0,
      this->modelV2,
      this->modelV3);
  if (this->debug_protocol) {
    const auto &old_proto = this->get_query(QueryStateOldProtocol);
    const auto &new_proto = this->get_query(QueryStateNewProtocol);
    const auto &misc_version = this->get_query(QueryMiscVersion);
    ESP_LOGD(TAG, " G8: %s  GY00: %s  Ver: %s  Rev: %s",
        str_repr(old_proto.value()).c_str(),
        str_repr(new_proto.value()).c_str(),
        this->software_version.data(),
        this->software_revision.data());
  }
  ESP_LOGD(TAG, " Fan: %c  VSwing: %c  HSwing: %c  MI: %c  Humidify: %02" PRIX8 "\n"
                " Dry: %c  Demand: %c  Powerful: %c  Econo: %c  Streamer: %c",
      this->support.fan ? 'Y' : 'N',
      this->support.swing ? 'Y' : 'N',
      this->support.horiz_swing ? 'Y' : 'N',
      this->support.model_info,
      this->support.s_humd,
      this->support.dry ? 'Y' : 'N',
      this->support.demand ? 'Y' : 'N',
      this->support.powerful ? 'Y' : 'N',
      this->support.econo ? 'Y' : 'N',
      this->support.streamer ? 'Y' : 'N');
  if (this->debug_protocol) {
    const auto &v0_features = this->get_query(QueryStateOptionalFeatures);
    const auto &v2_features = this->get_query(QueryStateV2OptionalFeatures);
    const auto &v3_features = this->get_query(QueryStateV3OptionalFeatures);
    auto v3_features_value = v3_features.value();
    if (v3_features_value.size() >= 5) {
      v3_features_value = v3_features_value.first(5);
    }
    ESP_LOGD(TAG, " G2: %s  GK: %s  GU00: %s  ActiveSrc: %s  PowerfulSrc: %s",
        (v0_features.success() ? hex_repr : str_repr)(v0_features.value()).c_str(),
        (v2_features.success() ? hex_repr : str_repr)(v2_features.value()).c_str(),
        (v3_features.success() ? hex_repr : str_repr)(v3_features_value).c_str(),
        active_source_strings[this->support.active_source],
        powerful_source_strings[this->support.powerful_source]);
  }
  ESP_LOGD(TAG, " Mode: %s  Action: %s  Setpoint: %.1fC  Target: %.1fC  Inside: %.1fC  Coil: %.1fC\n"
                " Cycle Time: %" PRIu32 "ms  UnitState: %" PRIX8 "  SysState: %02" PRIX8,
      LOG_STR_ARG(climate::climate_mode_to_string(this->get_climate_mode())),
      LOG_STR_ARG(climate::climate_action_to_string(this->get_climate_action())),
      this->get_climate().setpoint.f_degc(),
      this->get_temp_target().f_degc(),
      this->get_temp_inside().f_degc(),
      this->get_temp_coil().f_degc(),
      this->cycle_time_ms,
      this->unit_state.raw,
      this->system_state.raw);
  if (this->debug_protocol) {
    const auto comma_join = [](auto&& queries) {  // todo c++23 join_with
      std::string str;
      for (const auto &q : queries) {
        str += q;
        str += ",";
      }
      if (str.empty() == false) {
        str.pop_back();
      }
      return str;
    };
    ESP_LOGD(TAG, "Enabled: %s\n"
                  "  Nak'd: %s\n"
                  " Static: %s",
        comma_join(this->queries | std::views::filter(DaikinQueryState::IsEnabled) | std::views::transform(DaikinQueryState::GetCommand)).c_str(),
        comma_join(this->queries | std::views::filter(DaikinQueryState::IsFailed) | std::views::transform(DaikinQueryState::GetCommand)).c_str(),
        comma_join(this->queries | std::views::filter(DaikinQueryState::IsAckedStatic) | std::views::transform(DaikinQueryState::GetCommand)).c_str());
  }
}

/**
 * Send a frame to the unit.
 *
 * Starts the receive loop if successful.
 */
void DaikinS21::send_frame(const std::string_view cmd, const std::span<const uint8_t> payload /*= {}*/) {
  if (cmd.size() > MAX_COMMAND_SIZE) {
    ESP_LOGE(TAG, "Tx: Command '%" PRI_SV "' too large", PRI_SV_ARGS(cmd));
    // Prevent spam by handling the error immediately and thus delaying
    this->comm_state = CommState::DelayIdle;
    this->handle_serial_result(SerialResult::Error);
    return;
  }

  if (this->debug_comms) {
    if (payload.empty()) {
      ESP_LOGD(TAG, "Tx: %" PRI_SV, PRI_SV_ARGS(cmd));
    } else {
      ESP_LOGD(TAG, "Tx: %" PRI_SV " %s %s",
               PRI_SV_ARGS(cmd),
               str_repr(payload).c_str(),
               hex_repr(payload).c_str());
    }
  }

  // clear software and hardware receive buffers
  this->response.clear();
  while (this->available()) {
    uint8_t byte;
    this->read_byte(&byte);
  }

  // transmit
  this->write_byte(STX);
  this->write_array(reinterpret_cast<const uint8_t *>(cmd.data()), cmd.size());
  uint8_t checksum = std::reduce(cmd.begin(), cmd.end(), 0U);
  if (payload.empty() == false) {
    this->write_array(payload.data(), payload.size());
    checksum = std::reduce(payload.begin(), payload.end(), checksum);
  }
  // mid-message special control characters are offset to avoid framing errors
  if (is_control_character(checksum)) {
    checksum += 2;
  }
  this->write_byte(checksum);
  this->write_byte(ETX);

  // wait for result
  this->comm_state = payload.empty() ? CommState::QueryAck : CommState::CommandAck;
  this->set_timeout(TIMER_ID_SERIAL_EVENT, rx_timout_period_ms, [this](){ this->serial_timeout_handler(); });
  this->enable_loop_soon_any_context();  // run serial state machine, could be called from timer context
}

/**
 * Handler for serial timeout events
 */
void DaikinS21::serial_timeout_handler() {
  switch (this->comm_state) {
    case CommState::DelayIdle:  // Waiting for serial idle condition, multiple paths lead here
      this->handle_serial_idle();
      break;

    case CommState::DelayAck: // Waiting for turnaround time to send Ack
      this->comm_state = CommState::DelayIdle;
      this->set_timeout(TIMER_ID_SERIAL_EVENT, next_tx_delay_period_ms, [this](){ this->serial_timeout_handler(); });
      this->write_byte(ACK);
      break;

    default:  // Other states are Rx timeouts
      this->comm_state = CommState::DelayIdle;
      this->handle_serial_result(SerialResult::Timeout);
      break;
  }
}

void DaikinS21::handle_serial_result(const SerialResult result) {
  // End reception and start a timeout for the next event
  this->disable_loop(); // loop was running for uart rx
  uint32_t timeout_delay_ms;
  if (result == SerialResult::Ack) {
    if (comm_state == CommState::DelayAck) {
      timeout_delay_ms = ack_delay_period_ms; // query
    } else {
      timeout_delay_ms = next_tx_delay_period_ms; // command
    }
  } else if (result == SerialResult::Nak) {
    timeout_delay_ms = next_tx_delay_period_ms;
  } else if (result == SerialResult::Timeout) {
    timeout_delay_ms = rx_timout_period_ms;
  } else {
    timeout_delay_ms = error_delay_period_ms;
  }
  this->set_timeout(TIMER_ID_SERIAL_EVENT, timeout_delay_ms, [this](){ this->serial_timeout_handler(); });

  // Process result
  const bool is_query = this->current_command.empty();
  // A fast angle poll of an emulated setpoint seek is decoded as its own query: the cycle position stays
  // untouched so the cycle keeps running in the background and still completes (and can time out).
  DaikinQueryState *const query = (is_query && this->seek_poll_in_flight) ? &this->get_query(QueryEnvVerticalSwingAngle) : &*this->active_query;
  const std::string_view tx_str = is_query ? query->params.command : this->current_command;

  // Clip off the echoed query when it's echoed back. Most responses have a different leading character so ignore it.
  std::span<const uint8_t> payload{};
  if ((tx_str.size() <= this->response.size()) && std::equal(tx_str.begin() + 1, tx_str.end(), this->response.begin() + 1)) {
    payload = { this->response.begin() + tx_str.size(), this->response.end() };
  } else {
    payload = this->response; // Some queries have parameters that might not be echoed back, like VS000M -> V for protocol 0
  }

  // Add commands to this array to debug their output. empty string is just a placeholder to compile
  static constexpr std::array debug_commands{""};
  const bool is_debug = this->debug_protocol && (std::ranges::find(debug_commands, tx_str) != debug_commands.end());

  switch (result) {
    case SerialResult::Ack:
        // debug logging
      if (/*this->debug_protocol ||*/ is_debug) {  // uncomment to debug all, not just debug_commands
        ESP_LOGD(TAG, "ACK: %" PRI_SV " -> %s %s",
                  PRI_SV_ARGS(tx_str),
                  str_repr(payload).c_str(),
                  hex_repr(payload).c_str());
      }
      if (is_query) {
        // print changed values
        if ((/*this->debug_protocol ||*/ is_debug) &&  // uncomment to debug all, not just debug_commands
            (std::ranges::equal(query->value(), payload) == false)) {
          ESP_LOGI(TAG, "%" PRI_SV " changed: %s %s -> %s %s",
                    PRI_SV_ARGS(query->params.command),
                    str_repr(query->value()).c_str(),
                    hex_repr(query->value()).c_str(),
                    str_repr(payload).c_str(),
                    hex_repr(payload).c_str());
        }
        // decode payload
        if ((query->params.response_length != 0) && (payload.size() != query->params.response_length)) {
          ESP_LOGW(TAG, "Unexpected payload length for %" PRI_SV " (%s)", PRI_SV_ARGS(query->params.command), hex_repr(payload).c_str());
          query->nak(payload);
        } else {
          if (query->params.handler != nullptr) {
            std::invoke(query->params.handler, this, payload);
          }
          // save a copy of the payload
          query->ack(payload);
        }
      }
      break;

    case SerialResult::Nak:
      ESP_LOGW(TAG, "NAK for %" PRI_SV, PRI_SV_ARGS(tx_str));
      if (is_query && (this->seek_poll_in_flight == false)) {
        this->active_query->nak();
      }
      break;

    case SerialResult::Timeout:
      ESP_LOGW(TAG, "Timeout waiting for response to %" PRI_SV, PRI_SV_ARGS(tx_str));
      if (is_query) {
        // It's possible some unsupported queries don't respond at all
        // Treat these as NAKs if we've established communication
        // Otherwise, a disconnected or unpowered HVAC unit will quickly cause all queries to fail
        if (this->ready[ReadyProtocolDetection] && (this->seek_poll_in_flight == false)) {
          this->active_query->nak();
        }
      }
      break;

    case SerialResult::Error:
      ESP_LOGE(TAG, "Error with %" PRI_SV, PRI_SV_ARGS(tx_str));
      // something went terribly wrong, try to reinitialize communications
      this->louvre_terminate();
      this->louvres = {};
      this->climate.reset();
      this->swing_humidity.reset();
      this->special_modes.reset();
      this->demand_econo.reset();
      this->vertical_swing.reset();
      this->active_query = this->queries.end(); // end the query cycle early, let handle_serial_idle resume communication when error state times out
      break;
  }

  // update local state for next action
  this->current_command = {};
  if ((result != SerialResult::Error) && is_query) {
    // if communication established and all queries are disabled we had comms then they were lost
    if (this->seek_poll_in_flight) {
      // our own poll put the cycle aside, resume it where it was
      this->seek_poll_in_flight = false;
      this->active_query = (this->cycle_query_index < this->queries.size()) ? (this->queries.begin() + this->cycle_query_index) : this->queries.end();
    } else if (this->ready[ReadyProtocolDetection] && (std::ranges::count_if(this->queries, DaikinQueryState::IsEnabled) == 0)) {
      // reinitialize in order to prepare for the HVAC unit being reconnected
      this->ready.reset();
      this->reset_queries();
      this->cycle_active = false;
      this->defer([this](){ this->trigger_cycle(); });
    } else {
      // advance to next query
      this->active_query = std::ranges::find_if(this->active_query + 1, this->queries.end(), DaikinQueryState::IsEnabled);
    }
  }
}

namespace StateCommand {
constexpr std::string_view PowerModeTempFan{"D1"};
// D2
constexpr std::string_view OnOffTimer{"D3"};
constexpr std::string_view SwingHumidityModes{"D5"};
constexpr std::string_view SpecialModes{"D6"};
constexpr std::string_view DemandAndEcono{"D7"};
// DH
constexpr std::string_view DJ{"DJ"};
constexpr std::string_view VerticalSwingMode{"DR"};
}

/**
 * Perform the next action when the communication state is idle
 *
 * Select the next command to issue to the unit. If none, continue with the query cycle.
 *
 * Handle the results of the cycle if the last query was already issued:
 * - Process and report the results if the cycle was just completed
 * - Start the next cycle if free running or triggered in polling mode
 */
void DaikinS21::handle_serial_idle() {
  const auto cycle_interval = this->get_cycle_interval_ms();
  std::array<uint8_t, 4U> payload = {'0','0','0','0'};  // all command payloads here are 4 bytes long for now

  // Apply any pending settings
  if (this->climate.staged()) {
    payload[0] = (this->climate.pending.mode == climate::CLIMATE_MODE_OFF) ? '0' : '1'; // power
    payload[1] = climate_mode_to_s21(this->climate.pending.mode);
    payload[2] = this->climate.pending.setpoint.get_s21_fine();
    payload[3] = fan_mode_to_s21(this->climate.pending.fan);
    this->send_command(StateCommand::PowerModeTempFan, payload);
    this->climate.set_confirm_ms(cycle_interval, 10*1000);  // longer timeout needed for mode changes
    return;
  }

  if (this->swing_humidity.staged()) {
    payload[0] = climate_swing_mode_to_s21(this->swing_humidity.pending.swing);
    if (this->swing_humidity.pending.swing != climate::CLIMATE_SWING_OFF) {
      payload[1] = '?';
    }
    if (this->get_climate_mode() == climate::CLIMATE_MODE_HEAT) {
      payload[2] = humid_heat_encodings[this->swing_humidity.pending.humidity];
    } else if ((this->get_climate_mode() == climate::CLIMATE_MODE_COOL) || (this->get_climate_mode() == climate::CLIMATE_MODE_DRY)) {
      payload[2] = dry_cool_encodings[this->swing_humidity.pending.humidity];
    }
    this->send_command(StateCommand::SwingHumidityModes, payload);
    this->swing_humidity.set_confirm_ms(cycle_interval);
    // keep related state in sync
    this->vertical_swing.pending = this->get_vertical_swing_mode();
    apply_swing_mode(this->swing_humidity.pending.swing, this->vertical_swing.pending);
    this->vertical_swing.set_confirm_ms(cycle_interval);
    return;
  }

  if (this->special_modes.staged()) {
    if (this->special_modes.value()[ModePowerful]) {
      payload[0] |= 0b00000010;
    }
    if (this->special_modes.value()[ModeComfort]) {
      payload[0] |= 0b01000000;
    }
    if (this->special_modes.value()[ModeQuiet]) {
      payload[0] |= 0b10000000;
    }
    if (this->special_modes.value()[ModeStreamer]) {
      payload[1] |= 0b10000000;
    }
    if (this->special_modes.value()[ModeSensorLED]) {
      payload[3] |= 0b00000100;
    }
    if (this->special_modes.value()[ModeMotionSensor]) {
      payload[3] |= 0b00001000;
    }
    this->send_command(StateCommand::SpecialModes, payload);
    this->special_modes.set_confirm_ms(cycle_interval);
    return;
  }

  if (this->demand_econo.staged()) {
    payload[0] += 100 - this->demand_econo.pending.demand;
    if (this->demand_econo.pending.econo) {
      payload[1] |= 0b00000010;
    }
    this->send_command(StateCommand::DemandAndEcono, payload);
    this->demand_econo.set_confirm_ms(cycle_interval);
    return;
  }

  if (this->vertical_swing.staged()) {
    payload[0] = vertical_swing_mode_encodings[this->vertical_swing.pending];
    this->send_command(StateCommand::VerticalSwingMode, payload);
    this->vertical_swing.set_confirm_ms(cycle_interval);
    // keep related state in sync
    this->swing_humidity.pending.swing = this->get_swing_mode();
    apply_vertical_swing_mode(this->vertical_swing.pending, this->swing_humidity.pending.swing);
    this->swing_humidity.set_confirm_ms(cycle_interval);
    return;
  }

  // Emulated setpoint seek: sample the measured angle far more often than the regular cycle
  // delivers it. The louvre covers several degrees between cycle samples while the target window
  // is a single step wide, so every other bus slot goes to the angle query while a seek runs.
  if (this->louvres.pause_seeking && this->louvres.enabled) {
    this->pause_seek_slot = !this->pause_seek_slot;
    if (this->pause_seek_slot) {
      const auto angle_query = std::ranges::find(this->queries, QueryEnvVerticalSwingAngle.command, DaikinQueryState::GetCommand);
      if (angle_query != this->queries.end()) {
        this->cycle_query_index = std::distance(this->queries.begin(), this->active_query);
        this->seek_poll_in_flight = true;
        this->active_query = angle_query;
        this->send_frame(angle_query->params.command);
        return;
      }
    }
  }

  // Periodic query cycle
  if (this->active_query < this->queries.end()) {
    this->send_frame(this->active_query->params.command);  // query cycle underway, continue
    return;
  }

  // Query cycle complete
  this->cycle_time_ms = App.get_loop_component_start_time() - this->cycle_time_start_ms;
  if (this->is_ready() == false) {
    this->ready_state_machine();
  } else {
    // resolve pending commands
    this->climate.check_confirm();
    this->swing_humidity.check_confirm();
    this->special_modes.check_confirm();
    this->demand_econo.check_confirm();
    this->vertical_swing.check_confirm();

    // resolve action
    if (this->unit_state.defrost() && (this->action_reported == climate::CLIMATE_ACTION_HEATING)) {
      this->action = climate::CLIMATE_ACTION_DEFROSTING;
    } else if (this->active || (this->action_reported == climate::CLIMATE_ACTION_FAN) || (this->action_reported == climate::CLIMATE_ACTION_OFF)) {
      this->action = this->action_reported; // trust the unit when active or fan only or off
    } else {
      this->action = climate::CLIMATE_ACTION_IDLE;  // could be reporting last action but not active
    }

    // resolve vertical swing
    this->louvre_runtime();

    // signal there's fresh data to consumers
    this->update_callbacks.call();
  }

  // Start fresh polling query cycle (triggered never cleared in free run)
  this->cycle_active = false;
  if (this->cycle_triggered) {
    this->start_cycle();
  }
}

/**
 * Runs post-scan louvre tasks.
 */
void DaikinS21::louvre_runtime() {
  // start/stop control
  if (this->louvres.enabled) {
    if (timestamp_passed(App.get_loop_component_start_time(), this->louvres.timeout_ms)) {
      // disable if timeout passed
      if (this->louvres.command_support == false) {
        ESP_LOGW(TAG, "Vertical setpoint control timeout");
      }
      this->louvre_terminate();
    } else if ((this->louvres.command_support == is_vertical_active(this->get_swing_mode())) &&
               timestamp_passed(App.get_loop_component_start_time(), this->louvres.command_ms + LouvreState::CommandSettleMs)) {
      // override vertical control if swing being enabled in command mode or disabled in swing pause mode -- but
      // not right after a request: what the unit reports in that window is its state from before the request,
      // not a new user command
      this->louvre_terminate();
    }
    if ((this->louvres.enabled == false) && (this->louvres.command_support == false)) {
      this->louvres.mode = DaikinVerticalSwingOff;  // failed, clear setpoint or else it will be preserved below
    }
  } else {
    // enable the state machine if the IR remote was used to select a setpoint
    if (is_vertical_setpoint(this->vertical_swing.active)) {
      this->louvres.mode = this->vertical_swing.active;
      this->louvres.enabled = true;
      // previous horizontal state captured during readout
      this->louvres.angle_query = true; // don't touch whatever's configured on termination
      this->louvres.angle_setpoint_query = true;
      this->louvres.timeout_ms = App.get_loop_component_start_time() + LouvreState::CommandTimeoutMs;
    }
  }
  if (this->louvres.enabled == false) {
    if (is_vertical_setpoint(this->vertical_swing.value())) {
      this->louvres.mode = this->vertical_swing.value();  // report vertical swing sensor if setpoint active
    } else if (is_vertical_active(this->get_swing_mode())) {  // vertical swing sensor is applied to regular swing
      this->louvres.mode = DaikinVerticalSwingOn;
    } else if (is_vertical_setpoint(this->louvres.mode)) {
      // preserve last discrete step when off is reported
    } else if ((this->louvres.command_support == false) && is_vertical_setpoint_action(this->action_reported)) {  // attempt to recover setpoint if swing pause
      // find the closest setpoint for the current range, then see if it's close enough to the current angle
      auto &setpoints = this->angle_setpoints.get(this->action_reported);
      auto closest = std::ranges::min_element(setpoints, {}, [this](const auto &setpoint){ return std::abs((this->vertical_angle / this->angle_scale) - setpoint); });  // don't have to search them all, but it's only 5
      if (std::abs((this->vertical_angle / this->angle_scale) - *closest) <= LouvreState::PauseTolerance) {
        this->louvres.mode = static_cast<DaikinVerticalSwingMode>(DaikinVerticalSwingTop + std::ranges::distance(setpoints.begin(), closest));
      } else {
        this->louvres.mode = DaikinVerticalSwingOff;  // not at a setpoint
      }
    } else {
      this->louvres.mode = DaikinVerticalSwingOff;
    }
  }
}

/**
 * Terminates the louvre runtime.
 *
 * Runs cleanup actions when terminating control
 */
void DaikinS21::louvre_terminate() {
  if (this->louvres.enabled) {
    this->louvres.enabled = false;
    this->louvres.pause_seeking = false;  // regular query cycle from here on
    this->louvres.pause_seek_started = false;
    // disable queries if they weren't previously enabled
    if (this->louvres.angle_query == false) {
      this->get_query(QueryEnvVerticalSwingAngle).enabled = false;
    }
    if (this->louvres.angle_setpoint_query == false) {
      this->get_query(QueryEnvVerticalSwingAngleSetpoint).enabled = false;
    }
    // restore swing state
    auto climate_swing = this->get_swing_mode();
    if (this->louvres.command_support) {
      // apply pended horizontal swing in setpoint command mode
      climate_swing = this->louvres.horizontal_swing ? climate::CLIMATE_SWING_HORIZONTAL : climate::CLIMATE_SWING_OFF;
    } else {
      // disable vertical component in swing pause mode
      apply_vertical_swing_mode(DaikinVerticalSwingOff, climate_swing);
    }
    this->set_swing_mode(climate_swing);
  }
}

/**
 * Trigger a query cycle
 *
 * If not active, kick off a cycle.
 * If already active, set a flag to run another when it finishes.
 */
void DaikinS21::trigger_cycle() {
  if (this->cycle_active == false) {
    this->start_cycle();
  } else {
    this->cycle_triggered = true;
  }
}

/**
 * Start a query cycle, tramsitting the first.
 */
void DaikinS21::start_cycle() {
  this->cycle_active = true;
  this->cycle_triggered = this->is_free_run();
  this->cycle_time_start_ms = App.get_loop_component_start_time();
  this->active_query = std::ranges::find_if(this->queries, DaikinQueryState::IsEnabled);
  this->send_frame(this->active_query->params.command);
}

/**
 * Initialize the state of the query pool
 */
void DaikinS21::reset_queries() {
  for (auto &query : this->queries) {
    query.clear();
    // enable initial protocol detection queries
    if (query.params.readout_requests[ReadoutInit]) {
      query.enabled = true;
    }
  }
}

/**
 * Get the result of a query.
 */
DaikinQueryState& DaikinS21::get_query(const DaikinQueryParams &query) {
  const auto iter = std::ranges::find(this->queries, query.command, DaikinQueryState::GetCommand);
  if (iter != this->queries.end()) {
    return *iter;
  }
  // This isn't necessary but will prevent a segfault if I add a bug
  ESP_LOGW(TAG, "Query not found %" PRI_SV, PRI_SV_ARGS(query.command));
  static constexpr DaikinQueryParams dummy_params{"", ReadoutBasic, Protocol0};
  static DaikinQueryState dummy_query{dummy_params};
  return dummy_query; // prevent crash in caller when an unknown query requested
}

void DaikinS21::enable_query(const DaikinQueryParams &query) {
  this->get_query(query).enabled = true;
}

/**
 * Refine the pool of polling queries, adding or removing them as we learn about the unit.
 */
void DaikinS21::ready_state_machine() {
  if (this->ready[ReadyProtocolDetection] == false) {
    this->check_ready_protocol_detection();
  }

  if (this->ready[ReadyProtocolDetection]) {
    if (this->ready[ReadyOptionalFeatures] == false) {
      this->check_ready_optional_features();
    }

    if (this->ready[ReadyOptionalFeatures]) {
      // Enable alternate sensor readout if primary queries are unsupported
      if (this->ready[ReadySensorReadout] == false) {
        this->check_ready_sensor_readout();
      }
    }

    // Detect the model and handle model-specific quirks
    if (this->ready[ReadyModelDetection] == false) {
      this->check_ready_model_detection();
    }

    if (this->ready[ReadyModelDetection]) {
      if (this->ready[ReadyActiveSource] == false) {
        this->check_ready_active_source();
      }

      // Select the source of the powerful flag
      if (this->ready[ReadyPowerfulSource] == false) {
        this->check_ready_powerful_source();
      }
    }
  }

  // Finally, all queries should be scheduled and important ones read out
  if (this->is_ready()) {
    // Populate pending state caches with current values so change detection on future commands works
    this->louvre_terminate();
    this->louvres = {};
    this->climate.reset();
    this->swing_humidity.reset();
    this->special_modes.reset();
    this->demand_econo.reset();
    this->vertical_swing.reset();

    // Schedule any user specified debug queries, existing queries could have been limited by protocol version or readout bits
    for (auto &query : this->queries | std::views::filter(DaikinQueryState::IsDebug)) {
      query.enabled = true;
    }
  }
}

/**
 * Determine the protocol version and enable all requested and supported queries
 */
void DaikinS21::check_ready_protocol_detection() {
  const auto &old_proto = this->get_query(QueryStateOldProtocol);
  const auto &new_proto = this->get_query(QueryStateNewProtocol);
  this->protocol_version = ProtocolUndetected;
  // Check availability first, both protocol indicators were enabled on init so skip to the chase
  if (old_proto.success() && new_proto.failed()) {
    // Just old protocol present, either "0\x0\0x0\0x0", "01\x0\x0", "02\x0\x0" or "0200"
    this->protocol_version = { static_cast<uint8_t>(bytes_to_num({old_proto.value().begin(), std::ranges::find(old_proto.value(), 0)}) / 10), 0 };  // Trim off any trailing nulls so bytes_to_num doesn't see them as leading
    if (this->protocol_version > Protocol2) {
      this->protocol_version = ProtocolUnknown; // never seen, flag as unknown to generate user reports
    }
  } else if (old_proto.ready() && new_proto.success()) {
    // New and old protocol present, either "0030", "0230" or "0430"
    const uint16_t raw_version = bytes_to_num(new_proto.value());
    this->protocol_version = {static_cast<uint8_t>(raw_version / 100), static_cast<uint8_t>(raw_version % 100)};
  } else if (old_proto.failed() && new_proto.failed()) {
    // Both protocols nak'd, even though we're talking to the unit?
    this->protocol_version = ProtocolUnknown;
  }

  // Print some info if we're falling back to version 0
  if (this->protocol_version == ProtocolUnknown) {
    ESP_LOGE(TAG, "Unable to detect protocol version! Old: %s New: %s",
      str_repr(old_proto.value()).c_str(),
      str_repr(new_proto.value()).c_str());
  }

  // check if complete and handle results if so
  this->ready[ReadyProtocolDetection] = (this->protocol_version != ProtocolUndetected);
  if (this->ready[ReadyProtocolDetection]) {
    ESP_LOGD(TAG, "Protocol version %" PRIu8 ".%" PRIu8 " detected", this->protocol_version.major, this->protocol_version.minor);
    // enable all supported queries
    for (const auto &query : supported_queries) {
      if ((this->readout_requests & query.readout_requests).any() &&
          ((query.protocol_version == daikin_s21::ProtocolLessThan2) ?
            (this->protocol_version <= daikin_s21::ProtocolLessThan2) : // a couple commands only in early protocol versions
            (this->protocol_version >= query.protocol_version))) {
        this->enable_query(query);
      }
    }
  }
}

/**
 * Detect and handle optional features
 */
void DaikinS21::check_ready_optional_features() {
  const auto &v0_features = this->get_query(QueryStateOptionalFeatures);
  const auto &v2_features = this->get_query(QueryStateV2OptionalFeatures);
  const auto &v3_features = this->get_query(QueryStateV3OptionalFeatures);
  // check if complete and handle results if so
  this->ready[ReadyOptionalFeatures] = (v0_features.ready() && v2_features.ready() && v3_features.ready());
  if (this->ready[ReadyOptionalFeatures]) {
    if (v0_features.success()) {
      this->support.fan =           true;
      this->support.swing =         (v0_features[0] & 0b0100);
      this->support.horiz_swing =   (v0_features[0] & 0b1000);
      this->support.model_info =    (v0_features[1] & 0b1000) ? 'N': 'C';
      if (v0_features[3] & 0b0010) {
        this->support.s_humd |=     0xA5;
      }
      if (v0_features[3] & 0b1000) {
        this->support.s_humd |=     0x92;
      }
    }
    if (v2_features.success()) {
      this->support.ac_led =        (v2_features[0] & 0b00000001);
      this->support.laundry =       (v2_features[0] & 0b00001000);
      this->support.elec =          (v2_features[1] & 0b00000001);
      this->support.temp_range =    (v2_features[1] & 0b00000100);
      this->support.motion_detect = (v2_features[1] & 0b00001000);
      this->support.ac_japan =      (v2_features[2] & 0b00000001) == 0;
      if ((v2_features[2] & 0b00000010)) { // v2 gates v0
        this->support.s_humd =      0x10; // "simple humidify mode available", unknown what this means to us
      }
      if ((v2_features[2] & 0b00000100) == false) { // v2 gates v0
        this->support.fan =         false;
        this->support.swing =       false;
        this->support.horiz_swing = false;
      }
      this->support.dry =           (v2_features[2] & 0b00001000);
      if (this->protocol_version > Protocol2) {
        this->support.demand =      (v2_features[3] & 0b00000001);
      }
    }
    if (v3_features.success()) {
      this->support.powerful =      (v3_features[0] == '3');
      this->support.econo =         (v3_features[1] == '3');
      this->support.streamer =      (v3_features[5] == '3');
    }

    ESP_LOGD(TAG, "Optional features detected");
  }
}

/**
 * Enable alternate sensor readout if primary queries are unsupported
 */
void DaikinS21::check_ready_sensor_readout() {
  const auto &fan_mode = this->get_query(QueryEnvFanMode);
  const auto &inside = this->get_query(QueryEnvInsideTemperature);
  const auto &outside = this->get_query(QueryEnvOutsideTemperature);
  const auto &humidity = this->get_query(QueryEnvIndoorHumidity);
  // check if complete and handle results if so
  this->ready[ReadySensorReadout] = fan_mode.ready() &&
                                    inside.ready() &&
                                    ((this->readout_requests[ReadoutTemperatureOutside] == false) || outside.ready()) &&
                                    ((this->readout_requests[ReadoutHumidity] == false) || humidity.ready());
  if (this->ready[ReadySensorReadout]) {
    this->support.fan_mode_query = fan_mode.success();
    this->support.inside_temperature_query = inside.success();
    this->support.outside_temperature_query = outside.success();
    this->support.humidity_query = humidity.success();
    // enable coarse fallback query if any sensor query failed
    const bool alt = inside.failed() ||
                    (this->readout_requests[ReadoutTemperatureOutside] && outside.failed()) ||
                    (this->readout_requests[ReadoutHumidity] && humidity.failed());
    if (alt) {
      this->enable_query(QueryStateInsideOutsideTemperatures);
    }
    ESP_LOGD(TAG, "%s sensor readout selected", alt ? "Alternate" : "Dedicated");
  }
}

/**
 * Detect the model and handle model-specific quirks
 */
void DaikinS21::check_ready_model_detection() {
  const auto &model_v0 = this->get_query(QueryMiscModel);
  const auto &model_v2 = this->get_query(QueryStateModelCode);
  const auto &model_v3 = this->get_query(QueryStateV3Model);
  // check if complete and handle results if so
  this->ready[ReadyModelDetection] = (model_v0.ready() && model_v2.ready() && model_v3.ready());
  if (this->ready[ReadyModelDetection]) {
    // Unit and system state aren't always reliable, blacklist models here
    switch (this->modelV0) {
      case ModelRXB35C2V1B:
      case ModelRXC24AXVJU:
        this->support.unit_system_state_queries = false;
        break;
      case ModelUnknown:
      default:
        this->support.unit_system_state_queries = true;
        break;
    }
    if (this->support.unit_system_state_queries) {
      this->enable_query(QueryEnvUnitState);
      if (this->readout_requests[ReadoutSystemStateBits]) {
        this->enable_query(QueryEnvSystemState);
      }
    }
    // no v2 handling required yet
    ESP_LOGD(TAG, "Model %04" PRIX16 " %04" PRIX16 " %04" PRIX16 " detected", this->modelV0, this->modelV2, this->modelV3);
  }
}

/**
 * Select the source of the active flag
 */
void DaikinS21::check_ready_active_source() {
  const auto &compressor_on_off = this->get_query(QueryEnvCompressorOnOff); // always enabled
  if (compressor_on_off.success()) {
    this->support.active_source = ActiveSourceCompressorOnOff;
  } else if (compressor_on_off.failed()) {
    auto &unit_state = this->get_query(QueryEnvUnitState);
    if (unit_state.success()) {
      this->support.active_source = ActiveSourceUnitState;
    } else if (unit_state.failed()) {
      this->support.active_source = ActiveSourceUnsupported;
    } else if (unit_state.enabled == false) {
      if (this->support.unit_system_state_queries) {
        unit_state.enabled = true;
      } else {
        this->support.active_source = ActiveSourceUnsupported;
      }
    }
    if (this->support.active_source == ActiveSourceUnsupported) {
      this->support.unit_system_state_queries = false;  // unit state is assumed to be supported, if it isn't then correct the record
      this->active = true;  // always active, reported action will follow unit
    }
  }
  // check if complete and handle results if so
  this->ready[ReadyActiveSource] = (this->support.active_source != ActiveSourceUnknown);
  if (this->ready[ReadyActiveSource]) {
    ESP_LOGD(TAG, "Active source is %s", active_source_strings[this->support.active_source]);
  }
}

/**
 * Select the source of the powerful flag
 */
void DaikinS21::check_ready_powerful_source() {
  if (this->readout_requests[ReadoutPowerful]) {
    const auto &special_modes = this->get_query(QueryStateSpecialModes);  // enabled when requested and protocol >= 2
    if (special_modes.success()) {
      this->support.powerful_source = PowerfulSourceSpecialModes;
    } else if (special_modes.failed() || (this->protocol_version < Protocol2)) {
      auto &unit_state = this->get_query(QueryEnvUnitState);
      if (unit_state.success()) {
        this->support.powerful_source = PowerfulSourceUnitState;
      } else if (unit_state.failed()) {
        this->support.powerful_source = PowerfulSourceDisabled;
      } else if (unit_state.enabled == false) {
        if (this->support.unit_system_state_queries) {
          unit_state.enabled = true;
        } else {
          this->support.powerful_source = PowerfulSourceDisabled;
        }
      }
      if (this->support.powerful_source == PowerfulSourceDisabled) {
        this->support.unit_system_state_queries = false;  // unit state is assumed to be supported, if it isn't then correct the record
      }
    }
  } else {
    this->support.powerful_source = PowerfulSourceDisabled;
  }
  // check if complete and handle results if so
  this->ready[ReadyPowerfulSource] = (this->support.powerful_source != PowerfulSourceUnknown);
  if (this->ready[ReadyPowerfulSource]) {
    ESP_LOGD(TAG, "Powerful source is %s", powerful_source_strings[this->support.powerful_source]);
  }
}

/**
 * Send a command with the accompanying payload
 */
void DaikinS21::send_command(const std::string_view command, const std::span<const uint8_t> payload) {
  this->current_command = command;
  this->send_frame(this->current_command, payload);
}

void DaikinS21::handle_state_basic(const std::span<const uint8_t> payload) {
  const auto prev_mode = this->climate.active.mode;

  if (payload[0] == '0') {
    this->climate.active.mode = climate::CLIMATE_MODE_OFF;
    this->action_reported = climate::CLIMATE_ACTION_OFF;
  } else {
    this->climate.active.mode = s21_to_climate_mode(payload[1]);
    this->action_reported = s21_to_climate_action(payload[1]);
  }
  this->climate.active.setpoint.set_s21_fine(payload[2]);
  // silent fan mode not reported here so prefer RG if present
  if (this->support.fan_mode_query == false) {
    this->climate.active.fan = s21_to_fan_mode(payload[3]);
  }

  // cancel setpoint swing modes when changing operation
  if ((prev_mode != this->climate.active.mode) && is_vertical_setpoint(this->louvres.mode)) {
    this->louvre_terminate();
    this->louvres.mode = DaikinVerticalSwingOff;
  }
}

void DaikinS21::handle_state_error_status(const std::span<const uint8_t> payload) {
  this->serial_error = (payload[2] & 0b00010000);
}

void DaikinS21::handle_state_swing_humidity_modes(const std::span<const uint8_t> payload) {
  this->swing_humidity.active.swing = s21_to_climate_swing_mode(payload[0]);
  if (this->climate.active.mode == climate::CLIMATE_MODE_HEAT) {
    this->swing_humidity.active.humidity = s21_to_humid_heat_mode(payload[2]);
  } else if ((this->climate.active.mode == climate::CLIMATE_MODE_COOL) || (this->climate.active.mode == climate::CLIMATE_MODE_DRY)) {
    this->swing_humidity.active.humidity = s21_to_dry_cool_mode(payload[2]);
  } else {
    this->swing_humidity.active.humidity = this->swing_humidity.pending.humidity; // preserve humidity in non-humidity modes
  }
  // keep related state in sync
  apply_swing_mode(this->swing_humidity.active.swing, this->vertical_swing.active);
}

void DaikinS21::handle_state_special_modes(const std::span<const uint8_t> payload) {
  this->special_modes.active[ModePowerful] =     (payload[0] & 0b00000010);  // highest precedence, if this query is working there's no need to check powerful_source
  this->special_modes.active[ModeComfort] =      (payload[0] & 0b01000000);
  this->special_modes.active[ModeQuiet] =        (payload[0] & 0b10000000);
  this->special_modes.active[ModeStreamer] =     (payload[1] & 0b10000000);
  this->special_modes.active[ModeSensorLED] =    (payload[3] & 0b00000100);
  this->special_modes.active[ModeMotionSensor] = (payload[3] & 0b00001000);
}

void DaikinS21::handle_state_demand_and_econo(const std::span<const uint8_t> payload) {
  this->demand_econo.active.demand = 100 - (payload[0] - '0');
  this->demand_econo.active.econo = (payload[1] == '2');
}

/** Coarser than QueryEnvInsideTemperature and QueryEnvOutsideTemperature. Added if those queries fail. */
void DaikinS21::handle_state_inside_outside_temperature(const std::span<const uint8_t> payload) {
  if (this->support.inside_temperature_query == false) {
    this->temp_inside.set_s21_coarse(payload[0]);
  }
  if (this->support.outside_temperature_query == false) {
    this->temp_outside.set_s21_coarse(payload[1]);
  }
  if (this->support.humidity_query == false) {
    this->humidity = payload[2] - '0';  // 5% granularity, some units report 0xFF when unsupported
  }
}

void DaikinS21::handle_state_model_code_v2(const std::span<const uint8_t> payload) {
  this->modelV2 = bytes_to_num(payload, 16);
}

void DaikinS21::handle_state_ir_counter(const std::span<const uint8_t> payload) {
  this->ir_counter = bytes_to_num(payload); // format unknown
}

void DaikinS21::handle_state_energy_consumption_total(const std::span<const uint8_t> payload) {
  this->energy_.total.add_sample(bytes_to_num(payload, 16));
  this->save_energy_state_();
}

void DaikinS21::handle_state_vertical_swing_mode(const std::span<const uint8_t> payload) {
  this->vertical_swing.active = s21_to_vertical_swing_mode(payload[0]);
  if (this->louvres.command_support_disabled == false) {  // the readout answering is not proof the command is acted on
    this->louvres.command_support = true; // TODO move check to initialization
  }
  // integrate IR remote driven change to the louvre state machine
  if ((this->louvres.enabled == false) && is_vertical_setpoint(this->vertical_swing.active)) {
    // attempt to capture existing horizontal swing mode, may be too late but best effort when dealing with IR remote
    this->louvres.horizontal_swing = is_horizontal_active(this->get_swing_mode());
  }
  // keep related state in sync
  apply_vertical_swing_mode(this->vertical_swing.active, this->swing_humidity.active.swing);
}

void DaikinS21::handle_state_outdoor_capacity(const std::span<const uint8_t> payload) {
  this->outdoor_capacity = bytes_to_num(payload);
}

void DaikinS21::handle_state_energy_consumption_climate_modes(const std::span<const uint8_t> payload) {
  this->energy_.cooling.add_sample(bytes_to_num(payload.first(8), 16));
  this->energy_.heating.add_sample(bytes_to_num(payload.subspan(8, 8), 16));
  this->save_energy_state_();
}

// Persist the energy accumulators. Cheap to call often: ESPHome coalesces writes to
// flash on flash_write_interval, and the 0.1 kWh resolution rate-limits changes anyway.
void DaikinS21::save_energy_state_() {
  this->energy_pref_.save(&this->energy_);
}

void DaikinS21::handle_state_model_name(std::span<const uint8_t> payload) {
  payload = payload.first(22);
  const auto end = std::ranges::find(payload, ' ');
  payload = { payload.begin(), end };
  if (payload.size() > 0) { // some units report all spaces, leave default value instead of empty string
    std::ranges::copy(payload, this->model_name.begin());
    this->model_name[payload.size()] = 0;
  }
}

void DaikinS21::handle_state_unit_power(std::span<const uint8_t> payload) {
  this->unit_power = bytes_to_num(payload, 16);
}

void DaikinS21::handle_state_software_revision(std::span<const uint8_t> payload) {
  std::ranges::copy_n(payload.begin(), 8, this->software_revision.begin());
  this->software_revision[8] = 0;
}

void DaikinS21::handle_state_model_v3(std::span<const uint8_t> payload) {
  this->modelV3 = bytes_to_num(payload, 16);
}

/** Inferior to F1 */
void DaikinS21::handle_env_power_on_off(const std::span<const uint8_t> payload) {
  const bool active = payload[0] == '1';
}

/** Same info as F1 */
void DaikinS21::handle_env_indoor_unit_mode(const std::span<const uint8_t> payload) {
  if (payload[0] == '0') {
    this->climate.active.mode = climate::CLIMATE_MODE_OFF;
    this->action_reported = climate::CLIMATE_ACTION_OFF;
  } else {
    this->climate.active.mode = s21_to_climate_mode(payload[1]);
    this->action_reported = s21_to_climate_action(payload[1]);
  }
}

/** Same info as F1 */
void DaikinS21::handle_env_temperature_setpoint(const std::span<const uint8_t> payload) {
  this->climate.active.setpoint = bytes_to_num(payload) * 10;  // whole degrees C
}

/** Same info as F5 */
void DaikinS21::handle_env_swing_mode(const std::span<const uint8_t> payload) {
  this->swing_humidity.active.swing = s21_to_climate_swing_mode(payload[0]);
  // keep related state in sync
  apply_swing_mode(this->swing_humidity.active.swing, this->vertical_swing.active);
}

/** Better info than F1 (this reports silent) */
void DaikinS21::handle_env_fan_mode(const std::span<const uint8_t> payload) {
  this->climate.active.fan = s21_to_fan_mode(payload[0]);
}

void DaikinS21::handle_env_inside_temperature(const std::span<const uint8_t> payload) {
  this->temp_inside = bytes_to_num(payload);
}

void DaikinS21::handle_env_liquid_temperature(const std::span<const uint8_t> payload) {
  this->temp_coil = bytes_to_num(payload);
}

void DaikinS21::handle_env_fan_speed_setpoint(const std::span<const uint8_t> payload) {
  this->fan_rpm_setpoint = bytes_to_num(payload) * 10;
}

void DaikinS21::handle_env_fan_speed(const std::span<const uint8_t> payload) {
  this->fan_rpm = bytes_to_num(payload) * 10;
}

void DaikinS21::handle_env_vertical_swing_angle_setpoint(const std::span<const uint8_t> payload) {
  this->vertical_angle_setpoint = bytes_to_num(payload);
}

void DaikinS21::handle_env_vertical_swing_angle(const std::span<const uint8_t> payload) {
  this->vertical_angle = bytes_to_num(payload);
  // reduce latency by servicing the swing angle state machine as soon as there's a new measurement
  if (this->louvres.enabled) {
    if (this->louvres.command_support && (this->louvres.command_support_disabled == false)) {
      if ((std::abs(this->vertical_angle - this->vertical_angle_setpoint) / this->angle_scale) <= LouvreState::CommandTolerance) {
        ESP_LOGD(TAG, "Vertical setpoint control successful, terminating at %" PRId16 "°", this->vertical_angle / this->angle_scale);
        this->louvre_terminate();
      }
    } else {
      // Emulated setpoint: stop the swinging louvre at the closest sample to the configured angle.
      // Once it moved away again after having been closer than it started, the target was missed and
      // this sample is the best available -- with the fast sampling that is a fraction of a degree.
      // Compare in raw sensor counts: the scaled range is a single degree at typical scales, so
      // rounding to whole degrees here would cost more accuracy than the sampling provides.
      const int16_t distance = std::abs(this->vertical_angle - (this->louvres.pause_setpoint * this->angle_scale));
      if (this->louvres.pause_seek_started == false) {
        this->louvres.pause_seek_reference = distance;
        this->louvres.pause_seek_best = distance;
        this->louvres.pause_seek_started = true;
      }
      const bool passed_target = (this->louvres.pause_seek_best < this->louvres.pause_seek_reference) && (distance > this->louvres.pause_seek_best);
      if ((distance <= (LouvreState::SeekTolerance * this->angle_scale)) || passed_target) {
        ESP_LOGD(TAG, "Vertical setpoint control successful, terminating at %" PRId16 "°", this->vertical_angle / this->angle_scale);
        this->louvre_terminate();
      } else if (distance < this->louvres.pause_seek_best) {
        this->louvres.pause_seek_best = distance;
      }
    }
  }
}

void DaikinS21::handle_env_target_temperature(const std::span<const uint8_t> payload) {
  this->temp_target = bytes_to_num(payload); // Internal control loop target temperature
}

void DaikinS21::handle_env_outside_temperature(const std::span<const uint8_t> payload) {
  this->temp_outside = bytes_to_num(payload);
  // fixup for daikin formatting bug, see issue #217 or https://codeberg.org/RevK/ESP32-Faikout/issues/1127
  // "5.0-" means -1.5C, with the second character underflowing the ascii value when negative
  // thought to be specific to this command for now so no generalized fix in bytes_to_num
  if ((this->temp_outside == 0) && (payload[3] == '-') && (payload[1] < '0') && (payload[1] >= ('0' - 9))) {
    this->temp_outside = ((payload[1] - '0') * 10) + (payload[0] - '0');
  }
}

void DaikinS21::handle_env_discharge_temperature(const std::span<const uint8_t> payload) {
  // FX00: compressor discharge pipe temperature (Td), 0.5C per bit, hex payload
  this->temp_discharge_raw = bytes_to_num(payload, 16);
}

void DaikinS21::handle_env_outdoor_exchanger_temperature(const std::span<const uint8_t> payload) {
  // FX10: outdoor heat exchanger thermistor (Tm), hex payload, decoded as (raw - 0x40) / 2
  this->temp_outdoor_exchanger_raw = bytes_to_num(payload, 16);
}

void DaikinS21::handle_env_eev_opening(const std::span<const uint8_t> payload) {
  // FX70: electronic expansion valve opening, in pulses, hex payload
  this->eev_opening = bytes_to_num(payload, 16);
}

void DaikinS21::handle_env_indoor_frequency_command_signal(const std::span<const uint8_t> payload) {
  this->demand_pull = bytes_to_num(payload);  // Demand, 0-15
}

void DaikinS21::handle_env_compressor_frequency(const std::span<const uint8_t> payload) {
  this->compressor_hz = bytes_to_num(payload);
  if (this->compressor_hz == 999) {
    this->compressor_hz = 0;  // reported by danijelt
  }
}

void DaikinS21::handle_env_indoor_humidity(const std::span<const uint8_t> payload) {
  this->humidity = bytes_to_num(payload);
}

void DaikinS21::handle_env_compressor_on_off(const std::span<const uint8_t> payload) {
  this->active = (payload[0] == '1'); // highest precedence, if this query is working there's no need to check active_source
}

void DaikinS21::handle_env_unit_state(const std::span<const uint8_t> payload) {
  this->unit_state = bytes_to_num(payload, 16);
  if (this->support.active_source == ActiveSourceUnitState) {
    this->active = this->unit_state.active(); // used to refine climate action
  }
  if (this->support.powerful_source == PowerfulSourceUnitState) {
    this->special_modes.active[ModePowerful] = this->unit_state.powerful();  // if G6 is unsupported we can still read out powerful set by remote
  }
}

void DaikinS21::handle_env_system_state(const std::span<const uint8_t> payload) {
  this->system_state = bytes_to_num(payload, 16);
}

void DaikinS21::handle_misc_model_v0(const std::span<const uint8_t> payload) {
  this->modelV0 = bytes_to_num(payload, 16);
}

void DaikinS21::handle_misc_software_version(std::span<const uint8_t> payload) {
  // these rely on query string being included in the payload, as it is when
  // the calling code can't trim it off because it's an irregular response
  if ((payload.size() == 5) && (payload[0] == 'V')) {
    // protocol 0 returns VXXXX QueryMiscVersion response
    payload = payload.subspan(1);
  } else if ((payload.size() == 16) && (payload[0] == 'V') && (payload[1] == 'S')) {
    // protocol >=2 returns VSXXXXXXXXM00000 response
    payload = payload.subspan(2, 8);
  }
  if (payload.size() <= (this->software_version.size()-1)) {
    std::ranges::reverse_copy(payload, this->software_version.begin());
    this->software_version[payload.size()] = 0;
  }
}

VerticalAngleSetpoints& DaikinS21::VerticalModeAngleSetpoints::get(const climate::ClimateAction action) {
  switch (action) {
    case climate::CLIMATE_ACTION_COOLING:
    case climate::CLIMATE_ACTION_DRYING:
      return this->cool;
    case climate::CLIMATE_ACTION_HEATING:
      return this->heat;
    case climate::CLIMATE_ACTION_FAN:
    default:  // the most permissive
      return this->fan_only;
  }
}

} // namespace esphome::daikin_s21
