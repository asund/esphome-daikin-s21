#include <cmath>
#include "esphome/core/defines.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "daikin_s21_climate.h"
#include "../s21.h"
#include "../utils.h"

using namespace esphome;

namespace esphome::daikin_s21 {

static const char * const TAG = "daikin_s21.climate";

constexpr uint32_t TIMER_ID_OFFSET = 0U;

constexpr DaikinC10 TEMPERATURE_STEP{0.5F}; // Daikin internal temperature granularity
constexpr DaikinC10 SETPOINT_OFF{DaikinC10::off_sentinel};
constexpr DaikinC10 SETPOINT_DRY{DaikinC10::dry_sentinel};
constexpr DaikinC10 SETPOINT_HUMIDIFY{DaikinC10::humidify_sentinel};

/**
 * Save target for the mode to persistent storage.
 *
 * Only save if value is different from what's already saved. Some platforms don't support this internally.
 */
void DaikinSetpointMode::save_target(const DaikinC10 value) {
  if (value != this->load_target()) {
    this->target_pref.save(&value);
  }
}

/**
 * Load target setpoint for the mode from persistent storage.
 */
DaikinC10 DaikinSetpointMode::load_target() {
  DaikinC10 load_val{SETPOINT_OFF};
  (void)this->target_pref.load(&load_val);
  return load_val;
}

void DaikinS21Climate::setup() {
  this->setpoint_params.heat_cool.target_pref = global_preferences->make_preference<int16_t>(fnv1_hash("daikin_s21_climate_heat_cool"));
  this->setpoint_params.cool.target_pref = global_preferences->make_preference<int16_t>(fnv1_hash("daikin_s21_climate_cool"));
  this->setpoint_params.heat.target_pref = global_preferences->make_preference<int16_t>(fnv1_hash("daikin_s21_climate_heat"));
  // populate default traits
  this->traits_.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE | climate::CLIMATE_SUPPORTS_ACTION);
  this->traits_.set_visual_min_temperature(std::min({this->setpoint_params.heat_cool.min, this->setpoint_params.cool.min, this->setpoint_params.heat.min}).f_degc());  // will be overridden in get_traits()
  this->traits_.set_visual_max_temperature(std::max({this->setpoint_params.heat_cool.max, this->setpoint_params.cool.max, this->setpoint_params.heat.max}).f_degc());
  this->traits_.set_visual_target_temperature_step(this->setpoint_step.f_degc());
  this->traits_.set_visual_current_temperature_step(TEMPERATURE_STEP.f_degc());
  this->traits_.set_supported_fan_modes({climate::CLIMATE_FAN_AUTO, climate::CLIMATE_FAN_QUIET});
  // populate local state used in get_traits()
  this->set_supported_custom_fan_modes({
      daikin_fan_mode_to_cstr(DaikinFan1),
      daikin_fan_mode_to_cstr(DaikinFan2),
      daikin_fan_mode_to_cstr(DaikinFan3),
      daikin_fan_mode_to_cstr(DaikinFan4),
      daikin_fan_mode_to_cstr(DaikinFan5),
  });
  // ensure optionals are populated with defaults
  this->set_fan_mode_(climate::CLIMATE_FAN_AUTO);
  this->set_preset_(climate::CLIMATE_PRESET_NONE);
  // initialize setpoint, will be loaded from preferences or unit shortly
  this->target_temperature = NAN;

  // register for update events from DaikinS21
  this->get_parent()->update_callbacks.add([this](){ this->enable_loop_soon_any_context(); });
  this->disable_loop(); // wait for updates
}

/**
 * ESPHome Component loop
 *
 * Deferred work when an update from the DaikinS21 hub occurs. Use Component::defer if more work items are added.
 *
 * Recalculates the internal setpoint and sends any changes to the unit.
 * Publishes any state changes to Home Assistant.
 */
void DaikinS21Climate::loop() {
  this->disable_loop(); // use loop as a oneshot timer

  DaikinS21ClimateChanges changes{};
  const auto new_temperature = this->get_current_temperature();
  const auto new_humidity = this->get_current_humidity();
  const auto reported_climate = this->get_parent()->get_climate();

  // See if there's a reason to publish an update
  // Temperature and humidity can be noisy, only publish because of them if the component update interval has passed
  if (this->check_sensors) {
    this->check_sensors = this->is_free_run();
    if ((static_cast<DaikinC10>(this->current_temperature) != new_temperature) ||
        (std::isfinite(this->current_humidity) != std::isfinite(new_humidity)) || // differ in finite-ness
        (std::isfinite(this->current_humidity) && (this->current_humidity != new_humidity))) {  // differ in finite value
      changes.external = true;
    }
  }
  // Always publish other changes
  if ((this->mode != reported_climate.mode) ||
      (this->action != this->get_parent()->get_climate_action()) ||
      (this->swing_mode != this->get_parent()->get_swing_mode())) {
    this->mode = reported_climate.mode;
    this->action = this->get_parent()->get_climate_action();
    this->swing_mode = this->get_parent()->get_swing_mode();
    changes.external = true;
  }
  if (this->set_daikin_fan_mode(reported_climate.fan)) {
    changes.external = true;
  }

  // Process mode and setpoint

  /* Non-setpoint modes or special setpoint mode/preset combos:
   * - Hide setpoint in UI
   * - Select a unit setpoint in case it needs correcting (IR remote)
   * - Recover preset if dominanted by mode
   */
  if ((this->mode == climate::CLIMATE_MODE_OFF) || (this->mode == climate::CLIMATE_MODE_FAN_ONLY)) {
    changes |= this->synchronize_special_setpoint(SETPOINT_OFF);
  } else if ((this->mode == climate::CLIMATE_MODE_HEAT) && (reported_climate.setpoint == SETPOINT_HUMIDIFY)) {
    changes |= this->synchronize_special_setpoint(SETPOINT_HUMIDIFY);
    if (this->set_daikin_preset(DaikinPresetUruru)) {
      changes.external = true;
    }
  } else if (this->mode == climate::CLIMATE_MODE_DRY) {
    changes |= this->synchronize_special_setpoint(SETPOINT_DRY);
    if (this->set_daikin_preset(DaikinPresetSarara)) {
      changes.external = true;
    }
  }
  /* Finite setpoint modes:
   * - Update and publish changes to target temperature (user's desire)
   * - Update and command changes to unit setpoint (after offsets)
   */
  else if (auto * const mode_params = this->setpoint_params.get(this->mode)) { // should always succeed in remaining modes
    // Determine if the unit setpoint should be recalculated
    bool recalc_unit_setpoint{};

    // Determine if there's any change to the target temperature
    if ((std::isfinite(this->target_temperature) == false) || // first time in this mode (init or mode switch)
        (this->unit_setpoint != reported_climate.setpoint)) { // IR remote change
      // Assume the reported setpoint should be the target temperature (IR remote change or fallback if target recovery fails)
      auto new_target = reported_climate.setpoint;
      // If the target temperature is NAN we can assume we're initializing or entering a finite setpoint mode.
      // The reported setpoint could be an offset setpoint from a previous ESPHome run or an offset setpoint from the last time
      // the unit was in this mode. Either way it could be affected by an offset which may have since changed. Use the saved
      // target to recover the target and in future loops we can trust it to calculate the offset and unit setpoint.
      if (std::isfinite(this->target_temperature) == false) {
        const auto saved_target = mode_params->load_target();
        if (saved_target.is_valid_setpoint()) {
          new_target = saved_target;
        } // else could try to unapply the current offset but this is unlikely to be too useful
      }
      ESP_LOGI(TAG, "Target temperature changed: %.1f -> %.1f",
        this->target_temperature, new_target.f_degc());
      this->target_temperature = new_target.f_degc();
      changes.external = true;
      recalc_unit_setpoint = true;
    }

    // Periodic sensor-unit offset calculation
    if (this->freerun_offset || this->check_offset) {
      this->check_offset = false;
      recalc_unit_setpoint = true;
    }

    // Setpoint has been flagged for recalculation, see if it results in a change for the unit
    this->unit_setpoint = reported_climate.setpoint;
    if (recalc_unit_setpoint && this->calc_unit_setpoint(*mode_params, new_temperature)) {
      changes.internal = true;
      mode_params->save_target(this->target_temperature); // save the target temperature that got us this setpoint in preferences
    }

    // Clear preset in finite setpoint heating mode
    if ((this->mode == climate::CLIMATE_MODE_HEAT) && this->set_daikin_preset(DaikinPresetNone)) {
      changes.external = true;
    }
  }

  // Handle any changes
  if (changes.external) { // Update sensor values only when publishing changes so periodic sensor checking sees the last published values
    this->current_temperature = new_temperature.f_degc();
    this->current_humidity = new_humidity;
  }

  this->handle_climate_changes(changes);
}

void DaikinS21Climate::dump_config() {
  LOG_CLIMATE("", "Daikin S21 Climate", this);
  LOG_SENSOR("  ", "Temperature Reference", this->temperature_sensor_);
  if ((this->temperature_sensor_ != nullptr) && (this->temperature_sensor_unit_is_valid() == false)) {
    ESP_LOGCONFIG(TAG, "  TEMPERATURE SENSOR: INVALID UNIT '%s' (must be °C or °F)",
        this->temperature_sensor_->get_unit_of_measurement_ref().c_str());
  }
  LOG_SENSOR("  ", "Humidity Reference", this->humidity_sensor_);
  if ((this->humidity_sensor_ != nullptr) && (this->humidity_sensor_->get_unit_of_measurement_ref() != "%")) {
    ESP_LOGCONFIG(TAG, "  HUMIDITY SENSOR: INVALID UNIT '%s' (must be %%)",
        this->humidity_sensor_->get_unit_of_measurement_ref().c_str());
  }
  LOG_UPDATE_INTERVAL(this);
  for (const climate::ClimateMode mode : {climate::CLIMATE_MODE_HEAT_COOL, climate::CLIMATE_MODE_COOL, climate::CLIMATE_MODE_HEAT}) {
    if (const auto * const params = this->setpoint_params.get(mode)) {
      ESP_LOGCONFIG(TAG, "  %s parameters\n"
                         "    Unit setpoint range: %.1f-%.1f\n"
                         "    User offset: %+.1f",
          LOG_STR_ARG(climate::climate_mode_to_string(mode)), params->min.f_degc(), params->max.f_degc(), params->offset.f_degc());
    }
  }
  this->dump_traits_(TAG);
}

/**
 * ESPHome climate control call handler.
 *
 * Reconciles internal state with contained arguments.
 * Commands any resulting changes to the unit.
 * Publishes any resulting changes to Home Assistant.
 */
void DaikinS21Climate::control(const climate::ClimateCall &call) {
  DaikinS21ClimateChanges changes{ false, true }; // always publish commanded settings to Home Assistant
  bool mode_changed{};

  // DaikinClimateSettings changes
  if (call.get_mode().has_value() && (this->mode != call.get_mode().value())) {
    this->mode = call.get_mode().value();
    mode_changed = true;
    changes.internal = true;
  }

  if ((call.get_fan_mode().has_value() && this->set_fan_mode_(call.get_fan_mode().value())) ||
      (call.has_custom_fan_mode() && this->set_custom_fan_mode_(call.get_custom_fan_mode()))) {
    changes.internal = true;
  }

  if (this->mode == climate::CLIMATE_MODE_DRY) {
    if (this->set_daikin_preset(DaikinPresetSarara)) {
      changes.internal = true; // ignore any commanded preset if in dry mode, DaikinPresetSarara forced on if not already
    }
  } else if ((call.get_preset().has_value() && this->set_preset_(call.get_preset().value())) ||
             (call.has_custom_preset() && this->set_custom_preset_(call.get_custom_preset()))) {
    changes.internal = true;
  }

  // Select target and unit setpoints based on mode
  // Ignore commanded setpoint when not in a finite setpoint mode, use the special value
  if ((this->mode == climate::CLIMATE_MODE_OFF) || (this->mode == climate::CLIMATE_MODE_FAN_ONLY)) {
    changes |= this->synchronize_special_setpoint(SETPOINT_OFF);
  } else if ((this->mode == climate::CLIMATE_MODE_HEAT) && (this->get_daikin_preset() == DaikinPresetUruru)) {
    changes |= this->synchronize_special_setpoint(SETPOINT_HUMIDIFY);
  } else if (this->mode == climate::CLIMATE_MODE_DRY) {
    changes |= this->synchronize_special_setpoint(SETPOINT_DRY);
  } else if (auto * const mode_params = this->setpoint_params.get(this->mode)) {
    // Finite setpoint mode, see if there's a target or setpoint change

    // Determine a new target temperature
    const DaikinC10 prev_target{this->target_temperature};
    DaikinC10 new_target{prev_target};  // Assume it isn't being changed
    if (call.get_target_temperature().has_value()) {
      new_target = call.get_target_temperature().value(); // New target provided by call
    } else if (mode_changed) {
      const auto saved_target = mode_params->load_target();
      if (saved_target.is_valid_setpoint()) {
        new_target = saved_target;  // Use the saved target if a change to finite setpoint mode
      }
    }
    const bool target_changed = (prev_target != new_target);

    // Save and use the new target if it changed
    if (target_changed) {
      mode_params->save_target(new_target);
      this->target_temperature = new_target.f_degc();
    }

    // Check for unit setpoint change if mode or target changing
    if ((mode_changed || target_changed) &&
        std::isfinite(this->target_temperature) &&
        this->calc_unit_setpoint(*mode_params, this->get_current_temperature())) {
      changes.internal = true;
    }
  }

  // climate::ClimateSwingMode changes
  if (call.get_swing_mode().has_value() && (this->swing_mode != call.get_swing_mode().value())) {
    this->swing_mode = call.get_swing_mode().value();
    this->get_parent()->set_swing_mode(this->swing_mode);
  }

  // Handle any changes
  this->handle_climate_changes(changes);
}

void DaikinS21Climate::set_offset_interval(const uint32_t offset_interval) {
  // start offset recalculation timer if necessary
  this->freerun_offset = (offset_interval == SCHEDULER_DONT_RUN);
  if (this->freerun_offset == false) {
    this->set_interval(TIMER_ID_OFFSET, offset_interval, [this](){ this->check_offset = true; });
  }
}

/**
 * Override supported modes
 *
 * @note Modifies traits, call during setup only
 */
void DaikinS21Climate::set_supported_modes(const climate::ClimateModeMask modes) {
  this->traits_.set_supported_modes(modes);
}

/**
 * Override supported swing modes
 *
 * @note Modifies traits, call during setup only
 */
void DaikinS21Climate::set_supported_swing_modes(const climate::ClimateSwingModeMask swing_modes) {
  this->traits_.set_supported_swing_modes(swing_modes);
  this->get_parent()->request_readout(ReadoutSwingHumidty);
}

/**
 * Set the humidity sensor used to report the climate humidity.
 *
 * @note Modifies traits, call during setup only
 */
void DaikinS21Climate::set_humidity_reference_sensor(sensor::Sensor * const sensor) {
  this->traits_.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_HUMIDITY);
  this->humidity_sensor_ = sensor;
}

/**
 * Enable support for presets, control over special humidity modes.
 *
 * @note Modifies traits, call during setup only
 */
void DaikinS21Climate::set_enable_presets(const bool enable) {
  if (enable) {
    this->traits_.set_supported_presets({climate::CLIMATE_PRESET_NONE});
    this->set_supported_custom_presets({
        daikin_preset_strings[DaikinPresetUruru],
        daikin_preset_strings[DaikinPresetSarara],
    });
  }
}

/**
 * Set finite setpoint parameters for a given mode.
 */
void DaikinS21Climate::set_setpoint_mode_config(const climate::ClimateMode mode, const DaikinC10 offset, const DaikinC10 min, const DaikinC10 max) {
  if (auto * const mode_params = this->setpoint_params.get(mode)) {
    mode_params->offset = offset;
    mode_params->min = min;
    mode_params->max = max;
  }
}

/**
 * Check if the temperature sensor and unit are valid
 */
bool DaikinS21Climate::temperature_sensor_unit_is_valid() {
  if (this->temperature_sensor_ != nullptr) {
    const auto u = this->temperature_sensor_->get_unit_of_measurement_ref();
    return (u == "°C") || (u == "°F");
  }
  return false;
}

/**
 * Get the current temperature, either from the external reference sensor or the Daikin unit.
 */
DaikinC10 DaikinS21Climate::get_current_temperature() {
  if (this->temperature_sensor_unit_is_valid() && this->temperature_sensor_->has_state()) {
    const auto temp = this->temperature_sensor_->get_state();
    if (std::isfinite(temp)) {
      if (this->temperature_sensor_->get_unit_of_measurement_ref() == "°F") {
        return fahrenheit_to_celsius(temp);
      } else {
        return temp;
      }
    }
  }
  return this->get_parent()->get_temp_inside();
}

/**
 * Determine the unit setpoint value based on the current temperature and target temperature for a given setpoint mode.
 *
 * Applies offsets from the external reference sensor and user correction if present.
 *
 * @pre target_temperature is set
 *
 * @param mode_params the setpoint mode parameters to use
 * @param current_temperature the current measured external temperature
 * @return true if the setpoint changed, false otherwise
 */
bool DaikinS21Climate::calc_unit_setpoint(const DaikinSetpointMode& mode_params, const DaikinC10 current_temperature) {
  // Find the difference between the unit and reference sensor (0 if the same sensor)
  const auto unit_temperature = this->get_parent()->get_temp_inside();
  const auto sensor_offset = unit_temperature - current_temperature;

  // Find the ideal unit setpoint by applying the sensor and user correction offsets
  auto new_unit_setpoint = static_cast<DaikinC10>(this->target_temperature) + sensor_offset + mode_params.offset;

  // Round to Daikin's internal setpoint resolution
  if (this->setpoint_dither == false) {
    // No dither: round to the nearest step. Truncation alone would bias the command
    // down by up to a full step, which compounds with units that already regulate
    // below their commanded setpoint.
    new_unit_setpoint = new_unit_setpoint + (this->setpoint_step / 2);
  } else if (new_unit_setpoint < unit_temperature) {
    // commanding the unit lower, round down
  } else if (new_unit_setpoint > unit_temperature) {
    // commanding the unit higher, round up by adding almost a full step
    new_unit_setpoint = new_unit_setpoint + (this->setpoint_step - 1);
  } else {
    // no difference, no rounding necessary
  }
  new_unit_setpoint = (new_unit_setpoint / this->setpoint_step) * this->setpoint_step;  // complete round by truncating fractional component of step

  // Ensure it's valid for the unit's current mode.
  // Daikin will clamp internally with a slightly out of range value, but it's faster for the UI to do it here without waiting for comms
  // Also, when large offsets are used, the value can be so far out of range it will be NAK'd
  new_unit_setpoint = std::clamp(new_unit_setpoint, mode_params.min, mode_params.max);

  const bool unit_setpoint_changed = (this->unit_setpoint != new_unit_setpoint);
  if (unit_setpoint_changed) {
    // Log results if changing
    ESP_LOGI(TAG, "Unit setpoint recalculated: %.1f -> %.1f%+.1f%+.1f = %.1f",
        this->unit_setpoint.f_degc(), this->target_temperature, sensor_offset.f_degc(), mode_params.offset.f_degc(), new_unit_setpoint.f_degc());
    this->unit_setpoint = new_unit_setpoint;
  }
  return unit_setpoint_changed;
}

/**
 * Get the current humidity value from the optional sensor
 */
float DaikinS21Climate::get_current_humidity() const {
  if ((this->humidity_sensor_ != nullptr) &&
      (this->humidity_sensor_->get_unit_of_measurement_ref() == "%")) {
    return this->humidity_sensor_->get_state(); // NAN state is fine
  }
  return NAN;
}

DaikinFanMode DaikinS21Climate::get_daikin_fan_mode() const {
  if (this->fan_mode.has_value()) {
    if (this->fan_mode.value() == climate::CLIMATE_FAN_QUIET) {
      return DaikinFanSilent;
    }
    return DaikinFanAuto;
  }
  return stringref_to_daikin_fan_mode(this->get_custom_fan_mode());
}

bool DaikinS21Climate::set_daikin_fan_mode(const DaikinFanMode fan) {
  if (fan == DaikinFanAuto) {
    return this->set_fan_mode_(climate::CLIMATE_FAN_AUTO);
  }
  if (fan == DaikinFanSilent) {
    return this->set_fan_mode_(climate::CLIMATE_FAN_QUIET);
  }
  return this->set_custom_fan_mode_(daikin_fan_mode_to_cstr(fan));
}

DaikinPreset DaikinS21Climate::get_daikin_preset() const {
  if (this->preset.has_value()) {
    return DaikinPresetNone;  // only one standard preset supported
  }
  return stringref_to_daikin_preset(this->get_custom_preset());
}

bool DaikinS21Climate::set_daikin_preset(const DaikinPreset preset) {
  if (preset == DaikinPresetNone) {
    return this->set_preset_(climate::CLIMATE_PRESET_NONE);
  }
  return this->set_custom_preset_(daikin_preset_strings[preset]);
}

/**
 * Synchronize component state changes to the Daikin unit and Home Assistant UI.
 *
 * Converts component state to DaikinClimateSettings and forwards to DaikinS21 component to apply.
 * Publishs component state to Home Assistant.
 */
void DaikinS21Climate::handle_climate_changes(const DaikinS21ClimateChanges changes) {
  if (changes.internal) {
    this->get_parent()->set_climate_settings({this->mode, this->get_daikin_fan_mode(), this->unit_setpoint});
  }
  if (changes.external) {
    this->publish_state();
  }
}

/**
 * Get the finite setpoint parameters associated with the mode, nullptr if not a setpoint mode.
 */
DaikinSetpointMode* DaikinS21Climate::SetpointModeParams::get(const climate::ClimateMode mode) {
  switch (mode) {
    case climate::CLIMATE_MODE_COOL:
      return &this->cool;
    case climate::CLIMATE_MODE_HEAT:
      return &this->heat;
    case climate::CLIMATE_MODE_HEAT_COOL:
      return &this->heat_cool;
    default:
      return nullptr;
  }
}

} // namespace esphome::daikin_s21
