#include <limits>
#include "daikin_s21_sensor.h"
#include "../s21.h"

namespace esphome::daikin_s21 {

static const char * const TAG = "daikin_s21.sensor";

void DaikinS21Sensor::setup() {
  // if not overridden, set vertical angle accuracy based on scaling factor
  if ((this->swing_vertical_angle_sensor_ != nullptr) && (this->swing_vertical_angle_sensor_->has_accuracy_decimals() == false)) {
    this->swing_vertical_angle_sensor_->set_accuracy_decimals((this->get_parent()->get_angle_scale() == 10) ? 1 : 0);
  }
  // register for update events from DaikinS21
  if (this->is_free_run()) {
    this->get_parent()->update_callbacks.add([this](){ this->enable_loop_soon_any_context(); });
  }
  this->disable_loop(); // wait for updates
}

/**
 * ESPHome Component loop
 *
 * Deferred work when an update occurs. Use Component::defer if more work items are added.
 *
 * Publishes any state changes to Home Assistant.
 */
void DaikinS21Sensor::loop() {
  this->disable_loop(); // use loop as a oneshot timer

  this->publish_sensors();
}

/**
 * ESPHome PollingComponent loop
 *
 * Publishes sensors on user interval when S21 is ready.
 */
void DaikinS21Sensor::update() {
  if (this->get_parent()->is_ready()) {
    this->publish_sensors();
  }
}

void DaikinS21Sensor::dump_config() {
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("", "Energy", this->energy_sensor_);
  LOG_SENSOR("", "Energy Cooling", this->energy_cooling_sensor_);
  LOG_SENSOR("", "Energy Heating", this->energy_heating_sensor_);
  LOG_SENSOR("", "Temperature Setpoint", this->temp_setpoint_sensor_);
  LOG_SENSOR("", "Temperature Inside", this->temp_inside_sensor_);
  LOG_SENSOR("", "Temperature Target", this->temp_target_sensor_);
  LOG_SENSOR("", "Temperature Outside", this->temp_outside_sensor_);
  LOG_SENSOR("", "Temperature Coil", this->temp_coil_sensor_);
  LOG_SENSOR("", "Temperature Discharge", this->temp_discharge_sensor_);
  LOG_SENSOR("", "Temperature Outdoor Exchanger", this->temp_outdoor_exchanger_sensor_);
  LOG_SENSOR("", "EEV Opening", this->eev_opening_sensor_);
  LOG_SENSOR("", "Fan Speed", this->fan_speed_sensor_);
  LOG_SENSOR("", "Swing Vertical Angle", this->swing_vertical_angle_sensor_);
  LOG_SENSOR("", "Compressor Frequency", this->compressor_frequency_sensor_);
  LOG_SENSOR("", "Humidity", this->humidity_sensor_);
  LOG_SENSOR("", "Demand", this->demand_sensor_);
  LOG_SENSOR("", "IR Counter", this->ir_counter_sensor_);
  LOG_SENSOR("", "Unit Power", this->unit_power_sensor_);
  LOG_SENSOR("", "Outdoor Capacity", this->outdoor_capacity_sensor_);
}

/**
 * Unconditionally publish the sensors
 */
void DaikinS21Sensor::publish_sensors() {
  if (this->energy_sensor_ != nullptr) {
    this->energy_sensor_->publish_state(this->get_parent()->get_energy_consumption_total() / 10.0F);
  }
  if (this->energy_cooling_sensor_ != nullptr) {
    const auto value = this->get_parent()->get_energy_consumption_cooling();
    if (value != std::numeric_limits<uint32_t>::max()) {  // don't publish if invalid
      this->energy_cooling_sensor_->publish_state(this->get_parent()->get_energy_consumption_cooling() / 10.0F);
    }
  }
  if (this->energy_heating_sensor_ != nullptr) {
    const auto value = this->get_parent()->get_energy_consumption_heating();
    if (value != std::numeric_limits<uint32_t>::max()) {  // don't publish if invalid
      this->energy_heating_sensor_->publish_state(this->get_parent()->get_energy_consumption_heating() / 10.0F);
    }
  }
  if (this->temp_setpoint_sensor_ != nullptr) {
    this->temp_setpoint_sensor_->publish_state(this->get_parent()->get_temp_setpoint().f_degc());
  }
  if (this->temp_inside_sensor_ != nullptr) {
    this->temp_inside_sensor_->publish_state(this->get_parent()->get_temp_inside().f_degc());
  }
  if (this->temp_target_sensor_ != nullptr) {
    this->temp_target_sensor_->publish_state(this->get_parent()->get_temp_target().f_degc());
  }
  if (this->temp_outside_sensor_ != nullptr) {
    this->temp_outside_sensor_->publish_state(this->get_parent()->get_temp_outside().f_degc());
  }
  if (this->temp_coil_sensor_ != nullptr) {
    this->temp_coil_sensor_->publish_state(this->get_parent()->get_temp_coil().f_degc());
  }
  if (this->fan_speed_sensor_ != nullptr) {
    this->fan_speed_sensor_->publish_state(this->get_parent()->get_fan_rpm());
  }
  if (this->swing_vertical_angle_sensor_ != nullptr) {
    this->swing_vertical_angle_sensor_->publish_state(this->get_parent()->get_swing_vertical_angle());
  }
  if (this->compressor_frequency_sensor_ != nullptr) {
    this->compressor_frequency_sensor_->publish_state(this->get_parent()->get_compressor_frequency());
  }
  if (this->humidity_sensor_ != nullptr) {
    const auto value = this->get_parent()->get_humidity();
    if (value <= 100) {  // don't publish if invalid
      this->humidity_sensor_->publish_state(value);
    }
  }
  if (this->demand_sensor_ != nullptr) {
    this->demand_sensor_->publish_state(this->get_parent()->get_demand_pull());
  }
  if (this->ir_counter_sensor_ != nullptr) {
    this->ir_counter_sensor_->publish_state(this->get_parent()->get_ir_counter());
  }
  if (this->unit_power_sensor_ != nullptr) {
    this->unit_power_sensor_->publish_state(this->get_parent()->get_unit_power_watts());
  }
  if (this->outdoor_capacity_sensor_ != nullptr) {
    this->outdoor_capacity_sensor_->publish_state(this->get_parent()->get_outdoor_capacity());
  }
  if (this->temp_discharge_sensor_ != nullptr) {
    this->temp_discharge_sensor_->publish_state(this->get_parent()->get_temp_discharge());
  }
  if (this->temp_outdoor_exchanger_sensor_ != nullptr) {
    this->temp_outdoor_exchanger_sensor_->publish_state(this->get_parent()->get_temp_outdoor_exchanger());
  }
  if (this->eev_opening_sensor_ != nullptr) {
    this->eev_opening_sensor_->publish_state(this->get_parent()->get_eev_opening());
  }
}

} // namespace esphome::daikin_s21
