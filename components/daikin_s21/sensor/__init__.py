"""
Sensor component for daikin_s21.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    CONF_ENERGY,
    CONF_HUMIDITY,
    CONF_ID,
    CONF_NEVER,
    CONF_POWER,
    CONF_TARGET_TEMPERATURE,
    CONF_UPDATE_INTERVAL,
    DEVICE_CLASS_ENERGY,
    DEVICE_CLASS_FREQUENCY,
    DEVICE_CLASS_HUMIDITY,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_WIND_DIRECTION,
    ICON_COUNTER,
    ICON_FAN,
    ICON_WATER_PERCENT,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_MEASUREMENT_ANGLE,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_CELSIUS,
    UNIT_DEGREES,
    UNIT_HERTZ,
    UNIT_KILOWATT_HOURS,
    UNIT_PERCENT,
    UNIT_REVOLUTIONS_PER_MINUTE,
    UNIT_WATT,
)

from .. import (
    daikin_s21_ns,
    validate_interval,
    CONF_S21_ID,
    S21_PARENT_SCHEMA,
    ICON_VERTICAL_SWING,
)

DaikinS21Sensor = daikin_s21_ns.class_("DaikinS21Sensor", cg.PollingComponent)

CONF_COIL_TEMP = "coil_temperature"
CONF_DISCHARGE_TEMP = "discharge_temperature"
CONF_EEV_OPENING = "eev_opening"
CONF_OUTDOOR_EXCHANGER_TEMP = "outdoor_exchanger_temperature"
CONF_COMPRESSOR_FREQUENCY = "compressor_frequency"
CONF_ENERGY_COOLING = "energy_cooling"
CONF_ENERGY_HEATING = "energy_heating"
CONF_DEMAND = "demand"
CONF_FAN_SPEED = "fan_speed"
CONF_IR_COUNTER = "ir_counter"
CONF_INSIDE_TEMP = "inside_temperature"
CONF_OUTDOOR_CAPACITY = "outdoor_capacity"
CONF_OUTSIDE_TEMP = "outside_temperature"
CONF_SETPOINT_TEMP = "setpoint_temperature"
CONF_SWING_VERTICAL_ANGLE = "swing_vertical_angle"

TEMPERATURE_SENSOR_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_CELSIUS,
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_TEMPERATURE,
    state_class=STATE_CLASS_MEASUREMENT,
)
ENERGY_SENSOR_SCHEMA = sensor.sensor_schema(
    unit_of_measurement=UNIT_KILOWATT_HOURS,
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_ENERGY,
    state_class=STATE_CLASS_TOTAL_INCREASING,
)

CONFIG_SCHEMA = (
    cv.COMPONENT_SCHEMA
    .extend({cv.GenerateID(): cv.declare_id(DaikinS21Sensor)})
    .extend(cv.polling_component_schema(CONF_NEVER))
    .extend(S21_PARENT_SCHEMA)
    .extend({
        cv.Optional(CONF_UPDATE_INTERVAL): validate_interval,
        cv.Optional(CONF_COIL_TEMP): TEMPERATURE_SENSOR_SCHEMA,
        cv.Optional(CONF_DISCHARGE_TEMP): TEMPERATURE_SENSOR_SCHEMA,
        cv.Optional(CONF_EEV_OPENING): sensor.sensor_schema(
            icon="mdi:valve",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_OUTDOOR_EXCHANGER_TEMP): TEMPERATURE_SENSOR_SCHEMA,
        cv.Optional(CONF_COMPRESSOR_FREQUENCY): sensor.sensor_schema(
            unit_of_measurement=UNIT_HERTZ,
            icon="mdi:pump",
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_FREQUENCY,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_DEMAND): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            icon="mdi:thermometer-chevron-up",
            accuracy_decimals=1,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_ENERGY): ENERGY_SENSOR_SCHEMA,
        cv.Optional(CONF_ENERGY_COOLING): ENERGY_SENSOR_SCHEMA,
        cv.Optional(CONF_ENERGY_HEATING): ENERGY_SENSOR_SCHEMA,
        cv.Optional(CONF_FAN_SPEED): sensor.sensor_schema(
            unit_of_measurement=UNIT_REVOLUTIONS_PER_MINUTE,
            icon=ICON_FAN,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_HUMIDITY): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            icon=ICON_WATER_PERCENT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_HUMIDITY,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_IR_COUNTER): sensor.sensor_schema(
            icon=ICON_COUNTER,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_INSIDE_TEMP): TEMPERATURE_SENSOR_SCHEMA,
        cv.Optional(CONF_OUTDOOR_CAPACITY): sensor.sensor_schema(
            icon="mdi:file-tree",
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_OUTSIDE_TEMP): TEMPERATURE_SENSOR_SCHEMA,
        cv.Optional(CONF_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_SETPOINT_TEMP): TEMPERATURE_SENSOR_SCHEMA,
        cv.Optional(CONF_SWING_VERTICAL_ANGLE): sensor.sensor_schema(
            unit_of_measurement=UNIT_DEGREES,
            icon=ICON_VERTICAL_SWING,
            device_class=DEVICE_CLASS_WIND_DIRECTION,
            state_class=STATE_CLASS_MEASUREMENT_ANGLE,
        ),
        cv.Optional(CONF_TARGET_TEMPERATURE): TEMPERATURE_SENSOR_SCHEMA,
    })
)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await cg.register_parented(var, config[CONF_S21_ID])
    sensors = sensor.sub_sensors(config)
    await sensors(CONF_COIL_TEMP, var.set_temp_coil_sensor)
    await sensors(CONF_DISCHARGE_TEMP, var.set_temp_discharge_sensor)
    await sensors(CONF_EEV_OPENING, var.set_eev_opening_sensor)
    await sensors(CONF_OUTDOOR_EXCHANGER_TEMP, var.set_temp_outdoor_exchanger_sensor)
    await sensors(CONF_COMPRESSOR_FREQUENCY, var.set_compressor_frequency_sensor)
    await sensors(CONF_DEMAND, var.set_demand_sensor)
    await sensors(CONF_ENERGY, var.set_energy_sensor)
    await sensors(CONF_ENERGY_COOLING, var.set_energy_cooling_sensor)
    await sensors(CONF_ENERGY_HEATING, var.set_energy_heating_sensor)
    await sensors(CONF_FAN_SPEED, var.set_fan_speed_sensor)
    await sensors(CONF_HUMIDITY, var.set_humidity_sensor)
    await sensors(CONF_IR_COUNTER, var.set_ir_counter_sensor)
    await sensors(CONF_INSIDE_TEMP, var.set_temp_inside_sensor)
    await sensors(CONF_OUTDOOR_CAPACITY, var.set_outdoor_capacity_sensor)
    await sensors(CONF_OUTSIDE_TEMP, var.set_temp_outside_sensor)
    await sensors(CONF_POWER, var.set_unit_power_sensor)
    await sensors(CONF_SETPOINT_TEMP, var.set_temp_setpoint_sensor)
    await sensors(CONF_SWING_VERTICAL_ANGLE, var.set_swing_vertical_angle_sensor)
    await sensors(CONF_TARGET_TEMPERATURE, var.set_temp_target_sensor)
