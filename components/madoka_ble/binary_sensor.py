"""ESPHome binary_sensor platform for Madoka BLE — filter alert, pairing diagnostics."""
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.const import (
    CONF_ID,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_PROBLEM,
    ENTITY_CATEGORY_DIAGNOSTIC,
)
from . import madoka_ble_ns, MadokaBLE

CONF_MADOKA_BLE_ID = "madoka_ble_id"
CONF_FILTER_ALERT = "filter_alert"
CONF_PAIRING_REQUIRED = "pairing_required"
CONF_CONNECTED = "connected"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MADOKA_BLE_ID): cv.use_id(MadokaBLE),
        cv.Optional(CONF_FILTER_ALERT): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM,
        ),
        # On while the thermostat panel waits for "accept pairing".
        cv.Optional(CONF_PAIRING_REQUIRED): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:bluetooth-off",
        ),
        # On while the BLE link to the thermostat is up and usable.
        cv.Optional(CONF_CONNECTED): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MADOKA_BLE_ID])

    if CONF_FILTER_ALERT in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_FILTER_ALERT])
        cg.add(parent.set_filter_alert_sensor(sens))

    if CONF_PAIRING_REQUIRED in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_PAIRING_REQUIRED])
        cg.add(parent.set_pairing_required_sensor(sens))

    if CONF_CONNECTED in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_CONNECTED])
        cg.add(parent.set_connected_sensor(sens))
