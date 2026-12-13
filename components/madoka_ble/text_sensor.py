"""ESPHome text_sensor platform for Madoka BLE — firmware version, pairing status."""
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.const import CONF_ID, ENTITY_CATEGORY_DIAGNOSTIC
from . import madoka_ble_ns, MadokaBLE

CONF_MADOKA_BLE_ID = "madoka_ble_id"
CONF_FIRMWARE_VERSION = "firmware_version"
CONF_PAIRING_STATUS = "pairing_status"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MADOKA_BLE_ID): cv.use_id(MadokaBLE),
        cv.Optional(CONF_FIRMWARE_VERSION): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        # Last pairing event: saved pairing reused, new pairing, rejected, ...
        cv.Optional(CONF_PAIRING_STATUS): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:bluetooth-settings",
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MADOKA_BLE_ID])

    if CONF_FIRMWARE_VERSION in config:
        sens = await text_sensor.new_text_sensor(config[CONF_FIRMWARE_VERSION])
        cg.add(parent.set_firmware_version_sensor(sens))

    if CONF_PAIRING_STATUS in config:
        sens = await text_sensor.new_text_sensor(config[CONF_PAIRING_STATUS])
        cg.add(parent.set_pairing_status_sensor(sens))
