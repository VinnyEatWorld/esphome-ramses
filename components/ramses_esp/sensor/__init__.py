import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    CONF_ID,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_SECOND,
)

from .. import CONF_RAMSES_ESP_ID, RamsesESPComponent, ramses_esp_ns

DEPENDENCIES = ["ramses_esp"]

RamsesDiagnosticSensor = ramses_esp_ns.class_(
    "RamsesDiagnosticSensor", sensor.Sensor
)

CONF_TYPE = "type"
SENSOR_TYPES = {
    "uart_rx_bytes": {
        "setter": "set_uart_rx_bytes_sensor",
        "unit": "B",
        "state_class": STATE_CLASS_TOTAL_INCREASING,
        "icon": "mdi:counter",
    },
    "uart_last_byte_age": {
        "setter": "set_uart_last_byte_age_sensor",
        "unit": UNIT_SECOND,
        "state_class": STATE_CLASS_MEASUREMENT,
        "icon": "mdi:clock-outline",
    },
    "last_valid_frame_age": {
        "setter": "set_last_valid_frame_age_sensor",
        "unit": UNIT_SECOND,
        "state_class": STATE_CLASS_MEASUREMENT,
        "icon": "mdi:check-network-outline",
    },
}

def _sensor_schema(sensor_type):
    settings = SENSOR_TYPES[sensor_type]
    return sensor.sensor_schema(
        RamsesDiagnosticSensor,
        accuracy_decimals=0,
        unit_of_measurement=settings["unit"],
        state_class=settings["state_class"],
        icon=settings["icon"],
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ).extend(
        {
            cv.GenerateID(CONF_RAMSES_ESP_ID): cv.use_id(RamsesESPComponent),
        }
    )


CONFIG_SCHEMA = cv.typed_schema(
    {sensor_type: _sensor_schema(sensor_type) for sensor_type in SENSOR_TYPES},
    key=CONF_TYPE,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await sensor.register_sensor(var, config)

    hub = await cg.get_variable(config[CONF_RAMSES_ESP_ID])
    cg.add(getattr(hub, SENSOR_TYPES[config[CONF_TYPE]]["setter"])(var))
