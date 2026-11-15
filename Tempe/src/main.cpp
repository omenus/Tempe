#include <Arduino.h>
#include "ant_node.h"
#include <OneWire.h>
#include <DallasTemperature.h>
#include <math.h>

#define TIME_TO_SLEEP 1000

// GPIO where the DS18B20 is connected to
const int oneWireBus = 4; 
// Setup a oneWire instance to communicate with any OneWire devices
OneWire oneWire(oneWireBus);
// Pass our oneWire reference to Dallas Temperature sensor 
DallasTemperature sensors(&oneWire);

static constexpr uint8_t ANTPLUS_DEVTYPE_ENVIRONMENT = 25;
static constexpr uint16_t ANTPLUS_PERIOD_ENVIRONMENT = 32768; /* 1 Hz */
static constexpr uint16_t DEVICE_NUMBER = 0x3042;
static constexpr uint32_t SERIAL_NUMBER = DEVICE_NUMBER;

static constexpr uint16_t MANUFACTURER_ID = 31;
static constexpr uint16_t MODEL_NUMBER = 7788;
static constexpr uint8_t SOFTWARE_REVISION_MAJOR = 1;
static constexpr uint8_t SOFTWARE_REVISION_SUPPLEMENTAL = 1; /* Page 81 has no separate patch field. */
/* TX-only radio cannot answer page requests; repeat metadata in each 6-frame cycle. */
static constexpr uint32_t COMMON_PAGE_INTERVAL = 6;
static constexpr uint32_t BROADCAST_INTERVAL_MS = 3000;
static constexpr uint16_t BATTERY_VOLTAGE_MV = 4000;
static int16_t MIN_TEMPERATURE_DECI_C;
static int16_t MAX_TEMPERATURE_DECI_C;

static int16_t TEMPERATURE_CENTI_C;
static bool temperature_range_initialized;
static bool temperature_valid;
static ant_node_t node;
static uint32_t last_broadcast_ms;
static uint32_t broadcast_count;
static uint8_t event_count;
static bool transmitter_ready;

static constexpr uint32_t TEMPERATURE_READ_INTERVAL_MS = 2000;
static uint32_t last_temperature_read_ms = 0;
const unsigned long retryIntervalMs = 1000;
unsigned long lastRetryMs = 0;


static void make_capability_page(uint8_t page[8])
{
    page[0] = 0x00;
    page[1] = 0xFF;
    page[2] = 0xFF;
    page[3] = 0x00; /* 1 Hz; UTC and local time are unsupported. */
    page[4] = 0x03; /* Pages 0 and 1 are supported. */
    page[5] = 0x00;
    page[6] = 0x00;
    page[7] = 0x00;
}

static void make_temperature_page(uint8_t count, uint8_t page[8])
{
    const uint16_t min_temperature = static_cast<uint16_t>(MIN_TEMPERATURE_DECI_C) & 0x0FFF;
    const uint16_t max_temperature = static_cast<uint16_t>(MAX_TEMPERATURE_DECI_C) & 0x0FFF;
    const uint16_t temperature = static_cast<uint16_t>(TEMPERATURE_CENTI_C);

    page[0] = 0x01;
    page[1] = 0xFF;
    page[2] = count;
    page[3] = static_cast<uint8_t>(min_temperature & 0xFF);
    page[4] = static_cast<uint8_t>(((min_temperature >> 8) & 0x0F) << 4
        | (max_temperature & 0x0F));
    page[5] = static_cast<uint8_t>((max_temperature >> 4) & 0xFF);
    page[6] = static_cast<uint8_t>(temperature & 0xFF);
    page[7] = static_cast<uint8_t>(temperature >> 8);
}

static void make_battery_page(uint8_t page[8])
{
    const uint8_t coarse_voltage = (uint8_t)(BATTERY_VOLTAGE_MV / 1000);
    const uint8_t fractional_voltage = (uint8_t)(
        ((BATTERY_VOLTAGE_MV % 1000) * 256 + 500) / 1000);

    page[0] = 0x52;
    page[1] = 0xFF;
    page[2] = 0x00; /* One battery, identifier 0. */
    page[3] = 0x00; /* Cumulative operating time: 0, in 16-second units. */
    page[4] = 0x00;
    page[5] = 0x00;
    page[6] = fractional_voltage;
    page[7] = (uint8_t)(coarse_voltage | (2u << 4)); /* Good battery status. */
}

static void make_manufacturer_page(uint8_t page[8])
{
    page[0] = 0x50;
    page[1] = 0xFF;
    page[2] = 0xFF;
    page[3] = 0x00;
    page[4] = (uint8_t)(MANUFACTURER_ID & 0xFF);
    page[5] = (uint8_t)(MANUFACTURER_ID >> 8);
    page[6] = (uint8_t)(MODEL_NUMBER & 0xFF);
    page[7] = (uint8_t)(MODEL_NUMBER >> 8);
}

static void make_product_page(uint8_t page[8])
{
    page[0] = 0x51;
    page[1] = 0xFF;
    page[2] = SOFTWARE_REVISION_SUPPLEMENTAL;
    page[3] = SOFTWARE_REVISION_MAJOR;
    page[4] = (uint8_t)(SERIAL_NUMBER & 0xFF);
    page[5] = (uint8_t)(SERIAL_NUMBER >> 8);
    page[6] = (uint8_t)(SERIAL_NUMBER >> 16);
    page[7] = (uint8_t)(SERIAL_NUMBER >> 24);
}

float prev_temperature = 0.0f;
static void read_temperature()
{
    sensors.requestTemperatures();
    const float temperatureC = sensors.getTempCByIndex(0);
    Serial.print(temperatureC);
    Serial.println("ºC");
    if (temperatureC != DEVICE_DISCONNECTED_C) {
        if (fabs(temperatureC - prev_temperature) >= 0.1f) {
            prev_temperature = temperatureC;
        } else {
            temperature_valid = false;
            return; // Skip updating if the change is less than 0.1ºC
        }
        TEMPERATURE_CENTI_C = static_cast<int16_t>(lroundf(temperatureC * 100.0f));
        const int16_t temperatureDeciC = static_cast<int16_t>(lroundf(temperatureC * 10.0f));
        temperature_valid = true;

        if (!temperature_range_initialized) {
            MIN_TEMPERATURE_DECI_C = temperatureDeciC;
            MAX_TEMPERATURE_DECI_C = temperatureDeciC;
            temperature_range_initialized = true;
        } else {
            if (temperatureDeciC < MIN_TEMPERATURE_DECI_C)
                MIN_TEMPERATURE_DECI_C = temperatureDeciC;
            if (temperatureDeciC > MAX_TEMPERATURE_DECI_C)
                MAX_TEMPERATURE_DECI_C = temperatureDeciC;
        }
    } else {
        Serial.println("Error: Could not read temperature data");
    }
}

static void get_cpu_temperature()
{
    float temp_core = temperatureRead();
    if (temp_core > 0.0f) {
        Serial.printf("CPU temperature: %.2f ºC\n", temp_core);
    } else {
        Serial.println("Error: Could not read CPU temperature");
    }
}


void setup()
{
    setCpuFrequencyMhz(80);

    Serial.begin(115200);
    delay(1000);
    Serial.println("ESP32-C3 ANT+ temperature transmitter");
    
    ant_node_config_t cfg = {};
    ant_espphy_status_t status = ant_node_start(&node, &cfg);
    if (status != ANT_ESPPHY_OK) {
        Serial.printf("ant_node_start failed: %s\n", ant_espphy_status_str(status));
        return;
    }

    uint8_t response = ant_node_open_antplus_master(
        &node, 0, DEVICE_NUMBER, ANTPLUS_DEVTYPE_ENVIRONMENT, 0,
        ANTPLUS_PERIOD_ENVIRONMENT);
    if (response != ANT_RESPONSE_NO_ERROR) {
        Serial.printf("Failed to open ANT+ Environment channel: 0x%02x\n", response);
        ant_node_stop(&node);
        return;
    }

    transmitter_ready = true;
    sensors.begin();
    Serial.println("ANT+ Environment: 33.00 C, battery 4.00 V, manufacturer 31, model 7788");
    last_temperature_read_ms = millis();
}

void loop()
{
    const uint32_t now = millis();
    if (!transmitter_ready) {
        if (now - lastRetryMs >= retryIntervalMs) {
            lastRetryMs = now;
            // optional: retry transmitter setup here
        }
        return;
    }



    if ((uint32_t)(now - last_broadcast_ms) < BROADCAST_INTERVAL_MS)
        return;

    last_broadcast_ms = now;

    uint8_t page[8];
    const uint32_t page_in_cycle = broadcast_count % COMMON_PAGE_INTERVAL;
    if (page_in_cycle == 0) {
        make_capability_page(page);
    } else if (page_in_cycle == 1) {
        make_battery_page(page);
    } else if (page_in_cycle == 2) {
        make_manufacturer_page(page);
    } else if (page_in_cycle == 3) {
        make_product_page(page);
    } else {
       // if ((uint32_t)(now - last_temperature_read_ms) >= TEMPERATURE_READ_INTERVAL_MS) {
            last_temperature_read_ms = now;
            read_temperature();
        //}
        if (!temperature_valid) {
            broadcast_count++;
            return;
        }
        make_temperature_page(event_count++, page);
        Serial.printf("ANT temperature broadcast: %d centi-C, range %d..%d deci-C\n",
            TEMPERATURE_CENTI_C, MIN_TEMPERATURE_DECI_C, MAX_TEMPERATURE_DECI_C);
    }

    const uint8_t response = ant_node_send_broadcast(&node, 0, page);
    if (response != ANT_RESPONSE_NO_ERROR)
        Serial.printf("ANT broadcast failed: 0x%02x\n", response);

    Serial.printf("ANT broadcast count: %d\n", broadcast_count);
    broadcast_count++;
}
