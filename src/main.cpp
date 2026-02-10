#include "driver/i2c_master.h"
#include "driver/i2c_types.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "soc/gpio_num.h"
#include <cstdint>
#include <stdio.h>
#include <string>

// i2c settings
#define I2C_MASTER_SCL_IO GPIO_NUM_9
#define I2C_MASTER_SDA_IO GPIO_NUM_8
#define I2C_MASTER_NUM 0
#define I2C_MASTER_FREQ_HZ 100000

// uart settings
#define UART_PORT UART_NUM_1
#define TXD_PIN 4 // RX
#define RXD_PIN 5 // TX
#define BAUD_RATE 9600

static const char *MAIN_TAG = "MAIN";

struct SensorData {
  float temperature = -1000;
  float humidity = -1000;
  int co2 = -1000;
};

class ISensor {
public:
  SensorData data;
};

static void i2c_master_bus_init(i2c_master_bus_handle_t *bus_handle) {
  i2c_master_bus_config_t bus_config = {};
  bus_config.i2c_port = I2C_MASTER_NUM;
  bus_config.sda_io_num = I2C_MASTER_SDA_IO;
  bus_config.scl_io_num = I2C_MASTER_SCL_IO;
  bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
  bus_config.glitch_ignore_cnt = 7;
  bus_config.flags.enable_internal_pullup = 1; // true
  ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, bus_handle));
}

class sht_4x_class : public ISensor {
private:
  static constexpr const char *TAG = "sht_4x";

  static constexpr uint8_t SHT4X_ADDR = 0x44;
  static constexpr uint8_t SHT4X_HIGH_PRECISION_MEASURE = 0xFD;
  static constexpr uint8_t SHT4X_MEDIUM_PRECISION_MEASURE = 0xF6;
  static constexpr uint8_t SHT4X_LOW_PRECISION_MEASURE = 0xE0;
  static constexpr uint8_t SHT4X_READ_SERIAL_NUM = 0x89;
  static constexpr uint8_t SHT4X_SOFT_RESET = 0x94;
  static constexpr uint8_t SHT4X_HEATER_1S_200mW = 0x39;
  static constexpr uint8_t SHT4X_HEATER_01S_200mW = 0x32;
  static constexpr uint8_t SHT4X_HEATER_1S_110mW = 0x2F;
  static constexpr uint8_t SHT4X_HEATER_01S_110mW = 0x24;
  static constexpr uint8_t SHT4X_HEATER_1S_20mW = 0x1E;
  static constexpr uint8_t SHT4X_HEATER_01S_20mW = 0x15;

  i2c_master_dev_handle_t dev_handle;

public:
  sht_4x_class(i2c_master_bus_handle_t bus_handle) {
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SHT4X_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle));
  }

  bool read_measurements() {
    uint8_t cmd = SHT4X_HIGH_PRECISION_MEASURE;
    esp_err_t err = i2c_master_transmit(dev_handle, &cmd, 1, -1);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Failed to send command");
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(12));

    uint8_t buffer[6];
    err = i2c_master_receive(dev_handle, buffer, sizeof(buffer), -1);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "failed to receive");
      return false;
    }

    uint16_t t_raw = (buffer[0] << 8) | buffer[1];
    data.temperature = -45.0f + 175.0f * ((float)t_raw / 65535.0f);

    uint16_t h_raw = (buffer[3] << 8) | buffer[4];
    data.humidity = -6.0f + 125.0f * ((float)h_raw / 65535.0f);

    if (data.humidity < 0)
      data.humidity = 0;
    if (data.humidity > 100)
      data.humidity = 100;

    return true;
  }
};

extern "C" void app_main(void) {

  i2c_master_bus_handle_t bus_handle;
  i2c_master_bus_init(&bus_handle);
  sht_4x_class sht_4x(bus_handle);

  while (true) {
    if (sht_4x.read_measurements()) {
      ESP_LOGI(MAIN_TAG, "Temp: %.2f C, Hum: %.2f %%", sht_4x.data.temperature,
               sht_4x.data.humidity);
    } else {
      ESP_LOGE(MAIN_TAG, "Sensor read error");
    }

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}
