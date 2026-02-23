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
#include <cstring>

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
  float mc_1p0; // Mass Concentration PM1.0
  float mc_2p5; // PM2.5
  float mc_4p0; // PM4.0
  float mc_10p0; // PM10
  float nc_0p5; // Number Concentration
  float nc_1p0;
  float nc_2p5;
  float nc_4p0;
  float nc_10p0;
  float typical_particle_size;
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

class sps30 : public ISensor {
private:
  static constexpr const char *TAG = "sps30";

  static constexpr uint8_t SPS_30_ADDR = 0x69;
  static constexpr uint8_t SPS_30_START_MEASURMENT[2] = {0x00, 0x10};
  static constexpr uint8_t SPS_30_STOP_MEASURMENT[2] = {0x01, 0x04};
  static constexpr uint8_t SPS_30_READ_DATA_READY_FLAG[2] = {0x02, 0x02};
  static constexpr uint8_t SPS_30_READ_MEASURED[2] = {0x03, 0x00};
  static constexpr uint8_t SPS_30_SLEEP[2] = {0x10, 0x01};
  static constexpr uint8_t SPS_30_WAKE_UP[2] = {0x11, 0x03};
  static constexpr uint8_t SPS_30_FAN_CLEAN[2] = {0x56, 0x07};
  static constexpr uint8_t SPS_30_READ_WRITE_AUTO_CLEAN_INTERVAL[2] = {0x80, 0x04};
  static constexpr uint8_t SPS_30_READ_PRODUCT_TYPE[2] = {0xD0, 0x02};
  static constexpr uint8_t SPS_30_READ_SERIAL_NUM[2] = {0xD0, 0x33};
  static constexpr uint8_t SPS_30_READ_VERSION[2] = {0xD1, 0x00};
  static constexpr uint8_t SPS_30_READ_STATUS[2] = {0xD2, 0x06};
  static constexpr uint8_t SPS_30_CLEAR_STATUS[2] = {0xD2, 0x10};
  static constexpr uint8_t SPS_30_RESET[2] = {0xD3, 0x04};

  i2c_master_dev_handle_t dev_handle;

  uint8_t calc_crc(const uint8_t data[2]) { // checksums calc, because sps30 not receive data without that
        uint8_t crc = 0xFF;
        for (int i = 0; i < 2; i++) {
            crc ^= data[i];
            for (uint8_t bit = 8; bit > 0; --bit) {
                if (crc & 0x80)
                    crc = (crc << 1) ^ 0x31;
                else
                    crc = (crc << 1);
            }
        }
        return crc;
  };

  uint8_t calc_crc(uint8_t data[2]) {
        uint8_t crc = 0xFF;
        for (int i = 0; i < 2; i++) {
            crc ^= data[i];
            for (uint8_t bit = 8; bit > 0; --bit) {
                if (crc & 0x80)
                    crc = (crc << 1) ^ 0x31;
                else
                    crc = (crc << 1);
            }
        }
        return crc;
  };


public:
  sps30(i2c_master_bus_handle_t bus_handle) {
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SPS_30_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle));
  }

  bool start_fan() {

    uint8_t args[2] = {0x03, 0x00};
    uint8_t crc = calc_crc(args);

        // [CMD_MSB, CMD_LSB, ARG_MSB, ARG_LSB, CRC]
    uint8_t packet[] = {0x00, 0x10, args[0], args[1], crc}; // start measurement with float data arg
    esp_err_t err = i2c_master_transmit(dev_handle, packet, sizeof(packet), -1);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Failed to send command");
      return false;
    }
    return true;
  }


  bool stop_fan() {
 
    esp_err_t err = i2c_master_transmit(dev_handle, SPS_30_STOP_MEASURMENT, sizeof(SPS_30_STOP_MEASURMENT), -1); // stop measurement (fan off)
     if (err != ESP_OK) {
      ESP_LOGE(TAG, "Failed to send command");
      return false;
     }
     return true;
  }


  bool read_measurements() {

    esp_err_t err = i2c_master_transmit(dev_handle, SPS_30_READ_MEASURED, sizeof(SPS_30_READ_MEASURED), -1); //read measurement
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Failed to send command");
      return false;
    }

    uint8_t buffer[60]; // 10 values { first piece + second piece + crc }
    err = i2c_master_receive(dev_handle, buffer, sizeof(buffer), -1); // receive data into buffer
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "failed to receive");
      return false;
    }

    float values[10];
    for (int i = 0; i < 10; i++) {
      uint8_t *ptr = &buffer[6 * i];
      
      // check first CRC
      uint8_t check1[2] = {ptr[0], ptr[1]};
      if (calc_crc(check1) != ptr[2]) {
        ESP_LOGE(TAG, "CRC1 error at index %d", i);
      }
      
      // check second CRC
      uint8_t check2[2] = {ptr[3], ptr[4]};
      if (calc_crc(check2) != ptr[5]) {
        ESP_LOGE(TAG, "CRC2 error at index %d", i);
      }
    
      uint32_t raw_int = ((uint32_t)ptr[0] << 24) |
                         ((uint32_t)ptr[1] << 16) |
                         ((uint32_t)ptr[3] << 8)  |
                         ((uint32_t)ptr[4]);
                         
      // copy bits to float values
      memcpy(&values[i], &raw_int, sizeof(float));
    }
    
    data.mc_1p0 = values[0];
    data.mc_2p5 = values[1];
    data.mc_4p0 = values[2];
    data.mc_10p0 = values[3];
    data.nc_0p5 = values[4];
    data.nc_1p0 = values[5];
    data.nc_2p5 = values[6];
    data.nc_4p0 = values[7];
    data.nc_10p0 = values[8];
    data.typical_particle_size = values[9];
    return true;
  }
};

extern "C" void app_main(void) {

  i2c_master_bus_handle_t bus_handle;
  i2c_master_bus_init(&bus_handle);
  sht_4x_class sht_4x(bus_handle);
  sps30 sps30(bus_handle);
  sps30.start_fan();
  vTaskDelay(pdMS_TO_TICKS(2000));
  while (true) {
    if (sht_4x.read_measurements()) {
      ESP_LOGI(MAIN_TAG, "Temp: %.2f C\t Hum: %.2f %%", sht_4x.data.temperature,
               sht_4x.data.humidity);
    } else {
      ESP_LOGE(MAIN_TAG, "Sensor read error");
    }

    if (sps30.read_measurements()) {
      ESP_LOGI(MAIN_TAG, "PM1.0: %.4f[μg/m³]\t PM2.5: %.4f[μg/m³]\t PM4.0: %.4f[μg/m³]\t PM10.0: %.4f[μg/m³]", 
              sps30.data.mc_1p0, sps30.data.mc_2p5, sps30.data.mc_4p0, sps30.data.mc_10p0);
      ESP_LOGI(MAIN_TAG, "PM0.5: %.4f[#/cm³]\t PM1.0: %.4f[#/cm³]\t PM2.5: %.4f[#/cm³]\t PM4.0: %.4f[#/cm³]",
              sps30.data.nc_0p5, sps30.data.nc_1p0, sps30.data.nc_2p5, sps30.data.nc_4p0);
      ESP_LOGI(MAIN_TAG, "PM10.0: %.4f[#/cm³]\t Typical Particle Size: %.4f[μm]", sps30.data.nc_10p0, sps30.data.typical_particle_size);
    } else {
      ESP_LOGE(MAIN_TAG, "SPS30 read error");
    }

    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}
