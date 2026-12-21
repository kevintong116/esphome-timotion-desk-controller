#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "esphome/core/defines.h"

#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/cover/cover.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#include "esphome/core/component.h"

#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif

#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif

#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif

#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif

#ifdef USE_ESP32
// https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/bluetooth/esp_gattc.html
#include <esp_gattc_api.h>

namespace esphome {
namespace timotion_desk_controller {

namespace espbt = esphome::esp32_ble_tracker;

using namespace ble_client;

espbt::ESPBTUUID uuid128_from_string(const std::string &value);

enum class ProtocolMode : uint8_t {
  AUTO = 0,
  PROTOCOL_1 = 1,
  PROTOCOL_2 = 2,
};

class TimotionDeskControllerComponent : public Component, public cover::Cover, public BLEClientNode {
 public:
  TimotionDeskControllerComponent() : Component() {}

  float get_setup_priority() const override { return setup_priority::LATE; }
  void setup() override;
  void dump_config() override;
  void loop() override;

  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

  cover::CoverTraits get_traits() override;
  void control(const cover::CoverCall &call) override;

  // Configuration setters
  void set_protocol_mode(ProtocolMode mode) {
    this->protocol_mode_ = mode;
    if (mode == ProtocolMode::PROTOCOL_1) {
      this->protocol_version_ = 10;
    }
  }
  void set_default_min_height_cm(float min_height_cm) {
    this->default_min_height_mm_ = static_cast<uint16_t>(min_height_cm * 10.0f + 0.5f);
  }
  void set_default_max_height_cm(float max_height_cm) {
    this->default_max_height_mm_ = static_cast<uint16_t>(max_height_cm * 10.0f + 0.5f);
  }
  void set_tolerance_mm(uint16_t tolerance_mm) { this->tolerance_mm_ = tolerance_mm; }

  // Public desk control helpers (usable from ESPHome lambdas / buttons / automations)
  void move_to_height_cm(float height_cm);
  void move_to_memory(uint8_t slot);
  void move_to_upper_limit();
  void move_to_lower_limit();
  void stop();
  void set_sensitivity(uint8_t sensitivity);
  void set_auto_movement(bool enable);
  void request_device_settings();
  void request_device_status1();
  void request_device_status2();
  void do_reset();

  // State getters
  uint16_t get_current_height_mm() const { return this->current_height_mm_; }
  uint16_t get_effective_min_height_mm() const;
  uint16_t get_effective_max_height_mm() const;
  uint8_t get_protocol_version() const { return this->protocol_version_; }
  uint8_t get_sensitivity() const { return this->sensitivity_; }
  uint8_t get_battery_level() const { return this->battery_level_; }
  bool is_motor_moving() const { return this->motor_moving_up_ || this->motor_moving_down_; }
  bool is_auto_movement_enabled() const { return this->is_auto_movement_; }
  bool has_error() const { return this->error_flags_ != 0; }

#ifdef USE_SENSOR
  void set_height_sensor(sensor::Sensor *sens) { this->height_sensor_ = sens; }
  void set_min_height_sensor(sensor::Sensor *sens) { this->min_height_sensor_ = sens; }
  void set_max_height_sensor(sensor::Sensor *sens) { this->max_height_sensor_ = sens; }
  void set_battery_sensor(sensor::Sensor *sens) { this->battery_sensor_ = sens; }
  void set_sensitivity_sensor(sensor::Sensor *sens) { this->sensitivity_sensor_ = sens; }
  void set_memory_sensor(uint8_t index, sensor::Sensor *sens) {
    if (index < 4) {
      this->memory_sensors_[index] = sens;
    }
  }
#endif

#ifdef USE_BINARY_SENSOR
  void set_moving_binary_sensor(binary_sensor::BinarySensor *sens) { this->moving_binary_sensor_ = sens; }
  void set_handset_pressing_binary_sensor(binary_sensor::BinarySensor *sens) {
    this->handset_pressing_binary_sensor_ = sens;
  }
  void set_reached_upper_limit_binary_sensor(binary_sensor::BinarySensor *sens) {
    this->reached_upper_limit_binary_sensor_ = sens;
  }
  void set_reached_lower_limit_binary_sensor(binary_sensor::BinarySensor *sens) {
    this->reached_lower_limit_binary_sensor_ = sens;
  }
  void set_error_binary_sensor(binary_sensor::BinarySensor *sens) { this->error_binary_sensor_ = sens; }
  void set_connected_binary_sensor(binary_sensor::BinarySensor *sens) { this->connected_binary_sensor_ = sens; }
#endif

#ifdef USE_NUMBER
  void set_sensitivity_number(number::Number *num) { this->sensitivity_number_ = num; }
  void set_target_height_number(number::Number *num) { this->target_height_number_ = num; }
  void set_target_height_custom_min(bool custom) { this->target_height_custom_min_ = custom; }
  void set_target_height_custom_max(bool custom) { this->target_height_custom_max_ = custom; }
#endif

#ifdef USE_BUTTON
  void set_reset_button(button::Button *btn) { this->reset_button_ = btn; }
#endif

  // Protocol 1 & 2 helpers (public/static for testing)
  static uint8_t compute_p1_checksum(const uint8_t *data, size_t len);
  static bool is_valid_p1_packet(const uint8_t *data, size_t len);
  static uint8_t compute_checksum(const uint8_t *data, size_t len);
  static bool verify_checksum(const uint8_t *data, size_t len);
  static uint16_t decode_u16(uint8_t hi, uint8_t lo, uint8_t protocol_version);
  static void encode_u16(uint16_t value, uint8_t protocol_version, uint8_t &hi, uint8_t &lo);

 protected:
  enum class MoveMode : uint8_t {
    IDLE = 0,
    UP,
    DOWN,
    TARGET_HEIGHT,
    UPPER_LIMIT,
    LOWER_LIMIT,
    RESET,
  };

  // Nordic UART Service (NUS) UUIDs used by TiMOTION TWD1 BLE module
  espbt::ESPBTUUID service_uuid_ = uuid128_from_string("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
  espbt::ESPBTUUID tx_char_uuid_ =
      uuid128_from_string("6e400003-b5a3-f393-e0a9-e50e24dcca9e");  // Desk -> App (notify/read)
  espbt::ESPBTUUID rx_char_uuid_ = uuid128_from_string("6e400002-b5a3-f393-e0a9-e50e24dcca9e");  // App -> Desk (write)

  uint16_t output_handle_{0};
  uint16_t control_handle_{0};
  bool notify_disable_{true};

  // Handshake / RX readiness
  uint8_t handshake_attempts_{0};
  bool rx_received_settings_{false};
  bool rx_received_status1_{false};
  bool rx_received_status2_{false};
  bool has_sync_info_{false};
  bool has_height_{false};

  // Protocol 1/2 device settings & limits (all heights in mm)
  ProtocolMode protocol_mode_{ProtocolMode::AUTO};
  uint8_t protocol_version_{21};  // 10 = v1.0, 20 = v2.0 (7-bit packed), 21 = v2.1 (16-bit big-endian)
  uint8_t motor_quantity_{0};
  uint8_t sensitivity_default_{0};
  bool support_limits_{false};
  bool support_ttouch_{false};

  uint16_t default_min_height_mm_{660};
  uint16_t default_max_height_mm_{1300};
  uint16_t min_table_height_mm_{0};
  uint16_t max_table_height_mm_{0};
  uint16_t lower_limit_mm_{0};
  uint16_t upper_limit_mm_{0};
  uint16_t memory_mm_[4]{0, 0, 0, 0};
  uint16_t observed_min_mm_{0};
  uint16_t observed_max_mm_{0};

  // Live telemetry from SyncDeviceInfo & DeviceStatus1
  uint16_t current_height_mm_{0};
  uint8_t battery_level_{0};
  uint8_t sensitivity_{0};
  uint8_t error_flags_{0};
  bool is_set_upper_limit_{false};
  bool is_set_lower_limit_{false};
  bool is_auto_movement_{false};
  bool reached_upper_limit_{false};
  bool reached_lower_limit_{false};
  bool motor_moving_up_{false};
  bool motor_moving_down_{false};
  bool handset_pressing_{false};

  // Movement & stop state machine
  MoveMode move_mode_{MoveMode::IDLE};
  uint8_t active_memory_mask_{0};
  uint16_t target_height_mm_{0};
  uint16_t tolerance_mm_{3};
  uint32_t move_start_ms_{0};
  uint32_t last_motion_ms_{0};
  bool motor_started_moving_{false};
  bool p1_reset_flag_{false};
  bool reset_active_seen_{false};
  bool cover_state_published_{false};
  float last_published_position_{-1.0f};
  cover::CoverOperation last_published_operation_{cover::COVER_OPERATION_IDLE};

  // Stop sequence counters
  uint8_t stop_phase_{0};
  uint8_t stop_step_{0};
  uint8_t stop_total_ticks_{0};
  MoveMode stop_prev_mode_{MoveMode::IDLE};
  uint8_t stop_prev_memory_mask_{0};
  uint16_t stop_prev_target_mm_{0};

  // Config command retry counter
  uint8_t config_cmd_remaining_{0};
  uint8_t config_cmd_buf_[8]{0};

#ifdef USE_SENSOR
  sensor::Sensor *height_sensor_{nullptr};
  sensor::Sensor *min_height_sensor_{nullptr};
  sensor::Sensor *max_height_sensor_{nullptr};
  sensor::Sensor *battery_sensor_{nullptr};
  sensor::Sensor *sensitivity_sensor_{nullptr};
  sensor::Sensor *memory_sensors_[4]{nullptr, nullptr, nullptr, nullptr};

  bool height_published_{false};
  uint16_t last_published_height_mm_{0};
  bool min_height_published_{false};
  uint16_t last_published_min_mm_{0};
  bool max_height_published_{false};
  uint16_t last_published_max_mm_{0};
  bool battery_published_{false};
  uint8_t last_published_battery_{0};
  bool sensitivity_published_{false};
  uint8_t last_published_sensitivity_{0};
  bool memory_published_[4]{false, false, false, false};
  uint16_t last_published_memory_mm_[4]{0, 0, 0, 0};
#endif

#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *moving_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *handset_pressing_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *reached_upper_limit_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *reached_lower_limit_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *error_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *connected_binary_sensor_{nullptr};

  bool moving_published_{false};
  bool last_published_moving_{false};
  bool handset_published_{false};
  bool last_published_handset_{false};
  bool upper_limit_published_{false};
  bool last_published_upper_limit_{false};
  bool lower_limit_published_{false};
  bool last_published_lower_limit_{false};
  bool error_published_{false};
  bool last_published_error_{false};
  bool connected_published_{false};
  bool last_published_connected_{false};
#endif

#ifdef USE_NUMBER
  number::Number *sensitivity_number_{nullptr};
  bool sensitivity_number_published_{false};
  uint8_t last_published_sensitivity_number_{0};

  number::Number *target_height_number_{nullptr};
  bool target_height_published_{false};
  uint16_t last_published_target_height_mm_{0};
  bool target_height_custom_min_{false};
  bool target_height_custom_max_{false};
  void sync_target_height_traits_();
#endif

#ifdef USE_BUTTON
  button::Button *reset_button_{nullptr};
#endif

  // Internal BLE & protocol helpers
  bool is_ble_ready_() const;
  void write_value_(uint16_t handle, const uint8_t *data, uint16_t len);
  void read_value_(uint16_t handle);
  void start_handshake_();
  void cancel_all_timers_();
  void handle_disconnect_(int reason);

  void handle_rx_packet_(const uint8_t *value, uint16_t value_len);
  void parse_protocol1_status_(const uint8_t *data);
  void parse_device_settings_(const uint8_t *data);
  void parse_device_status1_(const uint8_t *data);
  void parse_device_status2_(const uint8_t *data);
  void parse_sync_info_(uint8_t byte2, uint8_t byte3, uint8_t byte4, uint8_t battery);

  uint8_t build_base_tx_byte2_() const;
  void build_tx_frame_(uint8_t *out, uint8_t byte2, uint8_t byte3, uint16_t height_mm, uint8_t byte6) const;
  void send_tx_frame_(uint8_t byte2, uint8_t byte3, uint16_t height_mm, uint8_t byte6);
  void send_p1_frame_(uint8_t cmd, uint8_t height_cm);
  void send_idle_stop_frame_();
  void send_config_command_(uint8_t byte2, uint8_t byte3, uint16_t height_mm, uint8_t byte6);

  uint16_t get_base_min_height_mm_() const;
  uint16_t get_base_max_height_mm_() const;
  void update_observed_bounds_();
  float height_mm_to_position_(uint16_t height_mm) const;
  uint16_t position_to_height_mm_(float position) const;

  void start_move_loop_(MoveMode mode, uint8_t memory_mask, uint16_t target_mm);
  void send_active_move_command_();
  void on_move_tick_();
  void stop_move_(bool interrupt);

  void publish_cover_if_changed_(bool force = false);
  void publish_sensors_();
  void publish_connected_(bool connected);
};

#ifdef USE_NUMBER
class TimotionSensitivityNumber : public number::Number {
 public:
  void set_parent(TimotionDeskControllerComponent *parent) { this->parent_ = parent; }

 protected:
  void control(float value) override;
  TimotionDeskControllerComponent *parent_{nullptr};
};

class TimotionTargetHeightNumber : public number::Number {
 public:
  void set_parent(TimotionDeskControllerComponent *parent) { this->parent_ = parent; }

 protected:
  void control(float value) override;
  TimotionDeskControllerComponent *parent_{nullptr};
};
#endif

#ifdef USE_BUTTON
class TimotionResetButton : public button::Button {
 public:
  void set_parent(TimotionDeskControllerComponent *parent) { this->parent_ = parent; }

 protected:
  void press_action() override;
  TimotionDeskControllerComponent *parent_{nullptr};
};
#endif

}  // namespace timotion_desk_controller
}  // namespace esphome

#endif
