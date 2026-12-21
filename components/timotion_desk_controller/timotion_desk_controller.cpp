#include "timotion_desk_controller.h"

#ifdef USE_ESP32

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdlib>

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome {
namespace timotion_desk_controller {

static const char *const TAG = "timotion_desk_controller";

[[maybe_unused]] static const char *format_hex_buf(char *buf, size_t buf_size, const uint8_t *data, size_t len) {
  if (buf == nullptr || buf_size == 0) {
    return "";
  }
  if (data == nullptr || len == 0) {
    buf[0] = '\0';
    return buf;
  }
  static constexpr char HEX[] = "0123456789ABCDEF";
  size_t pos = 0;
  for (size_t i = 0; i < len; i++) {
    if (i > 0) {
      if (pos + 1 >= buf_size) {
        break;
      }
      buf[pos++] = ':';
    }
    if (pos + 2 >= buf_size) {
      break;
    }
    buf[pos++] = HEX[(data[i] >> 4) & 0x0F];
    buf[pos++] = HEX[data[i] & 0x0F];
  }
  buf[pos] = '\0';
  return buf;
}

// Protocol 1 framing constants (from TiMOTION Smart Move P1ControlViewModel / protocol1.Util)
static constexpr uint8_t P1_TX_HEADER0 = 0xD9;
static constexpr uint8_t P1_TX_HEADER1 = 0xFF;
static constexpr uint8_t P1_RX_HEADER = 0x99;
static constexpr size_t P1_FRAME_LEN = 5;

static constexpr uint8_t P1_STATUS_IDLE = 0x40;
static constexpr uint8_t P1_STATUS_DOWN = 0x41;
static constexpr uint8_t P1_STATUS_UP = 0x42;

static constexpr uint8_t P1_CMD_STOP = 0x00;
static constexpr uint8_t P1_CMD_UP = 0x01;
static constexpr uint8_t P1_CMD_DOWN = 0x02;
static constexpr uint8_t P1_CMD_RESET = 0x03;
static constexpr uint8_t P1_CMD_MEMORY = 0x04;

// Protocol 2 framing constants (from TiMOTION Smart Move Protocol 2 specification)
static constexpr uint8_t P2_TX_HEADER = 0xDD;
static constexpr uint8_t P2_RX_HEADER = 0x9D;

static constexpr uint8_t P2_RX_TYPE_SETTINGS = 0x00;
static constexpr uint8_t P2_RX_TYPE_STATUS1 = 0x01;
static constexpr uint8_t P2_RX_TYPE_STATUS2 = 0x02;

static constexpr size_t P2_RX_LEN_SETTINGS = 11;
static constexpr size_t P2_RX_LEN_STATUS1 = 14;
static constexpr size_t P2_RX_LEN_STATUS2 = 19;

// TX Byte 2 bitmasks
static constexpr uint8_t TX_BIT_MOVE_UP = 0x01;
static constexpr uint8_t TX_BIT_MOVE_DOWN = 0x02;
static constexpr uint8_t TX_BIT_RESET = 0x03;
static constexpr uint8_t TX_BIT_MOVE_UPPER_LIMIT = 0x04;
static constexpr uint8_t TX_BIT_MOVE_LOWER_LIMIT = 0x08;
static constexpr uint8_t TX_BIT_SET_UPPER_LIMIT = 0x10;
static constexpr uint8_t TX_BIT_SET_LOWER_LIMIT = 0x20;
static constexpr uint8_t TX_BIT_AUTO_MOVEMENT = 0x40;
static constexpr uint8_t TX_BIT_AUTO_MOVE_STOP = 0x80;

// TX Byte 6 request flags
static constexpr uint8_t TX_REQ_STATUS1 = 0x10;
static constexpr uint8_t TX_REQ_STATUS2 = 0x20;
static constexpr uint8_t TX_REQ_SETTINGS = 0x40;

// RX SyncDeviceInfo bitmasks
static constexpr uint8_t RX_B3_REACHED_UPPER_LIMIT = 0x20;
static constexpr uint8_t RX_B3_REACHED_LOWER_LIMIT = 0x40;
static constexpr uint8_t RX_B4_SENSITIVITY_MASK = 0x0F;
static constexpr uint8_t RX_B4_MOTOR_UP = 0x10;
static constexpr uint8_t RX_B4_MOTOR_DOWN = 0x20;
static constexpr uint8_t RX_B4_HANDSET_PRESSING = 0x40;

// RX ErrorInfo bitmasks (DEV_STATUS1 byte 8)
static constexpr uint8_t ERR_BIT_RESET = 0x01;
static constexpr uint8_t ERR_BIT_HOT = 0x02;
static constexpr uint8_t ERR_BIT_IMBALANCE = 0x04;
static constexpr uint8_t ERR_BIT_COLLISION = 0x08;
static constexpr uint8_t ERR_BIT_TOUCH = 0x10;
static constexpr uint8_t ERR_MOTION_FAULT_MASK = ERR_BIT_HOT | ERR_BIT_IMBALANCE | ERR_BIT_COLLISION | ERR_BIT_TOUCH;

// Timing constants (matching TiMOTION Smart Move app behavior)
static constexpr uint32_t CMD_INTERVAL_MS = 100;
static constexpr uint32_t HANDSHAKE_INTERVAL_MS = 200;
static constexpr uint8_t HANDSHAKE_MAX_ATTEMPTS = 40;  // 8000 ms timeout
static constexpr uint32_t MOVE_START_TIMEOUT_MS = 2500;
static constexpr uint32_t MOVE_IDLE_SETTLE_MS = 400;
static constexpr uint32_t MOVE_MAX_DURATION_MS = 45000;
static constexpr uint32_t RESET_START_TIMEOUT_MS = 10000;
static constexpr uint32_t RESET_IDLE_SETTLE_MS = 3000;
static constexpr uint8_t STOP_REPEAT_COUNT = 3;
static constexpr uint8_t STOP_MAX_TICKS = 25;
static constexpr uint8_t CONFIG_WRITE_COUNT = 5;

// Default memory slot bit used when commanding an arbitrary target height (M3 = 0x04)
static constexpr uint8_t DEFAULT_TARGET_MEMORY_MASK = 0x04;

// Handshake command (Config.TX_COMMAND_START)
static constexpr uint8_t TX_CMD_START[8] = {0xDD, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

uint8_t TimotionDeskControllerComponent::compute_p1_checksum(const uint8_t *data, size_t len) {
  if (data == nullptr || len < P1_FRAME_LEN) {
    return 0;
  }
  return static_cast<uint8_t>((data[0] + data[1] + data[2] + data[3]) & 0x7F);
}

bool TimotionDeskControllerComponent::is_valid_p1_packet(const uint8_t *data, size_t len) {
  if (data == nullptr || len != P1_FRAME_LEN || data[0] != P1_RX_HEADER) {
    return false;
  }
  if (data[2] > 1) {
    return false;
  }
  // Matches protocol1.Util.isCorrectData(): count bit anomalies in data[1] bits 7..2 (expect 0x40) and data[2] bit 0
  const uint8_t status_diff = static_cast<uint8_t>((data[1] ^ P1_STATUS_IDLE) & 0xFC);
  int anomalies = ((data[2] & 0x01) == 0) ? 1 : 0;
  for (uint8_t bit = 2; bit < 8; bit++) {
    if ((status_diff & (1u << bit)) != 0) {
      anomalies++;
    }
  }
  if (anomalies > 1) {
    return false;
  }
  return data[4] == compute_p1_checksum(data, len);
}

uint8_t TimotionDeskControllerComponent::compute_checksum(const uint8_t *data, size_t len) {
  if (data == nullptr || len < 4) {
    return 0;
  }
  uint8_t sum = 0;
  for (size_t i = 2; i < len - 1; i++) {
    sum = static_cast<uint8_t>(sum + data[i]);
  }
  return sum & 0x7F;
}

bool TimotionDeskControllerComponent::verify_checksum(const uint8_t *data, size_t len) {
  if (data == nullptr || len < 4) {
    return false;
  }
  return data[len - 1] == compute_checksum(data, len);
}

uint16_t TimotionDeskControllerComponent::decode_u16(uint8_t hi, uint8_t lo, uint8_t protocol_version) {
  if (protocol_version == 20) {
    return static_cast<uint16_t>(((hi & 0x7F) << 7) | (lo & 0x7F));
  }
  return static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}

void TimotionDeskControllerComponent::encode_u16(uint16_t value, uint8_t protocol_version, uint8_t &hi, uint8_t &lo) {
  if (protocol_version == 20) {
    hi = static_cast<uint8_t>((value >> 7) & 0x7F);
    lo = static_cast<uint8_t>(value & 0x7F);
  } else {
    hi = static_cast<uint8_t>((value >> 8) & 0xFF);
    lo = static_cast<uint8_t>(value & 0xFF);
  }
}

void TimotionDeskControllerComponent::loop() {}

void TimotionDeskControllerComponent::setup() {
  ESP_LOGCONFIG(TAG, "Setting up Timotion Desk Controller...");
  this->current_operation = cover::COVER_OPERATION_IDLE;
  this->publish_connected_(false);
#ifdef USE_NUMBER
  if (this->target_height_number_ != nullptr) {
    if (!this->target_height_custom_min_) {
      this->target_height_number_->traits.set_min_value(this->default_min_height_mm_ / 10.0f);
    }
    if (!this->target_height_custom_max_) {
      this->target_height_number_->traits.set_max_value(this->default_max_height_mm_ / 10.0f);
    }
  }
#endif
}

void TimotionDeskControllerComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Timotion Desk Controller:");
  ESP_LOGCONFIG(TAG, "  MAC address        : %s", this->parent()->address_str());
  ESP_LOGCONFIG(TAG, "  Notifications      : %s", this->notify_disable_ ? "disabled" : "enabled");
  [[maybe_unused]] const char *proto_str = "auto";
  if (this->protocol_mode_ == ProtocolMode::PROTOCOL_1) {
    proto_str = "p1";
  } else if (this->protocol_mode_ == ProtocolMode::PROTOCOL_2) {
    proto_str = "p2";
  }
  ESP_LOGCONFIG(TAG, "  Protocol mode      : %s", proto_str);
  ESP_LOGCONFIG(TAG, "  Default range      : %.1f - %.1f cm", this->default_min_height_mm_ / 10.0f,
                this->default_max_height_mm_ / 10.0f);
  ESP_LOGCONFIG(TAG, "  Position tolerance : %.1f cm (%u mm)", this->tolerance_mm_ / 10.0f, this->tolerance_mm_);
  LOG_COVER("  ", "Desk", this);
#ifdef USE_SENSOR
  LOG_SENSOR("  ", "Height", this->height_sensor_);
  LOG_SENSOR("  ", "Min Height", this->min_height_sensor_);
  LOG_SENSOR("  ", "Max Height", this->max_height_sensor_);
  LOG_SENSOR("  ", "Battery", this->battery_sensor_);
  LOG_SENSOR("  ", "Sensitivity", this->sensitivity_sensor_);
  LOG_SENSOR("  ", "Memory 1", this->memory_sensors_[0]);
  LOG_SENSOR("  ", "Memory 2", this->memory_sensors_[1]);
  LOG_SENSOR("  ", "Memory 3", this->memory_sensors_[2]);
  LOG_SENSOR("  ", "Memory 4", this->memory_sensors_[3]);
#endif
#ifdef USE_BINARY_SENSOR
  LOG_BINARY_SENSOR("  ", "Moving", this->moving_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Handset Pressing", this->handset_pressing_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Reached Upper Limit", this->reached_upper_limit_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Reached Lower Limit", this->reached_lower_limit_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Error", this->error_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Connected", this->connected_binary_sensor_);
#endif
#ifdef USE_NUMBER
  LOG_NUMBER("  ", "Collision Sensitivity", this->sensitivity_number_);
  LOG_NUMBER("  ", "Target Height", this->target_height_number_);
#endif
#ifdef USE_BUTTON
  LOG_BUTTON("  ", "Reset", this->reset_button_);
#endif
}

bool TimotionDeskControllerComponent::is_ble_ready_() const {
  return this->parent_ != nullptr && this->node_state == espbt::ClientState::ESTABLISHED && this->control_handle_ != 0;
}

void TimotionDeskControllerComponent::cancel_all_timers_() {
  this->cancel_interval("handshake");
  this->cancel_interval("move_desk");
  this->cancel_interval("stop_desk");
  this->cancel_interval("config_cmd");
  this->cancel_timeout("desk_init");
}

void TimotionDeskControllerComponent::handle_disconnect_(int reason) {
  (void) reason;
  const bool was_active = this->output_handle_ != 0 || this->control_handle_ != 0 || !this->notify_disable_ ||
                          this->move_mode_ != MoveMode::IDLE;
  if (was_active) {
    [[maybe_unused]] const char *addr = this->parent() != nullptr ? this->parent()->address_str() : "unknown";
    ESP_LOGW(TAG, "[%s] Disconnected (reason=%d)", addr, reason);
  }
  this->cancel_all_timers_();
  this->output_handle_ = 0;
  this->control_handle_ = 0;
  this->notify_disable_ = true;
  this->rx_received_settings_ = false;
  this->rx_received_status1_ = false;
  this->rx_received_status2_ = false;
  this->protocol_version_ = (this->protocol_mode_ == ProtocolMode::PROTOCOL_1) ? 10 : 21;
  this->observed_min_mm_ = 0;
  this->observed_max_mm_ = 0;
  this->move_mode_ = MoveMode::IDLE;
  this->p1_reset_flag_ = false;
  this->reset_active_seen_ = false;
  this->motor_moving_up_ = false;
  this->motor_moving_down_ = false;
  this->handset_pressing_ = false;
  this->current_operation = cover::COVER_OPERATION_IDLE;
  this->status_set_warning();
  this->publish_connected_(false);
  this->publish_cover_if_changed_();
  this->publish_sensors_();
}

void TimotionDeskControllerComponent::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                                          esp_ble_gattc_cb_param_t *param) {
  (void) gattc_if;
  switch (event) {
    case ESP_GATTC_WRITE_CHAR_EVT: {
      if (param->write.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "Error writing char at handle %d, status=%d", param->write.handle, param->write.status);
      }
      break;
    }

    case ESP_GATTC_OPEN_EVT: {
      [[maybe_unused]] const char *addr = this->parent() != nullptr ? this->parent()->address_str() : "unknown";
      if (param->open.status == ESP_GATT_OK) {
        ESP_LOGI(TAG, "[%s] Connected successfully!", addr);
        this->status_clear_warning();
      } else {
        ESP_LOGW(TAG, "[%s] Connection failed, status=%d", addr, param->open.status);
        this->status_set_warning();
      }
      break;
    }

    case ESP_GATTC_DISCONNECT_EVT: {
      this->handle_disconnect_(param->disconnect.reason);
      break;
    }

    case ESP_GATTC_CLOSE_EVT: {
      this->handle_disconnect_(param->close.reason);
      break;
    }

    case ESP_GATTC_SEARCH_CMPL_EVT: {
      char s_uuid[37];
      char c_uuid[37];

      // Locate TX characteristic (Desk -> App notifications/reads)
      this->output_handle_ = 0;
      auto *chr_output = this->parent()->get_characteristic(this->service_uuid_, this->tx_char_uuid_);
      if (chr_output == nullptr) {
        this->status_set_warning();
        this->service_uuid_.to_str(s_uuid);
        this->tx_char_uuid_.to_str(c_uuid);
        ESP_LOGW(TAG, "No TX characteristic found at service %s char %s", s_uuid, c_uuid);
        break;
      }
      this->output_handle_ = chr_output->handle;

      // Locate RX characteristic (App -> Desk writes)
      this->control_handle_ = 0;
      auto *chr_control = this->parent()->get_characteristic(this->service_uuid_, this->rx_char_uuid_);
      if (chr_control == nullptr) {
        this->status_set_warning();
        this->service_uuid_.to_str(s_uuid);
        this->rx_char_uuid_.to_str(c_uuid);
        ESP_LOGW(TAG, "No RX characteristic found at service %s char %s", s_uuid, c_uuid);
        break;
      }
      this->control_handle_ = chr_control->handle;
      ESP_LOGD(TAG, "Found characteristics: output_handle=%u, control_handle=%u", this->output_handle_,
               this->control_handle_);

      // Register for notifications on TX characteristic
      auto status_notify = esp_ble_gattc_register_for_notify(this->parent()->get_gattc_if(),
                                                             this->parent()->get_remote_bda(), this->output_handle_);
      if (status_notify != ESP_OK) {
        ESP_LOGW(TAG, "esp_ble_gattc_register_for_notify failed, status=%d", status_notify);
        this->status_set_warning();
      }
      break;
    }

    case ESP_GATTC_REG_FOR_NOTIFY_EVT: {
      if (param->reg_for_notify.handle != this->output_handle_) {
        break;
      }
      if (param->reg_for_notify.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "Notification registration failed, status=%d", param->reg_for_notify.status);
        this->status_set_warning();
        break;
      }
      this->notify_disable_ = false;
      this->node_state = espbt::ClientState::ESTABLISHED;
      this->status_clear_warning();
      this->publish_connected_(true);
      this->start_handshake_();
      break;
    }

    case ESP_GATTC_READ_CHAR_EVT: {
      if (param->read.conn_id != this->parent()->get_conn_id()) {
        break;
      }
      if (param->read.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "Error reading char at handle %d, status=%d", param->read.handle, param->read.status);
        break;
      }
      if (param->read.handle == this->output_handle_) {
        this->status_clear_warning();
        this->handle_rx_packet_(param->read.value, param->read.value_len);
      }
      break;
    }

    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.conn_id != this->parent()->get_conn_id() || param->notify.handle != this->output_handle_) {
        break;
      }
      [[maybe_unused]] char hex_buf[64];
      ESP_LOGV(TAG, "[%s] NOTIFY handle=0x%x len=%u value=%s", this->parent()->address_str(), param->notify.handle,
               param->notify.value_len,
               format_hex_buf(hex_buf, sizeof(hex_buf), param->notify.value, param->notify.value_len));
      this->handle_rx_packet_(param->notify.value, param->notify.value_len);
      break;
    }

    default:
      break;
  }
}

void TimotionDeskControllerComponent::start_handshake_() {
  this->cancel_interval("handshake");
  this->handshake_attempts_ = 0;
  this->rx_received_settings_ = false;
  this->rx_received_status1_ = false;
  this->rx_received_status2_ = false;
  this->protocol_version_ = (this->protocol_mode_ == ProtocolMode::PROTOCOL_1) ? 10 : 21;

  ESP_LOGI(TAG, "Starting desk handshake...");
  this->read_value_(this->output_handle_);
  if (this->protocol_mode_ != ProtocolMode::PROTOCOL_1) {
    this->write_value_(this->control_handle_, TX_CMD_START, sizeof(TX_CMD_START));
  }

  this->set_interval("handshake", HANDSHAKE_INTERVAL_MS, [this]() {
    if (!this->is_ble_ready_()) {
      this->cancel_interval("handshake");
      return;
    }

    if (this->protocol_version_ == 10 && this->rx_received_status1_) {
      this->cancel_interval("handshake");
      ESP_LOGI(TAG, "Handshake complete (Protocol v1.0, range %.1f-%.1f cm, height %.1f cm)",
               this->get_effective_min_height_mm() / 10.0f, this->get_effective_max_height_mm() / 10.0f,
               this->current_height_mm_ / 10.0f);
      return;
    }

    if (this->rx_received_settings_ && this->rx_received_status1_ && this->rx_received_status2_) {
      this->cancel_interval("handshake");
      ESP_LOGI(TAG, "Handshake complete (Protocol v2.%u, range %.1f-%.1f cm, height %.1f cm)",
               this->protocol_version_ == 20 ? 0 : 1, this->get_effective_min_height_mm() / 10.0f,
               this->get_effective_max_height_mm() / 10.0f, this->current_height_mm_ / 10.0f);
      return;
    }

    if (this->handshake_attempts_ >= HANDSHAKE_MAX_ATTEMPTS) {
      this->cancel_interval("handshake");
      if (this->rx_received_status1_) {
        ESP_LOGI(TAG, "Handshake finished with partial telemetry (settings=%d status1=%d status2=%d)",
                 this->rx_received_settings_, this->rx_received_status1_, this->rx_received_status2_);
      } else {
        ESP_LOGW(TAG, "Handshake timed out without receiving desk telemetry");
        this->status_set_warning();
      }
      return;
    }

    this->handshake_attempts_++;

    if (this->protocol_mode_ == ProtocolMode::PROTOCOL_1) {
      return;
    }

    // Keep sending TX_COMMAND_START until initial status arrives; then request any missing P2 packets in 5-attempt
    // bursts
    if (!this->rx_received_status1_) {
      this->write_value_(this->control_handle_, TX_CMD_START, sizeof(TX_CMD_START));
    } else if (!this->rx_received_settings_ && !this->rx_received_status2_) {
      const uint8_t req_flag =
          (((this->handshake_attempts_ - 1) / CONFIG_WRITE_COUNT) % 2 == 0) ? TX_REQ_SETTINGS : TX_REQ_STATUS2;
      this->send_tx_frame_(this->build_base_tx_byte2_(), 0x00, 0,
                           static_cast<uint8_t>((this->sensitivity_ & RX_B4_SENSITIVITY_MASK) | req_flag));
    } else if (!this->rx_received_settings_) {
      this->send_tx_frame_(this->build_base_tx_byte2_(), 0x00, 0,
                           static_cast<uint8_t>((this->sensitivity_ & RX_B4_SENSITIVITY_MASK) | TX_REQ_SETTINGS));
    } else {
      this->send_tx_frame_(this->build_base_tx_byte2_(), 0x00, 0,
                           static_cast<uint8_t>((this->sensitivity_ & RX_B4_SENSITIVITY_MASK) | TX_REQ_STATUS2));
    }
  });
}

void TimotionDeskControllerComponent::write_value_(uint16_t handle, const uint8_t *data, uint16_t len) {
  if (!this->is_ble_ready_() || handle == 0 || data == nullptr || len == 0) {
    ESP_LOGW(TAG, "Skipping BLE write (not connected or invalid handle=%u)", handle);
    return;
  }

  [[maybe_unused]] char hex_buf[64];
  ESP_LOGV(TAG, "BLE write handle=%u len=%u data=%s", handle, len, format_hex_buf(hex_buf, sizeof(hex_buf), data, len));

  esp_err_t status =
      ::esp_ble_gattc_write_char(this->parent()->get_gattc_if(), this->parent()->get_conn_id(), handle, len,
                                 const_cast<uint8_t *>(data), ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);

  if (status != ESP_OK) {
    this->status_set_warning();
    ESP_LOGW(TAG, "[%s] Error sending BLE write request, status=%d", this->parent()->address_str(), status);
  }
}

void TimotionDeskControllerComponent::read_value_(uint16_t handle) {
  if (handle == 0 || this->parent() == nullptr) {
    return;
  }
  auto status_read = esp_ble_gattc_read_char(this->parent()->get_gattc_if(), this->parent()->get_conn_id(), handle,
                                             ESP_GATT_AUTH_REQ_NONE);
  if (status_read != ESP_OK) {
    this->status_set_warning();
    ESP_LOGW(TAG, "[%s] Error sending BLE read request, status=%d", this->parent()->address_str(), status_read);
  }
}

cover::CoverTraits TimotionDeskControllerComponent::get_traits() {
  auto traits = cover::CoverTraits();
  traits.set_is_assumed_state(false);
  traits.set_supports_stop(true);
  traits.set_supports_position(true);
  traits.set_supports_tilt(false);
  return traits;
}

uint16_t TimotionDeskControllerComponent::get_base_min_height_mm_() const {
  uint16_t min_mm = this->default_min_height_mm_;
  if (this->is_set_lower_limit_ && this->lower_limit_mm_ > 0) {
    min_mm = this->lower_limit_mm_;
  } else if (this->min_table_height_mm_ > 0) {
    min_mm = this->min_table_height_mm_;
  } else if (this->lower_limit_mm_ > 0) {
    min_mm = this->lower_limit_mm_;
  }
  return min_mm;
}

uint16_t TimotionDeskControllerComponent::get_base_max_height_mm_() const {
  uint16_t max_mm = this->default_max_height_mm_;
  if (this->is_set_upper_limit_ && this->upper_limit_mm_ > 0) {
    max_mm = this->upper_limit_mm_;
  } else if (this->max_table_height_mm_ > 0) {
    max_mm = this->max_table_height_mm_;
  } else if (this->upper_limit_mm_ > 0) {
    max_mm = this->upper_limit_mm_;
  }
  return max_mm;
}

uint16_t TimotionDeskControllerComponent::get_effective_min_height_mm() const {
  const uint16_t base_min = this->get_base_min_height_mm_();
  if (this->observed_min_mm_ > 0 && this->observed_min_mm_ < base_min) {
    return this->observed_min_mm_;
  }
  return base_min;
}

uint16_t TimotionDeskControllerComponent::get_effective_max_height_mm() const {
  const uint16_t base_max = this->get_base_max_height_mm_();
  return std::max(base_max, this->observed_max_mm_);
}

void TimotionDeskControllerComponent::update_observed_bounds_() {
  const bool have_bounds = this->rx_received_settings_ || this->rx_received_status2_ || (this->protocol_version_ == 10);
  if (!this->has_height_ || this->current_height_mm_ == 0 || !have_bounds) {
    return;
  }
  const uint16_t base_min = this->get_base_min_height_mm_();
  const uint16_t base_max = this->get_base_max_height_mm_();
  if (this->current_height_mm_ < base_min &&
      (this->observed_min_mm_ == 0 || this->current_height_mm_ < this->observed_min_mm_)) {
    this->observed_min_mm_ = this->current_height_mm_;
    ESP_LOGD(TAG, "Observed desk height %.1f cm below configured min %.1f cm; expanding min bound",
             this->observed_min_mm_ / 10.0f, base_min / 10.0f);
  }
  if (this->current_height_mm_ > base_max && this->current_height_mm_ > this->observed_max_mm_) {
    this->observed_max_mm_ = this->current_height_mm_;
    ESP_LOGD(TAG, "Observed desk height %.1f cm above configured max %.1f cm; expanding max bound",
             this->observed_max_mm_ / 10.0f, base_max / 10.0f);
  }
}

float TimotionDeskControllerComponent::height_mm_to_position_(uint16_t height_mm) const {
  uint16_t min_mm = this->get_effective_min_height_mm();
  uint16_t max_mm = this->get_effective_max_height_mm();
  if (max_mm <= min_mm) {
    min_mm = this->default_min_height_mm_;
    max_mm = this->default_max_height_mm_;
    if (max_mm <= min_mm) {
      return 0.0f;
    }
  }
  float pos = static_cast<float>(static_cast<int32_t>(height_mm) - static_cast<int32_t>(min_mm)) /
              static_cast<float>(max_mm - min_mm);
  if (pos < 0.0f) {
    pos = 0.0f;
  } else if (pos > 1.0f) {
    pos = 1.0f;
  }
  return pos;
}

uint16_t TimotionDeskControllerComponent::position_to_height_mm_(float position) const {
  if (position < 0.0f) {
    position = 0.0f;
  } else if (position > 1.0f) {
    position = 1.0f;
  }
  uint16_t min_mm = this->get_effective_min_height_mm();
  uint16_t max_mm = this->get_effective_max_height_mm();
  if (max_mm <= min_mm) {
    min_mm = this->default_min_height_mm_;
    max_mm = this->default_max_height_mm_;
  }
  float height_mm = static_cast<float>(min_mm) + position * static_cast<float>(max_mm - min_mm);
  return static_cast<uint16_t>(std::lround(height_mm));
}

void TimotionDeskControllerComponent::handle_rx_packet_(const uint8_t *value, uint16_t value_len) {
  if (value == nullptr || value_len < P1_FRAME_LEN) {
    return;
  }

  if (value[0] == P1_RX_HEADER && value_len == P1_FRAME_LEN) {
    if (this->protocol_mode_ == ProtocolMode::PROTOCOL_2) {
      ESP_LOGV(TAG, "Ignoring Protocol 1 packet (protocol mode set to p2)");
      return;
    }
    if (!is_valid_p1_packet(value, value_len)) {
      ESP_LOGW(TAG, "Protocol 1 packet validation/checksum failed (got 0x%02X, expected 0x%02X)", value[value_len - 1],
               compute_p1_checksum(value, value_len));
      return;
    }
    this->parse_protocol1_status_(value);
    return;
  }

  if (value_len < P2_RX_LEN_SETTINGS) {
    return;
  }

  if (value[0] != P2_RX_HEADER) {
    ESP_LOGV(TAG, "Ignoring non-Protocol1/2 packet (header=0x%02X len=%u)", value[0], value_len);
    return;
  }

  if (this->protocol_mode_ == ProtocolMode::PROTOCOL_1) {
    ESP_LOGV(TAG, "Ignoring Protocol 2 packet (protocol mode set to p1)");
    return;
  }

  const uint8_t pkt_type = value[1];
  if (pkt_type == P2_RX_TYPE_SETTINGS && value_len == P2_RX_LEN_SETTINGS) {
    if (!verify_checksum(value, value_len)) {
      ESP_LOGW(TAG, "DEV_SETTINGS checksum mismatch (got 0x%02X, expected 0x%02X)", value[value_len - 1],
               compute_checksum(value, value_len));
      return;
    }
    this->parse_device_settings_(value);
  } else if (pkt_type == P2_RX_TYPE_STATUS1 && value_len == P2_RX_LEN_STATUS1) {
    if (!verify_checksum(value, value_len)) {
      ESP_LOGW(TAG, "DEV_STATUS1 checksum mismatch (got 0x%02X, expected 0x%02X)", value[value_len - 1],
               compute_checksum(value, value_len));
      return;
    }
    this->parse_device_status1_(value);
  } else if (pkt_type == P2_RX_TYPE_STATUS2 && value_len == P2_RX_LEN_STATUS2) {
    if (!verify_checksum(value, value_len)) {
      ESP_LOGW(TAG, "DEV_STATUS2 checksum mismatch (got 0x%02X, expected 0x%02X)", value[value_len - 1],
               compute_checksum(value, value_len));
      return;
    }
    this->parse_device_status2_(value);
  } else {
    ESP_LOGV(TAG, "Ignoring unrecognized Protocol 2 frame (type=0x%02X len=%u)", pkt_type, value_len);
  }
}

void TimotionDeskControllerComponent::parse_protocol1_status_(const uint8_t *data) {
  if (!this->rx_received_status1_ || this->protocol_version_ != 10) {
    ESP_LOGI(TAG, "Protocol 1 detected (configured range %.1f-%.1f cm)", this->default_min_height_mm_ / 10.0f,
             this->default_max_height_mm_ / 10.0f);
  }
  this->protocol_version_ = 10;
  this->rx_received_status1_ = true;

  const uint8_t status = data[1];
  const bool p1_reset_bit = (status & P1_STATUS_IDLE) == 0;
  this->p1_reset_flag_ = p1_reset_bit;
  this->motor_moving_down_ = (status & 0x03) == 0x01;
  this->motor_moving_up_ = (status & 0x03) == 0x02;

  if (data[3] != 0xFF) {
    const uint16_t height_mm = static_cast<uint16_t>(data[3]) * 10;
    this->current_height_mm_ = height_mm;
    this->has_height_ = true;
    this->update_observed_bounds_();
    this->position = this->height_mm_to_position_(height_mm);
  }

  if (this->move_mode_ != MoveMode::IDLE) {
    if (this->is_motor_moving()) {
      this->motor_started_moving_ = true;
      this->last_motion_ms_ = millis();
    }

    if (this->move_mode_ == MoveMode::RESET) {
      if (p1_reset_bit) {
        this->reset_active_seen_ = true;
      } else if (this->reset_active_seen_) {
        ESP_LOGI(TAG, "P1 desk actuator reset completed");
        this->stop_move_(false);
      }
    } else if (this->has_height_ && this->move_mode_ == MoveMode::TARGET_HEIGHT) {
      const uint16_t target_cm_mm = static_cast<uint16_t>(std::lround(this->target_height_mm_ / 10.0f)) * 10;
      const uint16_t tol = this->tolerance_mm_;
      const bool opening_arrived = (this->current_operation == cover::COVER_OPERATION_OPENING) &&
                                   (this->current_height_mm_ + tol >= target_cm_mm);
      const bool closing_arrived = (this->current_operation == cover::COVER_OPERATION_CLOSING) &&
                                   (this->current_height_mm_ <= target_cm_mm + tol);
      if (opening_arrived || closing_arrived) {
        ESP_LOGD(TAG, "P1 target %.1f cm reached (current %.1f cm)", target_cm_mm / 10.0f,
                 this->current_height_mm_ / 10.0f);
        this->stop_move_(false);
      }
    }
  }

  if (this->move_mode_ == MoveMode::IDLE) {
    if (this->motor_moving_up_) {
      this->current_operation = cover::COVER_OPERATION_OPENING;
    } else if (this->motor_moving_down_) {
      this->current_operation = cover::COVER_OPERATION_CLOSING;
    } else {
      this->current_operation = cover::COVER_OPERATION_IDLE;
    }
  }

  this->publish_cover_if_changed_();
  this->publish_sensors_();
}

void TimotionDeskControllerComponent::parse_sync_info_(uint8_t byte2, uint8_t byte3, uint8_t byte4, uint8_t battery) {
  this->is_set_upper_limit_ = (byte2 & TX_BIT_SET_UPPER_LIMIT) != 0;
  this->is_set_lower_limit_ = (byte2 & TX_BIT_SET_LOWER_LIMIT) != 0;
  this->is_auto_movement_ = (byte2 & TX_BIT_AUTO_MOVEMENT) != 0;

  this->reached_upper_limit_ = (byte3 & RX_B3_REACHED_UPPER_LIMIT) != 0;
  this->reached_lower_limit_ = (byte3 & RX_B3_REACHED_LOWER_LIMIT) != 0;

  this->sensitivity_ = byte4 & RX_B4_SENSITIVITY_MASK;
  this->motor_moving_up_ = (byte4 & RX_B4_MOTOR_UP) != 0;
  this->motor_moving_down_ = (byte4 & RX_B4_MOTOR_DOWN) != 0;
  this->handset_pressing_ = (byte4 & RX_B4_HANDSET_PRESSING) != 0;

  this->battery_level_ = battery;
  this->has_sync_info_ = true;
}

void TimotionDeskControllerComponent::parse_device_settings_(const uint8_t *data) {
  this->sensitivity_default_ = data[2] & 0x0F;
  this->support_limits_ = (data[2] & 0x10) != 0;
  this->support_ttouch_ = (data[2] & 0x20) != 0;

  this->motor_quantity_ = data[3] & 0x0F;
  this->protocol_version_ = ((data[3] >> 4) & 0x0F) == 0 ? 20 : 21;

  const uint16_t prev_min_table = this->min_table_height_mm_;
  const uint16_t prev_max_table = this->max_table_height_mm_;
  this->min_table_height_mm_ = decode_u16(data[6], data[7], this->protocol_version_);
  this->max_table_height_mm_ = decode_u16(data[8], data[9], this->protocol_version_);

  const bool bounds_changed =
      (prev_min_table != this->min_table_height_mm_) || (prev_max_table != this->max_table_height_mm_);
  if (prev_min_table != this->min_table_height_mm_) {
    this->observed_min_mm_ = 0;
  }
  if (prev_max_table != this->max_table_height_mm_) {
    this->observed_max_mm_ = 0;
  }

  if (!this->rx_received_settings_ || bounds_changed) {
    ESP_LOGI(TAG, "DEV_SETTINGS: protocol=v2.%u motors=%u physical=%.1f-%.1f cm limits=%s ttouch=%s",
             this->protocol_version_ == 20 ? 0 : 1, this->motor_quantity_, this->min_table_height_mm_ / 10.0f,
             this->max_table_height_mm_ / 10.0f, this->support_limits_ ? "yes" : "no",
             this->support_ttouch_ ? "yes" : "no");
  }
  this->rx_received_settings_ = true;

  this->update_observed_bounds_();
  if (this->has_height_) {
    this->position = this->height_mm_to_position_(this->current_height_mm_);
    this->publish_cover_if_changed_();
  }
  this->publish_sensors_();
}

void TimotionDeskControllerComponent::parse_device_status1_(const uint8_t *data) {
  const bool had_sync = this->has_sync_info_;
  const bool prev_set_upper = this->is_set_upper_limit_;
  const bool prev_set_lower = this->is_set_lower_limit_;
  this->parse_sync_info_(data[2], data[3], data[4], data[5]);

  if (had_sync && prev_set_upper != this->is_set_upper_limit_) {
    this->observed_max_mm_ = 0;
  }
  if (had_sync && prev_set_lower != this->is_set_lower_limit_) {
    this->observed_min_mm_ = 0;
  }
  if (had_sync && (prev_set_upper != this->is_set_upper_limit_ || prev_set_lower != this->is_set_lower_limit_) &&
      this->rx_received_status2_ && this->move_mode_ == MoveMode::IDLE) {
    this->request_device_status2();
  }

  const uint16_t height_mm = decode_u16(data[6], data[7], this->protocol_version_);
  this->current_height_mm_ = height_mm;
  this->has_height_ = true;
  this->update_observed_bounds_();

  const uint8_t prev_errors = this->error_flags_;
  this->error_flags_ = data[8];
  if (this->error_flags_ != prev_errors && this->error_flags_ != 0) {
    ESP_LOGW(TAG, "Desk error flags=0x%02X (reset=%d hot=%d imbalance=%d collision=%d touch=%d)", this->error_flags_,
             (this->error_flags_ & ERR_BIT_RESET) != 0, (this->error_flags_ & ERR_BIT_HOT) != 0,
             (this->error_flags_ & ERR_BIT_IMBALANCE) != 0, (this->error_flags_ & ERR_BIT_COLLISION) != 0,
             (this->error_flags_ & ERR_BIT_TOUCH) != 0);
  }

  this->rx_received_status1_ = true;
  this->position = this->height_mm_to_position_(height_mm);

  if (this->move_mode_ != MoveMode::IDLE) {
    const uint8_t fault_mask = (this->move_mode_ == MoveMode::RESET)
                                   ? static_cast<uint8_t>(ERR_MOTION_FAULT_MASK & ~ERR_BIT_IMBALANCE)
                                   : ERR_MOTION_FAULT_MASK;
    // Actively stop BLE movement if the user presses the physical handset
    if (this->handset_pressing_) {
      ESP_LOGI(TAG, "Physical handset pressed; stopping active BLE movement");
      this->stop_move_(true);
    } else if ((this->error_flags_ & fault_mask) != 0) {
      ESP_LOGW(TAG, "Stopping movement due to desk fault (0x%02X)", this->error_flags_);
      this->stop_move_(true);
    } else {
      if (this->is_motor_moving()) {
        this->motor_started_moving_ = true;
        this->last_motion_ms_ = millis();
      }

      // Check immediate limit/target arrival from live telemetry
      if ((this->move_mode_ == MoveMode::UP || this->move_mode_ == MoveMode::UPPER_LIMIT) &&
          this->reached_upper_limit_) {
        ESP_LOGD(TAG, "Reached upper limit (%.1f cm)", height_mm / 10.0f);
        this->stop_move_(false);
      } else if ((this->move_mode_ == MoveMode::DOWN || this->move_mode_ == MoveMode::LOWER_LIMIT) &&
                 this->reached_lower_limit_) {
        ESP_LOGD(TAG, "Reached lower limit (%.1f cm)", height_mm / 10.0f);
        this->stop_move_(false);
      } else if (this->move_mode_ == MoveMode::TARGET_HEIGHT) {
        const bool opening_arrived = (this->current_operation == cover::COVER_OPERATION_OPENING) &&
                                     (height_mm + this->tolerance_mm_ >= this->target_height_mm_);
        const bool closing_arrived = (this->current_operation == cover::COVER_OPERATION_CLOSING) &&
                                     (height_mm <= this->target_height_mm_ + this->tolerance_mm_);
        const bool blocked_at_limit =
            (this->current_operation == cover::COVER_OPERATION_OPENING && this->reached_upper_limit_) ||
            (this->current_operation == cover::COVER_OPERATION_CLOSING && this->reached_lower_limit_);
        if (opening_arrived || closing_arrived || blocked_at_limit) {
          ESP_LOGD(TAG, "Target %.1f cm reached (current %.1f cm)", this->target_height_mm_ / 10.0f, height_mm / 10.0f);
          this->stop_move_(false);
        }
      } else if (this->move_mode_ == MoveMode::RESET) {
        const bool reset_bit = (this->error_flags_ & ERR_BIT_RESET) != 0;
        if (reset_bit) {
          this->reset_active_seen_ = true;
        } else if (this->reset_active_seen_) {
          ESP_LOGI(TAG, "Desk actuator reset completed (height %.1f cm)", height_mm / 10.0f);
          this->stop_move_(false);
        }
      }
    }
  }

  // Reflect actual motor motion when not actively commanding a startup/move
  if (this->move_mode_ == MoveMode::IDLE) {
    if (this->motor_moving_up_) {
      this->current_operation = cover::COVER_OPERATION_OPENING;
    } else if (this->motor_moving_down_) {
      this->current_operation = cover::COVER_OPERATION_CLOSING;
    } else {
      this->current_operation = cover::COVER_OPERATION_IDLE;
    }
  }

  this->publish_cover_if_changed_();
  this->publish_sensors_();
}

void TimotionDeskControllerComponent::parse_device_status2_(const uint8_t *data) {
  const bool had_sync = this->has_sync_info_;
  const bool prev_set_upper = this->is_set_upper_limit_;
  const bool prev_set_lower = this->is_set_lower_limit_;
  const uint16_t prev_lower = this->lower_limit_mm_;
  const uint16_t prev_upper = this->upper_limit_mm_;

  this->parse_sync_info_(data[2], data[3], data[4], data[5]);
  if (this->move_mode_ != MoveMode::IDLE && this->handset_pressing_) {
    ESP_LOGI(TAG, "Physical handset pressed; stopping active BLE movement");
    this->stop_move_(true);
  }

  this->lower_limit_mm_ = decode_u16(data[6], data[7], this->protocol_version_);
  this->upper_limit_mm_ = decode_u16(data[8], data[9], this->protocol_version_);
  this->memory_mm_[0] = decode_u16(data[10], data[11], this->protocol_version_);
  this->memory_mm_[1] = decode_u16(data[12], data[13], this->protocol_version_);
  this->memory_mm_[2] = decode_u16(data[14], data[15], this->protocol_version_);
  this->memory_mm_[3] = decode_u16(data[16], data[17], this->protocol_version_);

  const bool lower_changed =
      (prev_lower != this->lower_limit_mm_) || (had_sync && prev_set_lower != this->is_set_lower_limit_);
  const bool upper_changed =
      (prev_upper != this->upper_limit_mm_) || (had_sync && prev_set_upper != this->is_set_upper_limit_);
  if (lower_changed) {
    this->observed_min_mm_ = 0;
  }
  if (upper_changed) {
    this->observed_max_mm_ = 0;
  }

  if (!this->rx_received_status2_ || lower_changed || upper_changed) {
    ESP_LOGI(TAG, "DEV_STATUS2: limits=%.1f-%.1f cm (set=%d/%d) auto_move=%d sens=%u M1=%.1f M2=%.1f M3=%.1f M4=%.1f",
             this->lower_limit_mm_ / 10.0f, this->upper_limit_mm_ / 10.0f, this->is_set_lower_limit_,
             this->is_set_upper_limit_, this->is_auto_movement_, this->sensitivity_, this->memory_mm_[0] / 10.0f,
             this->memory_mm_[1] / 10.0f, this->memory_mm_[2] / 10.0f, this->memory_mm_[3] / 10.0f);
  }
  this->rx_received_status2_ = true;

  this->update_observed_bounds_();
  if (this->has_height_) {
    this->position = this->height_mm_to_position_(this->current_height_mm_);
  }

  if (this->move_mode_ == MoveMode::IDLE) {
    if (this->motor_moving_up_) {
      this->current_operation = cover::COVER_OPERATION_OPENING;
    } else if (this->motor_moving_down_) {
      this->current_operation = cover::COVER_OPERATION_CLOSING;
    } else {
      this->current_operation = cover::COVER_OPERATION_IDLE;
    }
  }

  this->publish_cover_if_changed_();
  this->publish_sensors_();
}

uint8_t TimotionDeskControllerComponent::build_base_tx_byte2_() const {
  if (!this->has_sync_info_) {
    return 0x00;
  }
  uint8_t b2 = 0x00;
  if (this->is_set_upper_limit_) {
    b2 |= TX_BIT_SET_UPPER_LIMIT;
  }
  if (this->is_set_lower_limit_) {
    b2 |= TX_BIT_SET_LOWER_LIMIT;
  }
  if (this->is_auto_movement_) {
    b2 |= TX_BIT_AUTO_MOVEMENT;
  }
  return b2;
}

void TimotionDeskControllerComponent::build_tx_frame_(uint8_t *out, uint8_t byte2, uint8_t byte3, uint16_t height_mm,
                                                      uint8_t byte6) const {
  out[0] = P2_TX_HEADER;
  out[1] = 0x00;
  out[2] = byte2;
  out[3] = byte3;
  encode_u16(height_mm, this->protocol_version_, out[4], out[5]);
  out[6] = byte6;
  out[7] = compute_checksum(out, 8);
}

void TimotionDeskControllerComponent::send_tx_frame_(uint8_t byte2, uint8_t byte3, uint16_t height_mm, uint8_t byte6) {
  uint8_t frame[8];
  this->build_tx_frame_(frame, byte2, byte3, height_mm, byte6);
  this->write_value_(this->control_handle_, frame, sizeof(frame));
}

void TimotionDeskControllerComponent::send_p1_frame_(uint8_t cmd, uint8_t height_cm) {
  uint8_t frame[P1_FRAME_LEN] = {P1_TX_HEADER0, P1_TX_HEADER1, cmd, height_cm, 0x00};
  frame[P1_FRAME_LEN - 1] = compute_p1_checksum(frame, P1_FRAME_LEN);
  this->write_value_(this->control_handle_, frame, sizeof(frame));
}

void TimotionDeskControllerComponent::send_idle_stop_frame_() {
  if (this->protocol_version_ == 10) {
    this->send_p1_frame_(P1_CMD_STOP, 0x00);
    return;
  }
  this->send_tx_frame_(this->build_base_tx_byte2_(), 0x00, 0, this->sensitivity_ & RX_B4_SENSITIVITY_MASK);
}

void TimotionDeskControllerComponent::send_config_command_(uint8_t byte2, uint8_t byte3, uint16_t height_mm,
                                                           uint8_t byte6) {
  if (!this->is_ble_ready_()) {
    ESP_LOGW(TAG, "Cannot send config command: desk not connected");
    return;
  }
  this->cancel_interval("config_cmd");
  this->build_tx_frame_(this->config_cmd_buf_, byte2, byte3, height_mm, byte6);
  this->write_value_(this->control_handle_, this->config_cmd_buf_, sizeof(this->config_cmd_buf_));
  this->config_cmd_remaining_ = CONFIG_WRITE_COUNT - 1;
  this->set_interval("config_cmd", CMD_INTERVAL_MS, [this]() {
    if (!this->is_ble_ready_() || this->config_cmd_remaining_ == 0) {
      this->cancel_interval("config_cmd");
      return;
    }
    this->write_value_(this->control_handle_, this->config_cmd_buf_, sizeof(this->config_cmd_buf_));
    this->config_cmd_remaining_--;
  });
}

void TimotionDeskControllerComponent::control(const cover::CoverCall &call) {
  if (!this->is_ble_ready_()) {
    ESP_LOGW(TAG, "Ignoring cover control command: desk not connected");
    return;
  }

  if (this->notify_disable_) {
    this->read_value_(this->output_handle_);
  }

  if (call.get_stop()) {
    ESP_LOGD(TAG, "Cover control: STOP");
    this->stop_move_(true);
    return;
  }

  if (this->handset_pressing_) {
    ESP_LOGW(TAG, "Ignoring cover control command: physical handset is being pressed");
    return;
  }

  auto pos_val = call.get_position();
  if (!pos_val.has_value()) {
    return;
  }

  float pos = *pos_val;
  if (pos < 0.0f) {
    pos = 0.0f;
  } else if (pos > 1.0f) {
    pos = 1.0f;
  }

  if (pos == cover::COVER_OPEN) {
    if (this->reached_upper_limit_) {
      ESP_LOGD(TAG, "Desk is already at upper limit");
      this->current_operation = cover::COVER_OPERATION_IDLE;
      this->publish_cover_if_changed_(true);
      return;
    }
    this->current_operation = cover::COVER_OPERATION_OPENING;
    this->start_move_loop_(MoveMode::UP, 0x00, this->get_effective_max_height_mm());
  } else if (pos == cover::COVER_CLOSED) {
    if (this->reached_lower_limit_) {
      ESP_LOGD(TAG, "Desk is already at lower limit");
      this->current_operation = cover::COVER_OPERATION_IDLE;
      this->publish_cover_if_changed_(true);
      return;
    }
    this->current_operation = cover::COVER_OPERATION_CLOSING;
    this->start_move_loop_(MoveMode::DOWN, 0x00, this->get_effective_min_height_mm());
  } else {
    const uint16_t target_mm = this->position_to_height_mm_(pos);
    this->move_to_height_cm(target_mm / 10.0f);
  }
}

void TimotionDeskControllerComponent::move_to_height_cm(float height_cm) {
  if (std::isnan(height_cm)) {
    return;
  }
  if (!this->is_ble_ready_()) {
    ESP_LOGW(TAG, "Ignoring move_to_height_cm: desk not connected");
#ifdef USE_NUMBER
    if (this->target_height_number_ != nullptr && this->target_height_published_) {
      this->target_height_number_->publish_state(this->last_published_target_height_mm_ / 10.0f);
    }
#endif
    return;
  }
  if (this->handset_pressing_) {
    ESP_LOGW(TAG, "Ignoring move_to_height_cm: physical handset is being pressed");
#ifdef USE_NUMBER
    if (this->target_height_number_ != nullptr && this->target_height_published_) {
      this->target_height_number_->publish_state(this->last_published_target_height_mm_ / 10.0f);
    }
#endif
    return;
  }

  const uint16_t min_mm = this->get_effective_min_height_mm();
  const uint16_t max_mm = this->get_effective_max_height_mm();
  height_cm = std::max(0.0f, height_cm);
  uint16_t target_mm = static_cast<uint16_t>(std::lround(height_cm * 10.0f));
  if (max_mm > min_mm) {
    target_mm = std::max(min_mm, std::min(max_mm, target_mm));
  }

  if (this->has_height_ && std::abs(static_cast<int32_t>(this->current_height_mm_) - static_cast<int32_t>(target_mm)) <=
                               static_cast<int32_t>(this->tolerance_mm_)) {
    ESP_LOGD(TAG, "Desk already within tolerance of %.1f cm (current %.1f cm)", target_mm / 10.0f,
             this->current_height_mm_ / 10.0f);
    this->current_operation = cover::COVER_OPERATION_IDLE;
    this->publish_cover_if_changed_(true);
#ifdef USE_NUMBER
    if (this->target_height_number_ != nullptr) {
      this->target_height_published_ = true;
      this->last_published_target_height_mm_ = this->current_height_mm_;
      this->target_height_number_->publish_state(this->current_height_mm_ / 10.0f);
    }
#endif
    return;
  }

  if (this->has_height_) {
    this->current_operation =
        (target_mm > this->current_height_mm_) ? cover::COVER_OPERATION_OPENING : cover::COVER_OPERATION_CLOSING;
  } else {
    this->current_operation = (this->height_mm_to_position_(target_mm) >= this->position)
                                  ? cover::COVER_OPERATION_OPENING
                                  : cover::COVER_OPERATION_CLOSING;
  }

  ESP_LOGD(TAG, "Moving desk from %.1f cm to %.1f cm", this->current_height_mm_ / 10.0f, target_mm / 10.0f);
  this->start_move_loop_(MoveMode::TARGET_HEIGHT, DEFAULT_TARGET_MEMORY_MASK, target_mm);
}

void TimotionDeskControllerComponent::move_to_memory(uint8_t slot) {
  if (slot < 1 || slot > 4) {
    ESP_LOGW(TAG, "Invalid memory slot %u (must be 1-4)", slot);
    return;
  }
  if (this->protocol_version_ == 10) {
    ESP_LOGW(TAG, "move_to_memory is not supported on Protocol 1 desks");
    return;
  }
  if (!this->is_ble_ready_()) {
    ESP_LOGW(TAG, "Ignoring move_to_memory(%u): desk not connected", slot);
    return;
  }
  if (this->handset_pressing_) {
    ESP_LOGW(TAG, "Ignoring move_to_memory(%u): physical handset is being pressed", slot);
    return;
  }

  const uint16_t target_mm = this->memory_mm_[slot - 1];
  if (target_mm == 0) {
    ESP_LOGW(TAG, "Memory slot M%u height is unknown/unset (0 mm)", slot);
    return;
  }

  if (this->has_height_ && std::abs(static_cast<int32_t>(this->current_height_mm_) - static_cast<int32_t>(target_mm)) <=
                               static_cast<int32_t>(this->tolerance_mm_)) {
    ESP_LOGD(TAG, "Desk already at M%u (%.1f cm)", slot, target_mm / 10.0f);
    this->current_operation = cover::COVER_OPERATION_IDLE;
    this->publish_cover_if_changed_(true);
    return;
  }

  this->current_operation =
      (target_mm > this->current_height_mm_) ? cover::COVER_OPERATION_OPENING : cover::COVER_OPERATION_CLOSING;
  const uint8_t mem_mask = static_cast<uint8_t>(1u << (slot - 1));
  ESP_LOGD(TAG, "Moving desk to M%u (%.1f cm)", slot, target_mm / 10.0f);
  this->start_move_loop_(MoveMode::TARGET_HEIGHT, mem_mask, target_mm);
}

void TimotionDeskControllerComponent::move_to_upper_limit() {
  if (!this->is_ble_ready_()) {
    ESP_LOGW(TAG, "Ignoring move_to_upper_limit: desk not connected");
    return;
  }
  if (this->handset_pressing_) {
    ESP_LOGW(TAG, "Ignoring move_to_upper_limit: physical handset is being pressed");
    return;
  }
  if (this->reached_upper_limit_) {
    ESP_LOGD(TAG, "Desk already at upper limit");
    return;
  }
  this->current_operation = cover::COVER_OPERATION_OPENING;
  this->start_move_loop_(this->is_auto_movement_ ? MoveMode::UPPER_LIMIT : MoveMode::UP, 0x00,
                         this->get_effective_max_height_mm());
}

void TimotionDeskControllerComponent::move_to_lower_limit() {
  if (!this->is_ble_ready_()) {
    ESP_LOGW(TAG, "Ignoring move_to_lower_limit: desk not connected");
    return;
  }
  if (this->handset_pressing_) {
    ESP_LOGW(TAG, "Ignoring move_to_lower_limit: physical handset is being pressed");
    return;
  }
  if (this->reached_lower_limit_) {
    ESP_LOGD(TAG, "Desk already at lower limit");
    return;
  }
  this->current_operation = cover::COVER_OPERATION_CLOSING;
  this->start_move_loop_(this->is_auto_movement_ ? MoveMode::LOWER_LIMIT : MoveMode::DOWN, 0x00,
                         this->get_effective_min_height_mm());
}

void TimotionDeskControllerComponent::stop() { this->stop_move_(true); }

void TimotionDeskControllerComponent::set_sensitivity(uint8_t sensitivity) {
  if (this->protocol_version_ == 10) {
    ESP_LOGW(TAG, "set_sensitivity is not supported on Protocol 1 desks");
#ifdef USE_NUMBER
    if (this->sensitivity_number_ != nullptr && this->sensitivity_number_published_) {
      this->sensitivity_number_->publish_state(static_cast<float>(this->last_published_sensitivity_number_));
    }
#endif
    return;
  }
  if (!this->is_ble_ready_() || !this->has_sync_info_ || !(this->rx_received_status1_ || this->rx_received_status2_)) {
    ESP_LOGW(TAG, "Cannot set sensitivity: desk not connected or not synced");
#ifdef USE_NUMBER
    if (this->sensitivity_number_ != nullptr && this->sensitivity_number_published_) {
      this->sensitivity_number_->publish_state(static_cast<float>(this->last_published_sensitivity_number_));
    }
#endif
    return;
  }
  if (this->move_mode_ != MoveMode::IDLE) {
    ESP_LOGW(TAG, "Cannot set sensitivity while desk is moving");
#ifdef USE_NUMBER
    if (this->sensitivity_number_ != nullptr && this->sensitivity_number_published_) {
      this->sensitivity_number_->publish_state(static_cast<float>(this->last_published_sensitivity_number_));
    }
#endif
    return;
  }
  sensitivity = std::min<uint8_t>(sensitivity, 9);
  this->sensitivity_ = sensitivity;
  this->send_config_command_(this->build_base_tx_byte2_(), 0x00, 0, sensitivity);
  this->publish_sensors_();
}

void TimotionDeskControllerComponent::set_auto_movement(bool enable) {
  if (this->protocol_version_ == 10) {
    ESP_LOGW(TAG, "set_auto_movement is not supported on Protocol 1 desks");
    return;
  }
  this->is_auto_movement_ = enable;
  this->send_config_command_(this->build_base_tx_byte2_(), 0x00, 0, this->sensitivity_ & RX_B4_SENSITIVITY_MASK);
}

void TimotionDeskControllerComponent::request_device_settings() {
  if (this->protocol_version_ == 10) {
    ESP_LOGW(TAG, "request_device_settings is not supported on Protocol 1 desks");
    return;
  }
  this->send_config_command_(this->build_base_tx_byte2_(), 0x00, 0,
                             static_cast<uint8_t>((this->sensitivity_ & RX_B4_SENSITIVITY_MASK) | TX_REQ_SETTINGS));
}

void TimotionDeskControllerComponent::request_device_status1() {
  if (this->protocol_version_ == 10) {
    ESP_LOGW(TAG, "request_device_status1 is not supported on Protocol 1 desks");
    return;
  }
  this->send_config_command_(this->build_base_tx_byte2_(), 0x00, 0,
                             static_cast<uint8_t>((this->sensitivity_ & RX_B4_SENSITIVITY_MASK) | TX_REQ_STATUS1));
}

void TimotionDeskControllerComponent::request_device_status2() {
  if (this->protocol_version_ == 10) {
    ESP_LOGW(TAG, "request_device_status2 is not supported on Protocol 1 desks");
    return;
  }
  this->send_config_command_(this->build_base_tx_byte2_(), 0x00, 0,
                             static_cast<uint8_t>((this->sensitivity_ & RX_B4_SENSITIVITY_MASK) | TX_REQ_STATUS2));
}

void TimotionDeskControllerComponent::do_reset() {
  if (!this->is_ble_ready_()) {
    ESP_LOGW(TAG, "Ignoring do_reset: desk not connected");
    return;
  }
  if (this->handset_pressing_) {
    ESP_LOGW(TAG, "Ignoring do_reset: physical handset is being pressed");
    return;
  }
  this->reset_active_seen_ =
      (this->protocol_version_ == 10) ? this->p1_reset_flag_ : ((this->error_flags_ & ERR_BIT_RESET) != 0);
  this->current_operation = cover::COVER_OPERATION_CLOSING;
  ESP_LOGI(TAG, "Starting desk actuator reset...");
  this->start_move_loop_(MoveMode::RESET, 0x00, 0);
}

void TimotionDeskControllerComponent::start_move_loop_(MoveMode mode, uint8_t memory_mask, uint16_t target_mm) {
  this->cancel_interval("stop_desk");
  this->cancel_interval("move_desk");

  this->move_mode_ = mode;
  this->active_memory_mask_ = memory_mask;
  this->target_height_mm_ = target_mm;
  this->move_start_ms_ = millis();
  this->last_motion_ms_ = this->move_start_ms_;
  this->motor_started_moving_ = false;

  this->publish_cover_if_changed_(true);
  this->publish_sensors_();

  // Transmit first command immediately, then repeat every 100 ms (matching official app)
  this->send_active_move_command_();
  this->set_interval("move_desk", CMD_INTERVAL_MS, [this]() { this->on_move_tick_(); });
}

void TimotionDeskControllerComponent::send_active_move_command_() {
  if (this->protocol_version_ == 10) {
    switch (this->move_mode_) {
      case MoveMode::UP:
      case MoveMode::UPPER_LIMIT:
        this->send_p1_frame_(P1_CMD_UP, 0x00);
        break;
      case MoveMode::DOWN:
      case MoveMode::LOWER_LIMIT:
        this->send_p1_frame_(P1_CMD_DOWN, 0x00);
        break;
      case MoveMode::TARGET_HEIGHT: {
        const uint8_t target_cm = static_cast<uint8_t>(std::lround(this->target_height_mm_ / 10.0f));
        this->send_p1_frame_(P1_CMD_MEMORY, target_cm);
        break;
      }
      case MoveMode::RESET:
        this->send_p1_frame_(P1_CMD_RESET, 0x00);
        break;
      case MoveMode::IDLE:
        break;
    }
    return;
  }

  const uint8_t base_b2 = this->build_base_tx_byte2_();
  const uint8_t sens = this->sensitivity_ & RX_B4_SENSITIVITY_MASK;

  switch (this->move_mode_) {
    case MoveMode::UP:
      this->send_tx_frame_(static_cast<uint8_t>(base_b2 | TX_BIT_MOVE_UP), 0x00, 0, sens);
      break;
    case MoveMode::DOWN:
      this->send_tx_frame_(static_cast<uint8_t>(base_b2 | TX_BIT_MOVE_DOWN), 0x00, 0, sens);
      break;
    case MoveMode::UPPER_LIMIT:
      this->send_tx_frame_(static_cast<uint8_t>(base_b2 | TX_BIT_MOVE_UPPER_LIMIT), 0x00, 0, sens);
      break;
    case MoveMode::LOWER_LIMIT:
      this->send_tx_frame_(static_cast<uint8_t>(base_b2 | TX_BIT_MOVE_LOWER_LIMIT), 0x00, 0, sens);
      break;
    case MoveMode::TARGET_HEIGHT:
      this->send_tx_frame_(base_b2, this->active_memory_mask_, this->target_height_mm_, sens);
      break;
    case MoveMode::RESET:
      this->send_tx_frame_(static_cast<uint8_t>(base_b2 | TX_BIT_RESET), 0x00, 0, sens);
      break;
    case MoveMode::IDLE:
      break;
  }
}

void TimotionDeskControllerComponent::on_move_tick_() {
  if (!this->is_ble_ready_() || this->move_mode_ == MoveMode::IDLE) {
    this->cancel_interval("move_desk");
    return;
  }

  if (this->handset_pressing_) {
    ESP_LOGI(TAG, "Physical handset pressed; stopping active BLE movement");
    this->stop_move_(true);
    return;
  }

  const uint32_t now = millis();
  if (this->is_motor_moving()) {
    this->motor_started_moving_ = true;
    this->last_motion_ms_ = now;
  }

  const uint32_t start_timeout_ms =
      (this->move_mode_ == MoveMode::RESET) ? RESET_START_TIMEOUT_MS : MOVE_START_TIMEOUT_MS;
  // Guard against stalled / unresponsive motor
  if (!this->motor_started_moving_ && !(this->move_mode_ == MoveMode::RESET && this->reset_active_seen_) &&
      (now - this->move_start_ms_) > start_timeout_ms) {
    ESP_LOGW(TAG, "Desk did not start moving within %" PRIu32 " ms; stopping", start_timeout_ms);
    this->stop_move_(false);
    return;
  }

  if (this->move_mode_ == MoveMode::RESET) {
    if (!this->reset_active_seen_ && this->motor_started_moving_ && !this->is_motor_moving() &&
        (now - this->last_motion_ms_) > RESET_IDLE_SETTLE_MS) {
      ESP_LOGD(TAG, "Desk motor came to rest at %.1f cm during reset; finishing reset",
               this->current_height_mm_ / 10.0f);
      this->stop_move_(false);
      return;
    }
  } else if (this->motor_started_moving_ && !this->is_motor_moving() &&
             (now - this->last_motion_ms_) > MOVE_IDLE_SETTLE_MS) {
    ESP_LOGD(TAG, "Desk motor came to rest at %.1f cm; finishing move", this->current_height_mm_ / 10.0f);
    this->stop_move_(false);
    return;
  }

  if ((now - this->move_start_ms_) > MOVE_MAX_DURATION_MS) {
    ESP_LOGW(TAG, "Move exceeded max duration (%" PRIu32 " ms); stopping", MOVE_MAX_DURATION_MS);
    this->stop_move_(true);
    return;
  }

  // One-shot upper/lower limit auto-move commands don't need repeated TX while moving
  if ((this->move_mode_ == MoveMode::UPPER_LIMIT || this->move_mode_ == MoveMode::LOWER_LIMIT) &&
      this->is_auto_movement_ && this->motor_started_moving_) {
    return;
  }

  this->send_active_move_command_();
}

void TimotionDeskControllerComponent::stop_move_(bool interrupt) {
  this->cancel_interval("move_desk");
  this->cancel_interval("stop_desk");

  const MoveMode prev_mode = this->move_mode_;
  const uint8_t prev_memory_mask = this->active_memory_mask_;
  const uint16_t prev_target_mm = this->target_height_mm_;

  this->move_mode_ = MoveMode::IDLE;
  this->reset_active_seen_ = false;
  this->active_memory_mask_ = 0;
  this->current_operation = cover::COVER_OPERATION_IDLE;
  this->publish_cover_if_changed_(true);
  this->publish_sensors_();

  if (!this->is_ble_ready_()) {
    return;
  }

  // Protocol 2.1 auto-movement interrupt stop sequence (matches P2ControlViewModel.stopMotorAction)
  const bool use_auto_stop = prev_mode != MoveMode::RESET && this->protocol_version_ >= 20 && interrupt &&
                             this->is_auto_movement_ && this->is_motor_moving();
  this->stop_prev_mode_ = prev_mode;
  this->stop_prev_memory_mask_ = prev_memory_mask;
  this->stop_prev_target_mm_ = prev_target_mm;
  this->stop_total_ticks_ = 0;

  if (use_auto_stop) {
    const bool has_auto_target = (prev_mode == MoveMode::TARGET_HEIGHT || prev_mode == MoveMode::UPPER_LIMIT ||
                                  prev_mode == MoveMode::LOWER_LIMIT);
    this->stop_phase_ = has_auto_target ? 0 : 1;
    this->stop_step_ = 0;

    this->set_interval("stop_desk", CMD_INTERVAL_MS, [this]() {
      if (!this->is_ble_ready_() || this->stop_total_ticks_ >= STOP_MAX_TICKS) {
        this->cancel_interval("stop_desk");
        return;
      }
      this->stop_total_ticks_++;

      if (this->stop_phase_ == 0) {
        // Phase 0: 3x normal idle stop before asserting autoMovementStop bit
        this->send_idle_stop_frame_();
        if (++this->stop_step_ >= STOP_REPEAT_COUNT) {
          this->stop_phase_ = 1;
          this->stop_step_ = 0;
        }
        return;
      }

      if (this->stop_phase_ == 1) {
        // Phase 1: Assert bit 7 (autoMovementStop) paired with the active target/limit command
        uint8_t b2 = static_cast<uint8_t>(this->build_base_tx_byte2_() | TX_BIT_AUTO_MOVE_STOP);
        uint8_t b3 = 0x00;
        uint16_t target_mm = 0;
        if (this->stop_prev_mode_ == MoveMode::TARGET_HEIGHT) {
          b3 = this->stop_prev_memory_mask_;
          target_mm = this->stop_prev_target_mm_;
        } else if (this->stop_prev_mode_ == MoveMode::UPPER_LIMIT) {
          b2 |= TX_BIT_MOVE_UPPER_LIMIT;
        } else if (this->stop_prev_mode_ == MoveMode::LOWER_LIMIT) {
          b2 |= TX_BIT_MOVE_LOWER_LIMIT;
        }
        this->send_tx_frame_(b2, b3, target_mm, this->sensitivity_ & RX_B4_SENSITIVITY_MASK);

        const bool done_phase1 =
            (this->stop_prev_mode_ == MoveMode::TARGET_HEIGHT || this->stop_prev_mode_ == MoveMode::UPPER_LIMIT ||
             this->stop_prev_mode_ == MoveMode::LOWER_LIMIT)
                ? (++this->stop_step_ >= STOP_REPEAT_COUNT)
                : (!this->is_motor_moving() || ++this->stop_step_ >= STOP_REPEAT_COUNT * 2);
        if (done_phase1) {
          this->stop_phase_ = 2;
          this->stop_step_ = 0;
        }
        return;
      }

      // Phase 2: Send idle stop at least 3x and until motor reports stationary
      this->send_idle_stop_frame_();
      this->stop_step_++;
      if (this->stop_step_ >= STOP_REPEAT_COUNT && !this->is_motor_moving()) {
        this->cancel_interval("stop_desk");
      }
    });
    return;
  }

  // Normal stop: send idle frame immediately + 2 more times at 100 ms intervals (3x total, matches
  // P2ControlViewModel.stop)
  this->send_idle_stop_frame_();
  this->stop_step_ = 1;
  this->set_interval("stop_desk", CMD_INTERVAL_MS, [this]() {
    if (!this->is_ble_ready_() || this->stop_step_ >= STOP_REPEAT_COUNT) {
      this->cancel_interval("stop_desk");
      return;
    }
    this->send_idle_stop_frame_();
    this->stop_step_++;
  });
}

void TimotionDeskControllerComponent::publish_cover_if_changed_(bool force) {
  const bool pos_changed =
      !this->cover_state_published_ || std::abs(this->position - this->last_published_position_) > 0.0005f;
  const bool op_changed = !this->cover_state_published_ || this->current_operation != this->last_published_operation_;
  if (force || pos_changed || op_changed) {
    this->cover_state_published_ = true;
    this->last_published_position_ = this->position;
    this->last_published_operation_ = this->current_operation;
    this->publish_state(false);
  }
}

void TimotionDeskControllerComponent::publish_connected_(bool connected) {
#ifdef USE_BINARY_SENSOR
  if (this->connected_binary_sensor_ != nullptr &&
      (!this->connected_published_ || this->last_published_connected_ != connected)) {
    this->connected_published_ = true;
    this->last_published_connected_ = connected;
    this->connected_binary_sensor_->publish_state(connected);
  }
#else
  (void) connected;
#endif
}

void TimotionDeskControllerComponent::publish_sensors_() {
#ifdef USE_SENSOR
  if (this->height_sensor_ != nullptr && this->has_height_ &&
      (!this->height_published_ || this->last_published_height_mm_ != this->current_height_mm_)) {
    this->height_published_ = true;
    this->last_published_height_mm_ = this->current_height_mm_;
    this->height_sensor_->publish_state(this->current_height_mm_ / 10.0f);
  }

  const bool has_bounds = this->rx_received_settings_ || this->rx_received_status2_ ||
                          (this->protocol_version_ == 10 && this->rx_received_status1_);
  const uint16_t eff_min_mm = this->get_effective_min_height_mm();
  if (this->min_height_sensor_ != nullptr && has_bounds &&
      (!this->min_height_published_ || this->last_published_min_mm_ != eff_min_mm)) {
    this->min_height_published_ = true;
    this->last_published_min_mm_ = eff_min_mm;
    this->min_height_sensor_->publish_state(eff_min_mm / 10.0f);
  }

  const uint16_t eff_max_mm = this->get_effective_max_height_mm();
  if (this->max_height_sensor_ != nullptr && has_bounds &&
      (!this->max_height_published_ || this->last_published_max_mm_ != eff_max_mm)) {
    this->max_height_published_ = true;
    this->last_published_max_mm_ = eff_max_mm;
    this->max_height_sensor_->publish_state(eff_max_mm / 10.0f);
  }

  if (this->battery_sensor_ != nullptr && this->has_sync_info_ &&
      (!this->battery_published_ || this->last_published_battery_ != this->battery_level_)) {
    this->battery_published_ = true;
    this->last_published_battery_ = this->battery_level_;
    this->battery_sensor_->publish_state(static_cast<float>(this->battery_level_));
  }

  if (this->sensitivity_sensor_ != nullptr && this->has_sync_info_ &&
      (!this->sensitivity_published_ || this->last_published_sensitivity_ != this->sensitivity_)) {
    this->sensitivity_published_ = true;
    this->last_published_sensitivity_ = this->sensitivity_;
    this->sensitivity_sensor_->publish_state(static_cast<float>(this->sensitivity_));
  }

  if (this->rx_received_status2_) {
    for (uint8_t i = 0; i < 4; i++) {
      if (this->memory_sensors_[i] != nullptr && this->memory_mm_[i] > 0 &&
          (!this->memory_published_[i] || this->last_published_memory_mm_[i] != this->memory_mm_[i])) {
        this->memory_published_[i] = true;
        this->last_published_memory_mm_[i] = this->memory_mm_[i];
        this->memory_sensors_[i]->publish_state(this->memory_mm_[i] / 10.0f);
      }
    }
  }
#endif

#ifdef USE_BINARY_SENSOR
  const bool moving = this->is_motor_moving();
  if (this->moving_binary_sensor_ != nullptr && (!this->moving_published_ || this->last_published_moving_ != moving)) {
    this->moving_published_ = true;
    this->last_published_moving_ = moving;
    this->moving_binary_sensor_->publish_state(moving);
  }

  if (this->handset_pressing_binary_sensor_ != nullptr &&
      (!this->handset_published_ || this->last_published_handset_ != this->handset_pressing_)) {
    this->handset_published_ = true;
    this->last_published_handset_ = this->handset_pressing_;
    this->handset_pressing_binary_sensor_->publish_state(this->handset_pressing_);
  }

  if (this->reached_upper_limit_binary_sensor_ != nullptr && this->has_sync_info_ &&
      (!this->upper_limit_published_ || this->last_published_upper_limit_ != this->reached_upper_limit_)) {
    this->upper_limit_published_ = true;
    this->last_published_upper_limit_ = this->reached_upper_limit_;
    this->reached_upper_limit_binary_sensor_->publish_state(this->reached_upper_limit_);
  }

  if (this->reached_lower_limit_binary_sensor_ != nullptr && this->has_sync_info_ &&
      (!this->lower_limit_published_ || this->last_published_lower_limit_ != this->reached_lower_limit_)) {
    this->lower_limit_published_ = true;
    this->last_published_lower_limit_ = this->reached_lower_limit_;
    this->reached_lower_limit_binary_sensor_->publish_state(this->reached_lower_limit_);
  }

  const bool err = this->has_error();
  if (this->error_binary_sensor_ != nullptr && this->rx_received_status1_ &&
      (!this->error_published_ || this->last_published_error_ != err)) {
    this->error_published_ = true;
    this->last_published_error_ = err;
    this->error_binary_sensor_->publish_state(err);
  }
#endif

#ifdef USE_NUMBER
  if (this->sensitivity_number_ != nullptr && this->has_sync_info_ &&
      (!this->sensitivity_number_published_ || this->last_published_sensitivity_number_ != this->sensitivity_)) {
    this->sensitivity_number_published_ = true;
    this->last_published_sensitivity_number_ = this->sensitivity_;
    this->sensitivity_number_->publish_state(static_cast<float>(this->sensitivity_));
  }

  this->sync_target_height_traits_();
  if (this->target_height_number_ != nullptr) {
    bool have_display_height = false;
    uint16_t display_mm = 0;
    if (this->move_mode_ == MoveMode::TARGET_HEIGHT) {
      have_display_height = true;
      display_mm = (this->protocol_version_ == 10)
                       ? static_cast<uint16_t>(std::lround(this->target_height_mm_ / 10.0f) * 10)
                       : this->target_height_mm_;
    } else if (this->has_height_) {
      have_display_height = true;
      display_mm = this->current_height_mm_;
    }
    if (have_display_height &&
        (!this->target_height_published_ || this->last_published_target_height_mm_ != display_mm)) {
      this->target_height_published_ = true;
      this->last_published_target_height_mm_ = display_mm;
      this->target_height_number_->publish_state(display_mm / 10.0f);
    }
  }
#endif
}

#ifdef USE_NUMBER
void TimotionDeskControllerComponent::sync_target_height_traits_() {
  if (this->target_height_number_ == nullptr) {
    return;
  }
  const float eff_min_cm = this->get_effective_min_height_mm() / 10.0f;
  const float eff_max_cm = this->get_effective_max_height_mm() / 10.0f;
  if (!this->target_height_custom_min_ && eff_min_cm < this->target_height_number_->traits.get_min_value()) {
    this->target_height_number_->traits.set_min_value(eff_min_cm);
  }
  if (!this->target_height_custom_max_ && eff_max_cm > this->target_height_number_->traits.get_max_value()) {
    this->target_height_number_->traits.set_max_value(eff_max_cm);
  }
}

void TimotionSensitivityNumber::control(float value) {
  if (this->parent_ == nullptr || std::isnan(value)) {
    return;
  }
  const float clamped = std::max(0.0f, std::min(9.0f, value));
  const uint8_t level = static_cast<uint8_t>(std::lround(clamped));
  this->parent_->set_sensitivity(level);
}

void TimotionTargetHeightNumber::control(float value) {
  if (this->parent_ == nullptr || std::isnan(value)) {
    return;
  }
  this->parent_->move_to_height_cm(value);
}
#endif

#ifdef USE_BUTTON
void TimotionResetButton::press_action() {
  if (this->parent_ != nullptr) {
    this->parent_->do_reset();
  }
}
#endif

espbt::ESPBTUUID uuid128_from_string(const std::string &value) {
  esp_bt_uuid_t m_uuid{};
  m_uuid.len = ESP_UUID_LEN_128;
  int n = 0;
  for (size_t i = 0; i + 1 < value.length() && n < 16;) {
    if (value[i] == '-') {
      i++;
      continue;
    }
    uint8_t msb = static_cast<uint8_t>(value[i]);
    uint8_t lsb = static_cast<uint8_t>(value[i + 1]);
    if (msb > '9') {
      msb = static_cast<uint8_t>(msb - 7);
    }
    if (lsb > '9') {
      lsb = static_cast<uint8_t>(lsb - 7);
    }
    m_uuid.uuid.uuid128[15 - n++] = static_cast<uint8_t>(((msb & 0x0F) << 4) | (lsb & 0x0F));
    i += 2;
  }

  return espbt::ESPBTUUID::from_uuid(m_uuid);
}

}  // namespace timotion_desk_controller
}  // namespace esphome

#endif