#include "viewesmart_rotary_encoder.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#ifdef USE_ESP_IDF
#include <esp_private/esp_clk.h>
#include <hal/pcnt_ll.h>
#endif

namespace esphome {
namespace viewesmart_rotary_encoder {

static const char *const TAG = "viewesmart_rotary";

#ifdef USE_ESP_IDF
static esp_err_t configure_pcnt_channel(pcnt_unit_handle_t unit, pcnt_channel_handle_t *channel, int pulse_gpio,
                                        int control_gpio, pcnt_channel_edge_action_t positive_mode,
                                        pcnt_channel_edge_action_t negative_mode) {
  pcnt_chan_config_t config{};
  config.edge_gpio_num = pulse_gpio;
  config.level_gpio_num = control_gpio;
  esp_err_t error = pcnt_new_channel(unit, &config, channel);
  if (error == ESP_OK)
    error = pcnt_channel_set_edge_action(*channel, positive_mode, negative_mode);
  if (error == ESP_OK)
    error = pcnt_channel_set_level_action(*channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  return error;
}
#endif

void VieweSmartRotaryEncoderSensor::setup() {
  int32_t initial_value = 0;
  if (this->restore_mode_ == VIEWESMART_ROTARY_ENCODER_RESTORE_DEFAULT_ZERO) {
    this->rtc_ = this->make_entity_preference<int32_t>();
    this->rtc_.load(&initial_value);
  }

  this->value_ = clamp(initial_value, this->min_value_, this->max_value_);
  this->last_published_ = this->value_;
  this->pin_a_->setup();
  this->pin_b_->setup();
  if (this->pin_reset_ != nullptr) {
    this->pin_reset_->setup();
  }

#ifdef USE_ESP_IDF
  pcnt_unit_config_t unit_config{};
  unit_config.low_limit = INT16_MIN;
  unit_config.high_limit = INT16_MAX;
  unit_config.flags.accum_count = true;
  pcnt_channel_handle_t channel_a = nullptr;
  pcnt_channel_handle_t channel_b = nullptr;
  bool enabled = false;
  esp_err_t error = pcnt_new_unit(&unit_config, &this->pcnt_unit_);
  if (error == ESP_OK)
    error = configure_pcnt_channel(this->pcnt_unit_, &channel_a, this->pin_a_->get_pin(), this->pin_b_->get_pin(),
                                   PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  if (error == ESP_OK)
    error = configure_pcnt_channel(this->pcnt_unit_, &channel_b, this->pin_b_->get_pin(), this->pin_a_->get_pin(),
                                   PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  if (error == ESP_OK) {
    // The PCNT driver enables pull-ups when creating channels.
    this->pin_a_->pin_mode(this->pin_a_->get_flags());
    this->pin_b_->pin_mode(this->pin_b_->get_flags());
  }
  pcnt_glitch_filter_config_t filter_config{};
  const uint32_t apb_mhz = esp_clk_apb_freq() / 1000000U;
  filter_config.max_glitch_ns = (PCNT_LL_MAX_GLITCH_WIDTH * 1000U + apb_mhz - 1) / apb_mhz;
  if (error == ESP_OK)
    error = pcnt_unit_set_glitch_filter(this->pcnt_unit_, &filter_config);
  if (error == ESP_OK)
    error = pcnt_unit_add_watch_point(this->pcnt_unit_, INT16_MIN);
  if (error == ESP_OK)
    error = pcnt_unit_add_watch_point(this->pcnt_unit_, INT16_MAX);
  if (error == ESP_OK) {
    error = pcnt_unit_enable(this->pcnt_unit_);
    enabled = error == ESP_OK;
  }
  if (error == ESP_OK)
    error = pcnt_unit_clear_count(this->pcnt_unit_);
  if (error == ESP_OK)
    error = pcnt_unit_start(this->pcnt_unit_);
  if (error != ESP_OK) {
    ESP_LOGE(TAG, "Failed to configure PCNT quadrature decoder: %s", esp_err_to_name(error));
    if (enabled)
      pcnt_unit_disable(this->pcnt_unit_);
    if (channel_b != nullptr)
      pcnt_del_channel(channel_b);
    if (channel_a != nullptr)
      pcnt_del_channel(channel_a);
    if (this->pcnt_unit_ != nullptr)
      pcnt_del_unit(this->pcnt_unit_);
    this->pcnt_unit_ = nullptr;
    this->mark_failed();
    return;
  }
  this->pcnt_initialized_ = true;
#else
  ESP_LOGE(TAG, "The PCNT rotary decoder requires ESP-IDF");
  this->mark_failed();
  return;
#endif

  if (this->publish_initial_value_) {
    this->publish_value_(true);
    this->publish_initial_value_ = false;
  }
}

void VieweSmartRotaryEncoderSensor::dump_config() {
  LOG_SENSOR("", "VieweSmart Rotary Encoder", this);
  LOG_PIN("  Pin A: ", this->pin_a_);
  LOG_PIN("  Pin B: ", this->pin_b_);
  LOG_PIN("  Reset Pin: ", this->pin_reset_);
  ESP_LOGCONFIG(TAG, "  Decoder: ESP32 PCNT quadrature");
  ESP_LOGCONFIG(TAG, "  Output: every logical step, no decoder acceleration");
  ESP_LOGCONFIG(TAG, "  PCNT Glitch Filter: 1023 APB cycles");
  ESP_LOGCONFIG(TAG, "  Min Value: %" PRId32, this->min_value_);
  ESP_LOGCONFIG(TAG, "  Max Value: %" PRId32, this->max_value_);

  switch (this->resolution_) {
    case VIEWESMART_ROTARY_ENCODER_1_PULSE_PER_CYCLE:
      ESP_LOGCONFIG(TAG, "  Resolution: 1 pulse per cycle");
      break;
    case VIEWESMART_ROTARY_ENCODER_2_PULSES_PER_CYCLE:
      ESP_LOGCONFIG(TAG, "  Resolution: 2 pulses per cycle");
      break;
    case VIEWESMART_ROTARY_ENCODER_4_PULSES_PER_CYCLE:
      ESP_LOGCONFIG(TAG, "  Resolution: 4 pulses per cycle");
      break;
  }
}

void VieweSmartRotaryEncoderSensor::loop() {
  if (this->pin_reset_ != nullptr && this->pin_reset_->digital_read()) {
    this->set_value(0);
  }

#ifdef USE_ESP_IDF
  if (!this->pcnt_initialized_) {
    return;
  }

  int hardware_count = 0;
  const esp_err_t error = pcnt_unit_get_count(this->pcnt_unit_, &hardware_count);
  if (error != ESP_OK) {
    ESP_LOGW(TAG, "Failed to read PCNT counter: %s", esp_err_to_name(error));
    return;
  }
  this->raw_count_total_ = hardware_count;
#endif

  const int32_t current_step_count = this->raw_count_total_ / this->resolution_divider_();
  int32_t delta_steps = current_step_count - this->last_reported_step_count_;
  this->last_reported_step_count_ = current_step_count;

  // Deliver each hardware-counted logical step separately. This gives local
  // UI code a lossless event stream even when several steps arrive in one loop.
  while (delta_steps != 0) {
    const int32_t direction = delta_steps > 0 ? 1 : -1;
    const int32_t previous_value = this->value_;
    this->value_ = clamp(this->value_ + direction, this->min_value_, this->max_value_);
    if (this->value_ != previous_value) {
      if (direction > 0) {
        this->on_clockwise_callback_.call();
      } else {
        this->on_anticlockwise_callback_.call();
      }
      ESP_LOGD(TAG, "step dir=%" PRId32 " value=%" PRId32 "->%" PRId32, direction, previous_value, this->value_);
      this->publish_value_();
    }
    delta_steps -= direction;
  }

  if (this->pending_publish_ || this->publish_initial_value_) {
    this->publish_value_(true);
    this->pending_publish_ = false;
    this->publish_initial_value_ = false;
  }
}

float VieweSmartRotaryEncoderSensor::get_setup_priority() const { return setup_priority::IO; }

void VieweSmartRotaryEncoderSensor::set_value(int value) {
  // A page change changes only the logical value. The hardware counter and any
  // partial quadrature cycle continue uninterrupted.
  this->value_ = clamp<int32_t>(value, this->min_value_, this->max_value_);
  this->pending_publish_ = true;
}

int VieweSmartRotaryEncoderSensor::resolution_divider_() const {
  switch (this->resolution_) {
    case VIEWESMART_ROTARY_ENCODER_1_PULSE_PER_CYCLE:
      return 4;
    case VIEWESMART_ROTARY_ENCODER_2_PULSES_PER_CYCLE:
      return 2;
    case VIEWESMART_ROTARY_ENCODER_4_PULSES_PER_CYCLE:
      return 1;
  }
  return 4;
}

int VieweSmartRotaryEncoderSensor::logical_steps_per_cycle_() const { return 4 / this->resolution_divider_(); }

int VieweSmartRotaryEncoderSensor::step_size_from_phase_deltas_(uint32_t entry_delta_ms,
                                                                uint32_t exit_delta_ms) const {
  return 1;
}

int32_t VieweSmartRotaryEncoderSensor::poll_encoder_delta_() { return 0; }

void VieweSmartRotaryEncoderSensor::publish_value_(bool force) {
  if (!force && this->value_ == this->last_published_) {
    return;
  }
  if (this->restore_mode_ == VIEWESMART_ROTARY_ENCODER_RESTORE_DEFAULT_ZERO) {
    this->rtc_.save(&this->value_);
  }
  this->last_published_ = this->value_;
  this->publish_state(this->value_);
  this->listeners_.call(this->value_);
}

}  // namespace viewesmart_rotary_encoder
}  // namespace esphome
