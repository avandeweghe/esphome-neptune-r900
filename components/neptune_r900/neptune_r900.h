#pragma once
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/components/cc1101/cc1101.h"
#include "hop_tracker.h"
#include "r900_decode.h"

namespace esphome {
namespace neptune_r900 {

class NeptuneR900 : public Component, public cc1101::CC1101Listener {
 public:
  void set_radio(cc1101::CC1101Component *radio) { this->radio_ = radio; }
  void set_meter_id(uint32_t id) { this->meter_id_ = id; }
  void set_hop_following(bool v) { this->tracker_.set_enabled(v); }
  void set_search_frequency(float hz) { this->tracker_.set_search_frequency(hz); }
  void set_search_bandwidth(float hz) { this->tracker_.set_search_bandwidth(hz); }
  void set_track_bandwidth(float hz) { this->tracker_.set_track_bandwidth(hz); }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void on_packet(const std::vector<uint8_t> &packet, float freq_offset, float rssi, uint8_t lqi) override;

  // m = decoded message, rssi in dBm, mine = m.id matches meter_id
  Trigger<R900Message, float, bool> *get_message_trigger() { return &this->message_trigger_; }

  uint32_t meter_id() const { return this->meter_id_; }
  const HopTracker &tracker() const { return this->tracker_; }
  std::string hop_status() const {
    char buf[64];
    this->tracker_.status(buf, sizeof(buf));
    return buf;
  }
  float tuned_frequency() const { return this->tuned_hz_; }
  float tuned_bandwidth() const { return this->tuned_bw_; }

 protected:
  cc1101::CC1101Component *radio_{nullptr};
  uint32_t meter_id_{0};
  HopTracker tracker_;
  float tuned_hz_{0}, tuned_bw_{0};
  Trigger<R900Message, float, bool> message_trigger_;
};

}  // namespace neptune_r900
}  // namespace esphome
