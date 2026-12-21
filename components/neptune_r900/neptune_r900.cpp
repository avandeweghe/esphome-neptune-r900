#include "neptune_r900.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome {
namespace neptune_r900 {

static const char *const TAG = "neptune_r900";

void NeptuneR900::setup() { this->radio_->register_listener(this); }

void NeptuneR900::loop() {
  if (!this->tracker_.update(millis()))
    return;
  const float hz = this->tracker_.want_hz(), bw = this->tracker_.want_bw();
  if (bw != this->tuned_bw_)
    this->radio_->set_filter_bandwidth(bw);
  // set_frequency passes through IDLE (recalibrating the synthesizer) and returns to RX
  this->radio_->set_frequency(hz);
  this->tuned_hz_ = hz;
  this->tuned_bw_ = bw;
  ESP_LOGD(TAG, "Tuned %.3f MHz, filter %.0f kHz (%s)", hz / 1e6f, bw / 1e3f, this->hop_status().c_str());
}

void NeptuneR900::on_packet(const std::vector<uint8_t> &packet, float freq_offset, float rssi, uint8_t lqi) {
  R900Message m;
  if (!R900Decoder::decode(packet.data(), packet.size(), m)) {
    ESP_LOGV(TAG, "Sync matched but the packet failed checks (RSSI %.0f dBm)", rssi);
    return;
  }
  const bool mine = this->meter_id_ != 0 && m.id == this->meter_id_;
  if (mine) {
    this->tracker_.on_packet(millis(), this->tuned_hz_, this->tuned_bw_);
    ESP_LOGD(TAG, "Our meter at %.3f MHz (offset %+.0f kHz), timing %+d ms, %s", this->tuned_hz_ / 1e6f,
             freq_offset / 1e3f, (int) this->tracker_.residual_ms(), this->hop_status().c_str());
  }
  ESP_LOGI(TAG, "ID %u Consumption %u Unkn1 0x%02X NoUse %u BackFlow %u Unkn3 %u Leak %u LeakNow %u RSSI %.0f dBm",
           (unsigned) m.id, (unsigned) m.consumption, m.unkn1, m.nouse, m.backflow, m.unkn3, m.leak, m.leaknow, rssi);
  this->message_trigger_.trigger(m, rssi, mine);
}

void NeptuneR900::dump_config() {
  ESP_LOGCONFIG(TAG, "Neptune R900:\n  Meter ID: %u\n  Hop following: %s", (unsigned) this->meter_id_,
                this->tracker_.mode() == HopTracker::Mode::OFF ? "off" : "on");
}

}  // namespace neptune_r900
}  // namespace esphome
