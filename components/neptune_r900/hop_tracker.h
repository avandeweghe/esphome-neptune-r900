#pragma once
// Follows a Neptune R900's frequency hopping so a single-channel radio hears every transmission.
//
// The R900 sends once every 14 s and hops to a new channel each time, over 50 channels
// 131.072 kHz apart (17 from 911.088 MHz, a gap around 914 MHz, 33 from 914.857 MHz), in a
// fixed order that repeats every 50 hops (700 s). Channel list and hop rule are from
// github.com/Entropy512/r900_esphome (reverse engineered; confirmed there on one meter).
//
// SEARCH:  sit on the search frequency with the wide filter until our meter is heard.
// ACQUIRE: that packet's frequency leaves a few channels it could have been on, each a guess
//          ("phase") of where the meter is in its sequence. Every hop the radio is tuned to cover
//          as many guesses' next channels as it can; a packet keeps only the guesses that agree,
//          a guess that misses twice is dropped. One guess left = locked.
// LOCKED:  tune the narrow filter to the predicted channel just before each transmission.
//          Each packet re-anchors the 14 s timing; 10 missed hops in a row = back to SEARCH.
// Pure logic (no ESPHome dependencies) so it can be tested offline.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace esphome {
namespace neptune_r900 {

class HopTracker {
 public:
  static constexpr int N = 50;
  static constexpr int32_t PERIOD_MS = 14000;
  enum class Mode : uint8_t { OFF, SEARCH, ACQUIRE, LOCKED };

  static double channel_hz(int c) {
    return c < 17 ? 911.08797e6 + c * 131072.0 : 914.857e6 + (c - 17) * 131072.0;
  }
  // Hop order: next = current + 25 / 35 / 11 / 6 / 10 (mod 50) depending on the current channel.
  static const uint8_t *sequence() {
    static uint8_t s[N];
    static bool init = false;
    if (!init) {
      int c = 1;
      for (int i = 0; i < N; i++) {
        s[i] = (uint8_t) c;
        int d = c < 25 ? 25 : c < 40 ? 35 : c < 44 ? 11 : c == 44 ? 6 : 10;
        c = (c + d) % N;
      }
      init = true;
    }
    return s;
  }

  // Settings
  void set_enabled(bool v) {
    if (v == enabled_)
      return;
    enabled_ = v;
    mode_ = Mode::SEARCH;
  }
  void set_search(double hz, double bw) {
    search_hz_ = hz;
    search_bw_ = bw;
  }
  void set_search_frequency(double hz) { search_hz_ = hz; }
  void set_search_bandwidth(double bw) { search_bw_ = bw; }
  void set_track_bandwidth(double bw) { track_bw_ = bw; }

  // Our meter was heard at time now while tuned to hz with filter bw.
  void on_packet(uint32_t now, double hz, double bw) {
    packets_++;
    if (!enabled_)
      return;
    if (mode_ == Mode::SEARCH || mode_ == Mode::OFF) {
      start_(now, hz, bw);
      return;
    }
    const int h = hop_at_(now);
    residual_ms_ = (int32_t) (now - anchor_) - h * PERIOD_MS;
    uint64_t keep = 0;
    for (int p = 0; p < N; p++)
      if ((cand_ >> p & 1) && in_band_(chan_(p, h), hz, bw, mode_ == Mode::LOCKED ? MARGIN_HZ : EDGE_HZ))
        keep |= 1ULL << p;
    if (!keep) {
      // Heard where no surviving guess said it would be: start over from this packet
      mismatches_++;
      start_(now, hz, bw);
      return;
    }
    // Re-anchor on this packet: hop h becomes hop 0
    uint64_t rot = 0;
    for (int p = 0; p < N; p++)
      if (keep >> p & 1)
        rot |= 1ULL << ((p + h) % N);
    cand_ = rot;
    for (int p = 0; p < N; p++)
      miss_[p] = 0;
    anchor_ = now;
    hop_ = 0;
    heard_ = true;
    misses_in_row_ = 0;
    if (popcount_(cand_) == 1) {
      if (mode_ != Mode::LOCKED)
        locks_++;
      mode_ = Mode::LOCKED;
    } else {
      mode_ = Mode::ACQUIRE;
    }
    stay_(hz, bw);
  }

  // Call often (every loop). Updates the wanted tuning; returns true when it changed.
  bool update(uint32_t now) {
    double hz = search_hz_, bw = search_bw_;
    if (!enabled_) {
      mode_ = Mode::OFF;
    } else if (mode_ == Mode::OFF) {
      mode_ = Mode::SEARCH;
    }
    if (mode_ == Mode::ACQUIRE || mode_ == Mode::LOCKED) {
      const int h = hop_at_(now);
      if (h != hop_) {
        end_hop_();
        hop_ = h;
        heard_ = false;
        if (mode_ != Mode::SEARCH)
          plan_(h);
      }
      if (mode_ != Mode::SEARCH) {
        hz = plan_hz_;
        bw = plan_bw_;
      }
    }
    if (hz == want_hz_ && bw == want_bw_)
      return false;
    want_hz_ = hz;
    want_bw_ = bw;
    return true;
  }

  double want_hz() const { return want_hz_; }
  double want_bw() const { return want_bw_; }
  Mode mode() const { return mode_; }
  int candidates() const { return popcount_(cand_); }
  int32_t residual_ms() const { return residual_ms_; }
  uint32_t locks() const { return locks_; }
  uint32_t mismatches() const { return mismatches_; }
  int misses_in_row() const { return misses_in_row_; }
  // Channel the radio is on for the current hop while locked, else -1
  int locked_channel() const { return mode_ == Mode::LOCKED ? plan_ch_ : -1; }
  void status(char *buf, size_t n) const {
    switch (mode_) {
      case Mode::OFF: snprintf(buf, n, "off"); break;
      case Mode::SEARCH: snprintf(buf, n, "searching"); break;
      case Mode::ACQUIRE: snprintf(buf, n, "acquiring (%d guesses)", candidates()); break;
      case Mode::LOCKED:
        snprintf(buf, n, "locked, ch %d (%.3f MHz)", plan_ch_, channel_hz(plan_ch_) / 1e6);
        break;
    }
  }

 protected:
  static constexpr double MARGIN_HZ = 40e3;  // channel list error + crystal offsets
  // While acquiring, a guess counts as covered within bw/2 - EDGE and as ruled out by a packet
  // beyond bw/2 + EDGE; the planner leaves no guess within GAP of the filter edge, so the two
  // halves of a split are told apart even when they sit on neighbouring channels.
  static constexpr double EDGE_HZ = 20e3;
  static constexpr double GAP_HZ = 50e3;
  static constexpr int ACQUIRE_MISSES = 2;
  static constexpr int LOCK_LOSS_HOPS = 10;

  static int popcount_(uint64_t v) {
    int n = 0;
    for (; v; v &= v - 1)
      n++;
    return n;
  }
  static int chan_(int phase, int hop) { return sequence()[((phase + hop) % N + N) % N]; }
  static bool in_band_(int c, double hz, double bw, double margin) {
    return std::fabs(channel_hz(c) - hz) <= bw / 2 + margin;
  }
  // Nearest hop: the tuning for hop h applies from 7 s before its transmission to 7 s after
  int hop_at_(uint32_t now) const {
    int32_t dt = (int32_t) (now - anchor_);
    return (int) std::floor((dt + PERIOD_MS / 2) / (double) PERIOD_MS);
  }

  void start_(uint32_t now, double hz, double bw) {
    cand_ = 0;
    for (int p = 0; p < N; p++) {
      miss_[p] = 0;
      if (in_band_(sequence()[p], hz, bw, MARGIN_HZ))
        cand_ |= 1ULL << p;
    }
    anchor_ = now;
    hop_ = 0;
    heard_ = true;
    misses_in_row_ = 0;
    residual_ms_ = 0;
    if (!cand_) {
      mode_ = Mode::SEARCH;
    } else if (popcount_(cand_) == 1) {
      mode_ = Mode::LOCKED;
      locks_++;
    } else {
      mode_ = Mode::ACQUIRE;
    }
    stay_(hz, bw);
  }

  // Rest of hop 0: stay where the packet was heard
  void stay_(double hz, double bw) {
    plan_hz_ = hz;
    plan_bw_ = bw;
    plan_ch_ = -1;
    for (int p = 0; p < N; p++)
      if (cand_ >> p & 1)
        plan_ch_ = chan_(p, 0);
  }

  // The hop we were tuned for is over; count a miss if nothing was heard.
  void end_hop_() {
    if (heard_)
      return;
    misses_in_row_++;
    if (mode_ == Mode::LOCKED) {
      if (misses_in_row_ >= LOCK_LOSS_HOPS)
        mode_ = Mode::SEARCH;
      return;
    }
    for (int p = 0; p < N; p++)
      if ((covered_ >> p & 1) && ++miss_[p] >= ACQUIRE_MISSES)
        cand_ &= ~(1ULL << p);
    if (!cand_ || misses_in_row_ >= 2 * LOCK_LOSS_HOPS)
      mode_ = Mode::SEARCH;
  }

  // Choose the tuning for hop h.
  void plan_(int h) {
    if (mode_ == Mode::LOCKED) {
      for (int p = 0; p < N; p++)
        if (cand_ >> p & 1) {
          plan_ch_ = chan_(p, h);
          covered_ = cand_;
        }
      plan_hz_ = channel_hz(plan_ch_);
      plan_bw_ = track_bw_;
      return;
    }
    // Acquiring: wide filter, centred so it covers about half of the guesses (weighted by how
    // few misses they have). Then a packet rules out the uncovered half and silence counts a
    // miss against the covered half, so either outcome narrows it down.
    const double bw = search_bw_;
    int total = 0;
    for (int q = 0; q < N; q++)
      if (cand_ >> q & 1)
        total += ACQUIRE_MISSES - miss_[q];
    double best_hz = 0;
    int best = 1 << 30;
    for (int p = 0; p < N; p++) {
      if (!(cand_ >> p & 1))
        continue;
      const double base = channel_hz(chan_(p, h));
      for (int k = -14; k <= 14; k++) {
        const double c = base + k * 32768.0;
        int in = 0;
        bool clean = true;
        for (int q = 0; q < N; q++) {
          if (!(cand_ >> q & 1))
            continue;
          const double d = std::fabs(channel_hz(chan_(q, h)) - c) - bw / 2;
          if (d <= -GAP_HZ)
            in += ACQUIRE_MISSES - miss_[q];
          else if (d < GAP_HZ)
            clean = false;
        }
        // Clean splits first; a split straddling the edge still beats nothing
        const int score = (in ? std::abs(2 * in - total) : 1 << 20) + (clean ? 0 : 1 << 24);
        if (score < best) {
          best = score;
          best_hz = c;
        }
      }
    }
    covered_ = 0;
    for (int q = 0; q < N; q++)
      if ((cand_ >> q & 1) && in_band_(chan_(q, h), best_hz, bw, -EDGE_HZ))
        covered_ |= 1ULL << q;
    plan_ch_ = -1;
    plan_hz_ = best_hz;
    plan_bw_ = bw;
  }

  bool enabled_{true};
  Mode mode_{Mode::SEARCH};
  double search_hz_{912.38e6}, search_bw_{812e3}, track_bw_{325e3};
  double want_hz_{0}, want_bw_{0}, plan_hz_{0}, plan_bw_{0};
  int plan_ch_{-1};
  uint64_t cand_{0}, covered_{0};
  uint8_t miss_[N]{};
  uint32_t anchor_{0};
  int hop_{0};
  bool heard_{false};
  int misses_in_row_{0};
  int32_t residual_ms_{0};
  uint32_t packets_{0}, locks_{0}, mismatches_{0};
};

}  // namespace neptune_r900
}  // namespace esphome
