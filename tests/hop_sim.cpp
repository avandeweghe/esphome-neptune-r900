// Offline simulation of HopTracker: a meter hops per the sequence every ~14 s; the radio hears a
// transmission when the channel lies inside its filter (with some probability), and the tracker
// retunes. Compares packets heard against sitting on one frequency.
#include <cstdio>
#include <algorithm>
#include <random>
#include "../components/neptune_r900/hop_tracker.h"
using esphome::neptune_r900::HopTracker;

struct Result { int sent, heard, fixed_heard; uint32_t lock_ms; };

static Result run(unsigned seed, bool wrong_model, double chan_err_hz, double clock_ppm, double p_rx,
                  int hours) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0, 1);
  std::uniform_int_distribution<int> phase_d(0, 49);
  int order[50];
  for (int i = 0; i < 50; i++) order[i] = HopTracker::sequence()[i];
  if (wrong_model) std::shuffle(order, order + 50, rng);
  int phase = phase_d(rng);
  const double period = 14000.0 * (1 + clock_ppm * 1e-6);
  double t0 = u(rng) * 14000 + 5000;
  HopTracker tr;
  double tuned_hz = 912.38e6, tuned_bw = 812e3;
  tr.set_search(tuned_hz, tuned_bw);
  Result r{0, 0, 0, 0};
  const uint32_t end = hours * 3600000u;
  int k = 0;
  double next_tx = t0;
  for (uint32_t now = 0; now < end; now += 20) {
    if (tr.update(now)) {
      tuned_hz = tr.want_hz();
      tuned_bw = tr.want_bw();
    }
    if (now >= next_tx) {
      const int ch = order[(phase + k) % 50];
      const double f = HopTracker::channel_hz(ch) + chan_err_hz;
      r.sent++;
      const bool rx = u(rng) < p_rx;
      if (rx && std::fabs(f - 912.38e6) <= 406e3) r.fixed_heard++;
      if (rx && std::fabs(f - tuned_hz) <= tuned_bw / 2) {
        r.heard++;
        tr.on_packet(now, tuned_hz, tuned_bw);
      }
      if (!r.lock_ms && tr.mode() == HopTracker::Mode::LOCKED) r.lock_ms = now;
      k++;
      next_tx = t0 + k * period + (u(rng) - 0.5) * 200;  // +-100 ms jitter
    }
  }
  return r;
}

int main() {
  struct C { const char *name; bool wrong; double err, ppm, p; };
  C cases[] = {
      {"ideal", false, 0, 0, 1.0},
      {"90% reception", false, 0, 0, 0.9},
      {"70% reception", false, 0, 0, 0.7},
      {"channel list off 50 kHz", false, 50e3, 0, 0.9},
      {"meter clock +300 ppm", false, 0, 300, 0.9},
      {"meter clock -1000 ppm", false, 0, -1000, 0.9},
      {"WRONG hop model", true, 0, 0, 0.9},
  };
  int fails = 0;
  for (auto &c : cases) {
    long sent = 0, heard = 0, fixed = 0;
    double lock_min = 0;
    int locked_runs = 0;
    for (unsigned s = 1; s <= 20; s++) {
      Result r = run(s, c.wrong, c.err, c.ppm, c.p, 3);
      sent += r.sent, heard += r.heard, fixed += r.fixed_heard;
      if (r.lock_ms) lock_min += r.lock_ms / 60000.0, locked_runs++;
    }
    const double gain = (double) heard / fixed;
    printf("%-26s tracked %5.1f%%  fixed %5.1f%%  (x%.1f)  locked %2d/20 runs, avg %.1f min to lock\n", c.name,
           100.0 * heard / sent, 100.0 * fixed / sent, gain, locked_runs, locked_runs ? lock_min / locked_runs : 0);
    if (c.wrong ? gain < 0.7 : (gain < 3 || locked_runs < 20)) fails++, printf("  ^ FAIL\n");
  }
  printf(fails ? "FAILED (%d)\n" : "ALL PASS\n", fails);
  return fails != 0;
}
