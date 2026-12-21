#pragma once
// Neptune R900 packet decoder, ported from rtlamr's r900 parser.
//   Chip rate 32768/s; preamble = 16 Manchester zeros, then sync A9 66 69 65.
//   Payload 168 chips = 42 base-6 digits (4 chips each: 0011 0101 0110 1100 1010 1001)
//   = 21 symbols of 5 bits (6*hi+lo, must be <= 31): 16 data + 5 Reed-Solomon parity,
//   RS over GF(32) poly 37, roots a^29..a^33, data padded with 10 zero symbols.
// Fields (MSB first): ID 32, Unkn1 8, NoUse 6, BackFlow 2, Consumption 24, Unkn3 2, Leak 4, LeakNow 2.
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace neptune_r900 {

struct R900Message {
  uint32_t id{0}, consumption{0};
  uint8_t unkn1{0}, nouse{0}, backflow{0}, unkn3{0}, leak{0}, leaknow{0};
};

struct R900Decoder {
  static const uint8_t *gexp() {
    static uint8_t t[62];
    static bool init = false;
    if (!init) {
      int v = 1;
      for (int i = 0; i < 31; i++) {
        t[i] = t[i + 31] = (uint8_t) v;
        v <<= 1;
        if (v & 32)
          v ^= 37;
      }
      init = true;
    }
    return t;
  }
  static uint8_t gmul(uint8_t a, uint8_t b) {
    if (!a || !b)
      return 0;
    static uint8_t lg[32];
    static bool init = false;
    const uint8_t *e = gexp();
    if (!init) {
      for (int i = 0; i < 31; i++)
        lg[e[i]] = (uint8_t) i;
      init = true;
    }
    return e[lg[a] + lg[b]];
  }
  // All five syndromes zero, exactly as rtlamr's field.Syndrome(buf, 5, 29).
  static bool rs_ok(const uint8_t *sym) {
    uint8_t buf[31] = {0};
    for (int i = 0; i < 16; i++)
      buf[i] = sym[i];
    for (int i = 0; i < 5; i++)
      buf[26 + i] = sym[16 + i];
    const uint8_t *e = gexp();
    for (int k = 0; k < 5; k++) {
      uint8_t r = e[(29 + k) % 31], s = buf[0];
      for (int i = 1; i < 31; i++)
        s = gmul(s, r) ^ buf[i];
      if (s)
        return false;
    }
    return true;
  }
  static int digit(uint8_t nibble) {
    switch (nibble) {
      case 0x3: return 0;
      case 0x5: return 1;
      case 0x6: return 2;
      case 0xC: return 3;
      case 0xA: return 4;
      case 0x9: return 5;
      default: return -1;
    }
  }
  // Packet-mode input: the CC1101 matched sync A9 66 in hardware and delivered the next bytes:
  // 69 65 (rest of the sync, not checked) and the 21 payload bytes, one symbol (two 4-chip
  // digits) per byte. Returns false unless every check including Reed-Solomon passes.
  static bool decode(const uint8_t *p, size_t n, R900Message &m) {
    if (n < 23)
      return false;
    uint8_t sym[21];
    for (int i = 0; i < 21; i++) {
      int hi = digit(p[2 + i] >> 4), lo = digit(p[2 + i] & 0xF);
      if (hi < 0 || lo < 0 || hi * 6 + lo > 31)
        return false;
      sym[i] = (uint8_t) (hi * 6 + lo);
    }
    if (!rs_ok(sym))
      return false;
    uint8_t b[80];
    for (int i = 0; i < 16; i++)
      for (int j = 0; j < 5; j++)
        b[5 * i + j] = (sym[i] >> (4 - j)) & 1;
    auto f = [&](int from, int len) {
      uint32_t v = 0;
      for (int i = 0; i < len; i++)
        v = (v << 1) | b[from + i];
      return v;
    };
    m.id = f(0, 32);
    m.unkn1 = f(32, 8);
    m.nouse = f(40, 6);
    m.backflow = f(46, 2);
    m.consumption = f(48, 24);
    m.unkn3 = f(72, 2);
    m.leak = f(74, 4);
    m.leaknow = f(78, 2);
    return true;
  }
};

}  // namespace neptune_r900
}  // namespace esphome
