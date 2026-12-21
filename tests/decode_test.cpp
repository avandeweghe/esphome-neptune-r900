// Decoder test: encode random R900 messages the way the meter does (port of rtlamr's
// SymMap/GenCRC), pack them as the CC1101 delivers them and check every field decodes;
// random bytes must never pass. Build: g++ -O2 -std=c++17 tests/decode_test.cpp
#include <cstdio>
#include <random>
#include <vector>
#include "../components/neptune_r900/r900_decode.h"
using namespace esphome::neptune_r900;

static const uint8_t CHIPS[6] = {0x03, 0x05, 0x06, 0x0C, 0x0A, 0x09};

static void encode(const R900Message &m, uint8_t out[23]) {
  std::vector<uint8_t> g{1};  // product of (x + a^i), i = 29..33
  for (int i = 0; i < 5; i++) {
    uint8_t r = R900Decoder::gexp()[(29 + i) % 31];
    std::vector<uint8_t> nx(g.size() + 1, 0);
    for (size_t j = 0; j < g.size(); j++) {
      nx[j] ^= g[j];
      nx[j + 1] ^= R900Decoder::gmul(g[j], r);
    }
    g = nx;
  }
  uint64_t data[2] = {(uint64_t) m.id << 8 | m.unkn1,
                      (uint64_t) m.nouse << 34 | (uint64_t) m.backflow << 32 | (uint64_t) m.consumption << 8 |
                          (uint64_t) m.unkn3 << 6 | (uint64_t) m.leak << 2 | m.leaknow};
  uint8_t sym[21], code[31] = {0};
  for (int i = 0; i < 16; i++)
    code[i] = sym[i] = (data[i >> 3] >> (35 - 5 * (i & 7))) & 31;
  for (int i = 0; i < 26; i++) {
    uint8_t c = code[i];
    for (size_t j = 0; j < g.size(); j++)
      code[i + j] ^= R900Decoder::gmul(g[j], c);
  }
  for (int i = 0; i < 5; i++)
    sym[16 + i] = code[26 + i];
  out[0] = 0x69;
  out[1] = 0x65;
  for (int i = 0; i < 21; i++)
    out[2 + i] = CHIPS[sym[i] / 6] << 4 | CHIPS[sym[i] % 6];
}

int main() {
  std::mt19937 rng(1);
  std::uniform_int_distribution<uint32_t> r32;
  int ok = 0;
  for (int k = 0; k < 2000; k++) {
    R900Message m;
    m.id = r32(rng), m.consumption = r32(rng) & 0xFFFFFF, m.unkn1 = r32(rng), m.nouse = r32(rng) & 63,
    m.backflow = r32(rng) & 3, m.unkn3 = r32(rng) & 3, m.leak = r32(rng) & 15, m.leaknow = r32(rng) & 3;
    uint8_t b[23];
    encode(m, b);
    R900Message o;
    if (R900Decoder::decode(b, 23, o) && o.id == m.id && o.consumption == m.consumption && o.unkn1 == m.unkn1 &&
        o.nouse == m.nouse && o.backflow == m.backflow && o.unkn3 == m.unkn3 && o.leak == m.leak &&
        o.leaknow == m.leaknow)
      ok++;
  }
  std::uniform_int_distribution<int> byte(0, 255);
  int fp = 0;
  for (int k = 0; k < 300000; k++) {
    uint8_t b[23];
    for (auto &v : b)
      v = byte(rng);
    R900Message o;
    fp += R900Decoder::decode(b, 23, o);
  }
  printf("valid packets decoded: %d/2000\nrandom packets accepted: %d/300000\n", ok, fp);
  const bool pass = ok == 2000 && fp == 0;
  printf(pass ? "ALL PASS\n" : "FAILED\n");
  return !pass;
}
