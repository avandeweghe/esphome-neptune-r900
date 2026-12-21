# esphome-neptune-r900

An ESPHome external component that reads **Neptune R900** water meter radios (E-Coder R900i,
ProCoder with R900, and others) with an ESP32 and a **CC1101** 868/915 MHz module. You don't
need an SDR or rtlamr.

The R900 broadcasts unencrypted packets on 911–919 MHz every 14 seconds. They carry
consumption, leak, backflow and no-use flags. This component:

- **Decodes** each packet. It is a port of [rtlamr](https://github.com/bemasher/rtlamr)'s r900
  parser, with the full Reed-Solomon check. The CC1101 runs in OOK packet mode, so the hardware
  finds the sync word and recovers the clock.
- **Follows the frequency hopping.** The meter sends each packet on a new channel, out of 50, in
  a fixed order. A CC1101 parked on one frequency hears only about 1 transmission in 10. With
  hop following on, the component works out where the meter is in that order and retunes the
  radio to each next channel, so it can hear nearly every transmission. The channel list and
  hop order come from [Entropy512/r900_esphome](https://github.com/Entropy512/r900_esphome).

## Usage

```yaml
external_components:
  - source: github://avandeweghe/esphome-neptune-r900@main
    components: [neptune_r900]

cc1101:
  id: transceiver
  # ... OOK, 32768 baud, packet mode, 23-byte packets, sync A9 66: see example.yaml

neptune_r900:
  id: r900
  cc1101_id: transceiver
  meter_id: 1234567890        # optional; can also be set at run time with set_meter_id()
  hop_following: true         # default true
  search_frequency: 912.38MHz # where to wait for the first packet
  search_bandwidth: 812kHz    # filter while searching and acquiring
  track_bandwidth: 325kHz     # filter once locked
  on_message:
    then:
      - lambda: |-
          // m.id, m.consumption, m.nouse, m.backflow, m.leak, m.leaknow, m.unkn1, m.unkn3
          // rssi (dBm); mine = m.id is meter_id
          if (mine) id(water).publish_state(m.consumption * 0.001);
```

[`example.yaml`](example.yaml) is a complete device: an ESP32-C3 SuperMini wired to a CC1101.
It includes HA entities for consumption, leak, backflow and no-use, signal strength, hop
status, and a meter discovery mode that lists every R900 in range.

Run-time methods: `set_meter_id()`, `set_hop_following()`, `set_search_frequency()`,
`set_search_bandwidth()` and `set_track_bandwidth()`. Status: `hop_status()` returns
"searching", "acquiring (n guesses)" or "locked, ch N (f MHz)". Also `tuned_frequency()` and
`tracker().residual_ms()`, which is how far the last packet landed from its predicted 14 s slot.

## How hop following works

- **Channels:** 50 channels, 131.072 kHz apart. There are 17 from 911.088 MHz and 33 from
  914.857 MHz, with a gap around 914 MHz.
- **Timing:** one transmission and one hop every 14 s, so the full sequence repeats every 700 s.
- **Searching:** listen on `search_frequency` with the wide filter until the meter is heard.
- **Acquiring:** the first packet could have come from any channel inside the filter. Each of
  those channels is a guess about where the meter is in its sequence. For every following hop,
  the radio is centred so it covers about half of the guesses' predicted channels. A packet rules
  out the other half; silence counts a miss against the covered half, and two misses drop a
  guess. When one guess is left, the tracker is locked.
- **Locked:** just before each transmission is due, tune the narrow filter to the predicted
  channel. Every packet re-anchors the timing. After 10 missed hops in a row, go back to
  searching.

The hop order was reverse engineered on one meter. If yours differs, the tracker keeps
failing to lock and you get about the old fixed-frequency rate. Turn hop following off in
that case.

## Tests

```sh
g++ -O2 -std=c++17 tests/decode_test.cpp -o decode_test && ./decode_test
g++ -O2 -std=c++17 tests/hop_sim.cpp -o hop_sim && ./hop_sim
```

`hop_sim` simulates a hopping meter with lost packets, clock error and channel-list error. It
compares how many packets the tracker hears against a fixed frequency.

## License

MIT
