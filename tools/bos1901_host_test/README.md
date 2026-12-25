# BOS1901 host regression

Run from the repo root on a Linux host with GCC (or a compatible C compiler):

```sh
sh tools/bos1901_host_test/run.sh
```

This builds the actual BOS1901 driver + ESP-IDF SPI adapter against a mock SPI
transport, with address and undefined-behavior sanitizers. It verifies repeated
TX (including the >64-word fallback and failed transfers), byte order, all 210,600
FIFO index/space combinations for periods 1..80, four independent channel
cursors, invalid samples, and error propagation; it also syntax-checks the
bench entry point for single-channel and four-channel masks at 1000 Hz, and
verifies the 100 Hz tick profile is rejected. Mock headers do not
emulate ESP-IDF timing, the physical chip or a real DMA engine. In a sandbox
where LeakSanitizer cannot trace processes, run with
`ASAN_OPTIONS=detect_leaks=0` (address/UB checks remain enabled).

## Why vibration could be corrupted

1. Previously the adapter byte-swapped the user's sample array in place.
   The second transmission could turn a FIFO sample such as 0x016E into
   0x6E01 on the wire, addressing PARCAP instead of FIFO. It now encodes a
   separate transmit buffer.
2. The refill algorithm previously wrapped at most once. A 40-word period,
   cursor 39 and 63 free slots caused a second transfer of 62 words from a
   41-word array. The new bounded burst builder wraps on every sample and
   advances the cursor only on success.
3. Previously read errors were discarded and treated as valid FIFO status.
   Read and write failures now propagate; an uncertain bus failure halts
   the bench stream rather than blindly retrying.

## Board validation (not yet performed)

The existing `src/hand_test/device_related/main.single_motor_vibration_test`
is still a manually selected bench source (see the project's test layout).
The bench requires `CONFIG_FREERTOS_HZ=1000` (1 ms tick). The existing
`sdkconfig.hand_firmware` already uses 1000 Hz; `sdkconfig.hand_test`
uses 100 Hz. If manually selecting this source in the test environment,
set its effective SDK config to 1000 Hz before building. The other test
profiles are deliberately unchanged. The original 100 Hz code used
`vTaskDelay(pdMS_TO_TICKS(1))`, which truncated to zero and yielded;
rounding it up to 10 ms would exceed the 8 ms FIFO duration. The compile-time
guard prevents either configuration mistake in this bench. A 1 ms tick is
not proof of meeting the worst-case service deadline on the hardware.

Default mask `0x4` selects the original device index 2, with the existing
200 Hz / nominal 20–60 V stimulus, **not** increased output. Only after verifying
the actuator and supply ratings, try a second channel, then explicitly select
`BOS1901_TEST_CHANNEL_MASK=0xF` for all four channels on a guarded bench.
The channel mask is a compile-time setting, not automatically enabled in the
main firmware. Do not use the prototype as a navigation safety aid until
hardware validation succeeds.

* Capture MOSI/SCLK/CS and confirm every FIFO sample has a zero address nibble,
  actual period and continuous servicing for each CS. Check FIFO empty/full,
  error status, and worst-case service interval against 64/8000 = 8 ms.
  Shared SPI bus raw bit rate is not the same as measured service latency.
* Compare one and four channels using identical waveform and load conditions.
  Check supply voltage/current, and use a properly rated differential probe
  for the high-voltage differential piezo outputs. Do not exceed the actuator
  ratings. If a disable write fails, the hardware output is uncertain: stop
  the test and safely power down.
* If waveform is electrically correct but felt vibration remains weak, verify
  the actual piezo model, allowed voltage, resonance and mechanical mounting.
  The existing SQ/UPI/LMI settings, voltage conversion, and power architecture
  have not been re-calibrated against the exact board/datasheet. Do not assume
  they are correct or increase drive voltage based on a host test.
