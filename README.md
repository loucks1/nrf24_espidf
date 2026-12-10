# ESPHome nRF24L01 Component

This component provides a bridge between **ESPHome** and the **nRF24L01+** 2.4GHz wireless transceiver. It abstracts the SPI communication and provides a high-level C++ API for sending and receiving data packets while staying integrated with the ESPHome lifecycle.

## Features
* **Full SPI Integration:** Uses the standard ESPHome SPI bus.
* **Configurable Power Levels:** Supports `MIN`, `LOW`, `HIGH`, and `MAX` power settings.
* **Variable Data Rates:** Supports 250Kbps, 1Mbps, and 2Mbps.
* **Payload Management:** Support for dynamic payloads and ACK payloads.
* **Callback System:** Easily hook into incoming data events via `add_on_data_callback`.

## Interoperability with Arduino (TMRh20 RF24)

This component has been tested on hardware against the [TMRh20 RF24 library](https://github.com/nRF24/RF24) running on Arduino, in both directions:

- **RF24 (Arduino) transmitting → this component (ESPHome) receiving**
- **This component (ESPHome) transmitting → RF24 (Arduino) receiving**

An Arduino↔Arduino run with the same settings served as a control. All runs used one shared configuration, so the two libraries were compared on identical terms:

| Setting | Value |
| :--- | :--- |
| Channel | 76 (2476 MHz) |
| Data rate | 1 Mbps |
| PA level | LOW |
| CRC | 16-bit |
| Address | 5 bytes, `E1 F0 F0 F0 F0` |
| Payload | Fixed 32 bytes, dynamic payloads off |
| Auto-ack | On, retries (5, 15) |

Payload format for the test and the examples: a little-endian `uint32` sequence number followed by the text `HELLO_NRF24`, zero-padded to 32 bytes.

Results (2026-11-23, ESP32 nodes ~5 ft apart):

- Control, RF24 ↔ RF24: **187 consecutive packets, zero loss**
- RF24 TX → ESPHome RX: **131 consecutive packets with no sequence gaps** (the only losses in the run were one brief cluster matching TX-side failures, consistent with interference — channel 76 overlaps the Wi-Fi band)
- ESPHome TX → RF24 RX: **184+ consecutive packets, every transmission acknowledged, zero failures**

Both directions were re-run successfully on 2026-11-26 against the current `main`, with the same two nodes reflashed into the opposite roles between runs — the ESPHome node transmitted in one run and received in the other, and the Arduino node did the reverse. Paired, ready-to-flash examples for both platforms are in [`examples/`](examples/). [`examples/README.md`](examples/README.md) has the pairing table, how to judge a run, and the note about power-cycling a radio whose registers survived a reflash.

Scope of this testing: fixed 32-byte payloads with dynamic payloads off, and single-role nodes (a node is a dedicated transmitter or receiver for the whole boot; the role changes above were done by reflashing between runs). Other data rates, dynamic payloads, and listen-then-transmit role swapping within one boot have not been hardware-tested for interop. The examples use the byte-array address form so the on-air byte order is visible in the code. The `uint64_t` overloads write those same register bytes for the little-endian value of that array (`0xF0F0F0F0E1ULL` for `E1 F0 F0 F0 F0`); see [Addresses](#addresses).

---

## Addresses

`open_writing_pipe` and `open_reading_pipe` each have a byte-array overload and a `uint64_t` overload.

The byte-array overloads write bytes in array order. `open_writing_pipe(const uint8_t *)` writes `addr_width_` bytes (default 5) to `TX_ADDR` and `RX_ADDR_P0`. `open_reading_pipe` writes `addr_width_` bytes for pipes 0 and 1, and the first byte only for pipes 2–5. Pipes 2–5 share the remaining address bytes with pipe 1. A width of 3 or 4 leaves the unused high bytes of a 5-byte register untouched. On-air, the radio uses only `addr_width_` bytes, so a caller that passes a 5-byte buffer after `set_address_width(3)` still transmits the first three bytes.

The `uint64_t` overloads expand the integer into a 5-byte buffer, low byte at index 0, then call the byte-array overload. That is the same LSB-first order as Arduino RF24. `open_writing_pipe(0xF0F0F0F0E1ULL)` and the byte array `{0xE1, 0xF0, 0xF0, 0xF0, 0xF0}` both program `E1 F0 F0 F0 F0`. For pipes 2–5 the stored byte is index 0, the low byte of the integer.

### `uint64_t` addresses written before the LSB-first change

Those overloads used to fill the same 5-byte buffer from the other end: the low byte of the integer landed at index 4. A `uint64_t` that depended on that order now programs a different on-air address. Two nodes that both run this component and pass the same `uint64_t` still agree with each other. A node still on the old firmware does not agree with current `main` when the address bytes are not a palindrome (`0x5555555555ULL` is the same either way). A constant that was byte-reversed to compensate for the old order should be written in the RF24 order above.

The byte-array overloads write the same bytes they always did. To keep the old on-air bytes from a `uint64_t` call, pass that byte sequence to the byte-array overload, or pass the `uint64_t` whose LSB-first expansion is the old 5-byte image. That integer is the old five bytes reversed: the old index 0 becomes the new low byte, through old index 4 as the new high byte. Pipes 2–5 follow the same reversal, because they store index 0.

`0x060406ULL` used to be written `00 00 06 04 06`. `0x0604060000ULL` writes those bytes now. The three data bytes `06 04 06` are a palindrome, so reversing them leaves them in place and the two leading `00` bytes move to the low end of the integer, which is a 16-bit left shift. A 3-byte value that is not a palindrome does not survive that shift. `0x010203ULL` used to be written `00 00 01 02 03`; `0x0102030000ULL` writes `00 00 03 02 01`, and the reversed integer `0x0302010000ULL` writes the old bytes. The same reversal covers a full 5-byte value: `0xE1F0F0F0F0ULL` used to be written `E1 F0 F0 F0 F0`, and `0xF0F0F0F0E1ULL` writes that sequence now.

---

## Hardware Setup

| nRF24L01 Pin | ESP32/ESP8266 Pin | Notes |
| :--- | :--- | :--- |
| **VCC** | 3.3V | **Important:** Requires a stable 3.3V source (use a capacitor). |
| **GND** | GND | |
| **CE** | Any GPIO | Configured via `ce_pin`. |
| **CSN** | Any GPIO | Configured via `cs_pin` on the `nrf24:` block. |
| **SCK** | SPI SCK | Hardware SPI Clock. |
| **MOSI** | SPI MOSI | Hardware SPI Master Out Slave In. |
| **MISO** | SPI MISO | Hardware SPI Master In Slave Out. |

---

## YAML Configuration

Load the component from this repository at ref `main`:

```yaml
external_components:
  - source: github://loucks1/nrf24_espidf@main
    components: [nrf24]
```

`github://loucks1/nrf24_espidf@main` is ESPHome's shorthand for that GitHub repository and ref. The component is `components/nrf24`, the folder ESPHome searches when the repository has a top-level `components` directory.

Add the bus and the radio:

```yaml
spi:
  clk_pin: GPIO18
  mosi_pin: GPIO23
  miso_pin: GPIO19

nrf24:
  id: my_nrf24
  cs_pin: GPIO5                       # Required
  ce_pin: GPIO17                      # Required
  channel: 76                         # Optional, default 76, range 0-125
  rf_data_rate: 1MBPS                 # Optional, default 1MBPS: 250KBPS, 1MBPS, 2MBPS
  pa_level: MAX                       # Optional, default MAX: MIN, LOW, HIGH, MAX
  high_frequency_polling: false       # Optional, default false
```

`spi_id` selects the bus when the configuration has more than one `spi:` entry. `data_rate` is the SPI clock and `spi_mode` is the SPI mode; with both omitted the device stays at 1 MHz, mode 0, MSB first. `rf_data_rate` is the on-air rate.

## RF24 v1.6.2 parity

The C++ API follows [TMRh20/RF24 v1.6.2](https://github.com/nRF24/RF24/tree/v1.6.2) (`b11ffc3`) where that does not change the on-air cadence Directolor already uses. `set_tx_pipelining(false)` is the default. With it left off, `write_fast` still does the historical pulse: CE low, a CONFIG read and a CONFIG write that clears `PRIM_RX`, a STATUS clear of `TX_DS`/`MAX_RT`, a FEATURE read (and a FEATURE write only when `EN_DYN_ACK` is missing) on a multicast call, the payload bytes, then CE high and the 130 µs wait inside `ce(true)`. It still returns `true`. A static payload shorter than `payload_size_` is now zero-padded up to that size; Directolor passes `get_payload_size()`, so its SPI payload is the same length as before.

This table has not been re-run on hardware. The interop numbers above were recorded against `main` before this branch.

| Area | RF24 v1.6.2 | This component |
| :--- | :--- | :--- |
| `writeFast` | CE stays high. Blocks only while `TX_FULL`. Returns false on `MAX_RT`. | Same when `set_tx_pipelining(true)`. Default off keeps the historical pulse and always returns true. The pipelined wait also returns false after 95 ms so a stuck FIFO cannot block the ESPHome loop, and it calls `yield()` while it waits. |
| `startFastWrite` / `startWrite` | Load a padded payload. Fast-write leaves CE high with no 130 µs delay. `startWrite` pulses CE for 10 µs on a fast MCU and returns false if `TX_FULL`. | `start_fast_write` / `start_write`. Neither is used by `write()` or by default `write_fast`. |
| `write` | `startFastWrite`, then CE low, clear all IRQs. | Unchanged historical pulse and 95 ms status wait. Not switched by the pipelining flag. |
| `writeBlocking` | Block while `TX_FULL`, `reUseTX` on `MAX_RT` until timeout, then queue with CE left high. Returns immediately. | `write_blocking` follows that. Also returns false if the FIFO stays full for the whole timeout without `MAX_RT`, and yields while it waits. |
| `txStandBy()` | Wait until `TX_EMPTY`. On `MAX_RT`, CE low, flush, return false. No timeout unless failure-handling is compiled in. | `tx_standby()` is `tx_standby(95, false)`. On `MAX_RT` it pulses CE and keeps waiting until 95 ms, then flushes. Success still drops CE and clears `TX_DS`/`MAX_RT`. |
| `txStandBy(timeout, startTx)` | `startTx` calls `stopListening` and raises CE. On `MAX_RT`, pulse CE until timeout. | Same retry. `start_tx` uses `stop_listening` and raises CE with no 130 µs wait. An overall timeout still applies if `MAX_RT` never asserts. |
| `stopListening` | CE low, `txDelay`, flush TX if ack payloads are on, clear `PRIM_RX`, write the cached TX address to `RX_ADDR_P0`, enable pipe 0. | Same, including `txDelay` (280 µs at 1 Mbps, 240 µs at 2 Mbps, 505 µs at 250 kbps). Does **not** close pipes 1–5. |
| `stopListening(uint64)` | Cache that address, stop listening, write `TX_ADDR`. | `stop_listening(uint64_t)` and the existing `const uint8_t *` overload. A null pointer still only stops listening. |
| `startListening` | `powerUp`, set `PRIM_RX`, clear IRQs, CE high. Restore pipe 0's RX address, or close pipe 0 if it was never opened for reading. | Same. `ce(true)` still waits 130 µs so RX has settled when the call returns. `power_up` adds no delay when the radio is already up. |
| `_init_radio` | Retries (5, 15), 1 Mbps, FEATURE 0, DYNPD 0, EN_AA 0x3F, EN_RXADDR 3, channel 76, payload 32, address width 5, IRQs masked, CRC-16, success from CONFIG readback, P-variant detect. | `soft_reset` does that, then reapplies the stored YAML channel, data rate, and PA level (LNA on), and the stored CRC / auto-ack / retry / payload / address-width values. Defaults match RF24: retries (5, 15), CRC-16, IRQs masked. A later `soft_reset` (watchdog) restores pipe addresses, the pipe mask, dynamic/ack features, and listening mode. |
| CONFIG access | Shadow. `powerUp` skips the write and the 5 ms wait when `PWR_UP` is already set. | Same shadow. Invalidated when `is_chip_connected()` fails, at the start of `soft_reset`, and on the watchdog path. The default `write_fast` pulse still reads CONFIG from the chip. |
| `isChipConnected` | `SETUP_AW == addr_width - 2`. | `is_chip_connected`. `is_ready()` is the last init/watchdog result and does not touch SPI. |
| Register SPI | One transfer per single-byte read or write. | Single-byte `read_register` / `write_register` are one 2-byte `transfer_array` (command + value). The command's MISO byte is STATUS. |
| Payload | Static writes and reads are clamped to `payload_size` and padded. `getDynamicPayloadSize` of 0 or >32 flushes RX and returns 0. | Same. `read` clocks out and discards the pad bytes. |
| Ack / dynamic | `enableAckPayload` sets `EN_ACK_PAY`, `EN_DPL`, and DYNPD on pipes 0 and 1. `disableDynamicPayloads` writes FEATURE 0. `setAutoAck(false)` disables ack payloads. `writeAckPayload` returns bool. | Same. `enable_dynamic_ack()` sets `EN_DYN_ACK` (RF24's `enableDynamicAck`). Default `write_fast(..., true)` still sets that bit itself. |
| Limits | Channel 0–125, payload 1–32, retries clamped to 15, `setPALevel` LNA defaults on. | Same. `set_address_width` accepts only 3, 4, or 5 and leaves the previous width alone otherwise. |
| `reUseTX` | CE low, clear `MAX_RT`, `REUSE_TX_PL`, CE high. | `reuse_tx()`. `reuse_tx_pl()` remains the command alone. |
| `available` | RX FIFO not empty, from `FIFO_STATUS`. | Unchanged: `STATUS` pipe field `111` means empty, and a stuck `RX_DR` is cleared. Pipe `111` is the datasheet's empty encoding. |
| Status | `update` is a 1-byte NOP. `clearStatusFlags` / `setStatusFlags` / `getStatusFlags`. `getARC`. `rxFifoFull`. `isFifo(tx)` and `isFifo(tx, empty)`. `toggleAllPipes`. | `update`, `clear_status_flags`, `set_status_flags`, `get_status_flags`, `get_arc`, `rx_fifo_full`, `is_fifo`, `toggle_all_pipes`. |
| Not ported | `startConstCarrier` / `stopConstCarrier`, `sprintfPrettyDetails`, `encodeRadioDetails`, `errNotify` / `failureDetected`. | The 15 s watchdog plus `soft_reset` covers a dead radio. `print_details`, `print_status`, and `print_observe_tx` log through ESPHome instead of `printf`. `test_carrier` and `test_rpd` both read register 0x09, as in RF24. |

`open_writing_pipe` still sets `ERX_P0` after writing the address. RF24 enables that bit in `stopListening` only. Keeping it means a transmit that never called `stop_listening` can still hear an ACK.

## Receive polling and transmission

The component reads up to three queued packets per loop. Set
`high_frequency_polling: true` to request ESPHome's high-frequency loop mode while
the radio is initialized, listening, and has data callbacks. This option defaults
to `false`; enabling it increases CPU activity and power consumption. The request
is released on the next component loop when callback-based reception is inactive,
including after `power_down()`, or the option is disabled. Batches are bounded by
the hardware FIFO depth so continuous traffic cannot monopolize a loop iteration.

`write()` waits for the TX-complete or maximum-retry status bit, with a 95 ms
timeout. Failure lowers CE and flushes the unsent TX payload without discarding
queued RX packets. It uses the historical CE pulse, not the pipelined writer.
Multicast writes on that path enable `EN_DYN_ACK` before using the NO_ACK
payload command. Successful NO_ACK transmission does not confirm reception by
the destination.

`write_fast` follows that same pulse and returns `true` until
`set_tx_pipelining(true)`. After that it matches RF24 `writeFast`: CE stays
high across packets, the call blocks only while the TX FIFO is full, and it
returns `false` when the previous payload hit `MAX_RT` (or when that wait
exceeds 95 ms). Pipelined multicast does not turn on `EN_DYN_ACK` by itself;
call `enable_dynamic_ack()` once before those writes. `tx_standby()` still
ends a burst.

`tx_standby()` waits until the TX FIFO is empty, using a 95 ms budget.
`tx_standby(timeout, start_tx)` uses `timeout` milliseconds. With `start_tx`
true, it calls `stop_listening()` and raises CE without the 130 µs `ce(true)`
wait. On `MAX_RT` both overloads clear the flag, pulse CE low then high, and
keep waiting until the budget expires. They then lower CE and clear `TX_DS`
and `MAX_RT`. If the FIFO never empties they return `false` and flush unsent
TX data, preserving queued RX data. `write_blocking()` no longer waits for
the FIFO to drain; it only blocks while the FIFO is full, reuses the current
payload on `MAX_RT`, then queues the new payload and returns.

`mask_irq(tx_ok, tx_fail, rx_ready)` uses `true` to mask the corresponding IRQ
and `false` to unmask it, preserving the other CONFIG bits via the CONFIG
shadow. `is_fifo(tx)` selects TX with `true` or RX with `false` and reports
empty, occupied, full, or invalid. `is_fifo(tx, check_empty)` answers the
yes/no form from RF24. `is_ack_payload_available()` checks for a payload in
the RX FIFO. `is_ready()` reports the last successful init without a SPI read;
`is_chip_connected()` reads `SETUP_AW` and compares it to `addr_width - 2`.

`write()` and the default `write_fast` set `is_listening_` to `false`, so
receive callbacks stay inactive until `start_listening()`. Pipelined
`start_fast_write` does not change that flag and does not clear `PRIM_RX`;
call `stop_listening()` first, the same way RF24 expects `stopListening()`
before `writeFast`.

`stop_listening()` does not close every reading pipe. It waits `txDelay`,
clears `PRIM_RX`, writes the cached TX address back to `RX_ADDR_P0`, and
enables pipe 0. Pipes 1–5 stay as they were. `start_listening()` restores
pipe 0's RX address when `open_reading_pipe(0, ...)` was used, and otherwise
closes pipe 0. To force the old "only the pipe I open next" mask, call
`toggle_all_pipes(false)` after `stop_listening()` and before
`open_reading_pipe`. `open_writing_pipe` still sets `ERX_P0` after it writes
`TX_ADDR` and `RX_ADDR_P0`. `stop_listening(const uint8_t *)` and
`stop_listening(uint64_t)` cache that address, stop listening, and write
`TX_ADDR`. Listen-then-transmit inside one boot is outside the hardware
interop runs above.

---

## Startup

`setup()` calls `soft_reset()`. The nRF24L01+ keeps its registers across an ESP
reboot or reflash, and `power_down()` / `power_up()` leave those registers in
place, so `soft_reset()` writes the configuration the component stores:

* Detects a P-variant by toggling `FEATURE`, then writes `FEATURE` 0 and `DYNPD` 0.
* Clears the IRQ flags in `STATUS`, then flushes the RX and TX FIFOs.
* Channel, RF data rate, and PA level, from the YAML values (defaults 76, 1 Mbps, and `MAX`). PA level is written with the LNA bit enabled.
* `CONFIG`, checked by reading it back: powered up, all three IRQ masks set, `PRIM_RX` clear, and CRC from `crc_length_`. The default is 16-bit CRC (`EN_CRC` and `CRCO`). 8-bit CRC sets `EN_CRC` only. `disable_crc()` leaves both CRC bits clear and is what a later `soft_reset()` writes. `start_listening()` is what sets `PRIM_RX`. The IRQ masks stop the IRQ pin from asserting; `STATUS` bits used by `write()` and `available()` are unchanged. `mask_irq(false, false, false)` unmasks the pin.
* `EN_RXADDR` = 3 (pipes 0 and 1) unless a previous open/close is being restored by the watchdog.
* Address width (default 5; values other than 3, 4, or 5 are ignored), payload size on all six pipes (default 32, clamped to 1–32), auto-ack (default on, `EN_AA` = `0x3F`), retries (default delay 5, count 15, each clamped to 15), and dynamic payloads (default off).
* `power_up()` writes `PWR_UP` and waits 5 ms only when the CONFIG shadow says the radio is down.

`set_crc_length`, `set_retries`, `set_auto_ack(bool)`, `set_address_width`,
`set_payload_size`, `enable_dynamic_payloads`, and `disable_dynamic_payloads`
store what they were given, and a later `soft_reset()` writes those stored
values. `set_auto_ack(uint8_t pipe, bool)` does not update the stored auto-ack
flag, so the next `soft_reset()` writes the all-pipes value from the last
`set_auto_ack(bool)`, which defaults to on. `set_channel`, `set_rf_data_rate`,
and `set_pa_level` update the radio immediately and leave the stored YAML copies
alone, so the next `soft_reset()` writes the YAML values again. The first
`soft_reset()` writes `EN_RXADDR` = 3 and does not invent pipe addresses; open
pipes after boot as usual. A watchdog `soft_reset()` writes the addresses and
mask captured since boot, instead of leaving whatever the chip still holds.

`soft_reset()` returns false when the CONFIG readback does not match the value
just written (or that value with `PWR_UP` set). `hardware_initialized_` stays
clear, and `is_ready()` is false. Every 15 seconds `loop()` calls
`is_chip_connected()`. A mismatch invalidates the CONFIG shadow and calls
`soft_reset()`. A chip that answers `SETUP_AW` but never finished init is
reset as well. Recovery rewrites the pipe addresses and `EN_RXADDR` captured
from `open_reading_pipe`, `open_writing_pipe`, `close_reading_pipe`,
`toggle_all_pipes`, and `stop_listening`, then calls `start_listening()` if
the radio was listening when the link dropped.