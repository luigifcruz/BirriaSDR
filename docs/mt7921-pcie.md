# Receiving MT7921 samples over PCIe

A separate experiment measured 40 MSps complex on one M.2 card using
PCIe. The optional reader accepts raw payloads from a companion Linux
driver and uses the same signed sample decoder as the USB backend.
The library still enumerates USB devices only. The reader does not add
discovery, tuning, gain control or recovery to the library.

## Identifying the test board

The card carried an MT7921A-K sticker. The label alone cannot establish
the card's origin, refurbishment history or compatibility with other
units. The measurements below refer only to this board.

| Observation | Value |
| --- | --- |
| Host | DShanPi A1, RK3576, arm64 Linux `6.1.115-vendor-rk35xx` |
| Bus and driver | M.2 PCIe, `14c3:7961`, `mt7921e` |
| Digital revision and radio ID | `0x79610010` and `0x79728a10` |
| Reference clock | 40 MHz |
| Receive profile | One chain, 5860 MHz center, 5865 MHz test signal |

## Measuring the stream

The external USB Wi-Fi adapter was unplugged for both runs. A local video
application demodulated the operator's PAL signal while the driver checked
the stream. The operator stopped both runs manually.

| Measurement | First run | Second run |
| --- | ---: | ---: |
| Input duration at the nominal rate | 202.84 s | 84.09 s |
| Complex samples | 8,113,750,016 | 3,363,438,592 |
| Host payload rate | 159.997 MB/s | 159.997 MB/s |
| Sequence, slot and queue errors | 0 | 0 |
| Matching tail after stop | 192 KiB | 192 KiB |

The driver timestamps the first and last live events. The rate counts the
payloads between those timestamps, excluding headers and repeated data.
The checks do not establish a bus bandwidth limit or cover every possible
workload. The [bench report](https://github.com/m8n6/mt7921e-sdr/blob/dfe8fb0db2cffa39d4f432c7002d091f7ff58e42/docs/RESULTS.md)
distinguishes the measured lab build from the repackaged service and reader.

## Following the data

The RAM program sends events over the MCU DMA queue. The companion driver
checks event order, queue identity and slot format before passing live
payloads to userspace. The start, repeat and terminal events stay inside
the driver. The program stops if the host stops renewing its lease.

| Event | Payload | Role |
| --- | ---: | --- |
| `0xf4` | 64 bytes | Initial identity and clock check |
| `0xf5` | 8,192 bytes | Live block of 2,048 complex samples |
| `0xf7` | 8,192 bytes | Frozen repeat of each of the last 24 blocks |
| `0xf6` | 128 bytes | Terminal status and counters |

A complete revolution contains 32 blocks. Each complex sample occupies two
little-endian slots with Q first and I second. The upper two bits of each
slot must be clear. The `bs_decode_iq()` function sign extends both values
and emits native signed 16-bit I then Q, with values from −8192 to 8191.

The reader rejects empty input, incomplete revolutions and malformed slots.
Previously emitted revolutions remain on stdout after a later error.
The reader cannot detect a missing whole revolution after the driver removes
the headers. Check the producer's exit status and completion report too.

The [device program](../firmware/mt7921e/pcie_rx.S),
[stream reader](../examples/birria_pcie_rx.c) and
[shared sample decoder](../src/chips/mt7921_frame.c) implement these steps.

## Building and testing offline

Build on Linux with the normal library dependencies and Python 3.10 or
newer. The option defaults to off and installs no new target.

```sh
cmake -S . -B build-pcie -DBIRRIASDR_PCIE_EXAMPLE=ON -DBUILD_TESTING=ON
cmake --build build-pcie --target birria_pcie_rx
ctest --test-dir build-pcie -R pcie_payloads --output-on-failure
```

The [CTest case](../tests/test_pcie_rx.py) generates all 14-bit values in
each lane, crosses a ring boundary and injects bad bits and short reads.
It needs no device. A recorded payload stream without headers can also
be converted locally.

```sh
build-pcie/birria_pcie_rx < capture.qi14 > capture.cs16
```

To reproduce the measured image offline, use GNU binutils 2.42 targeting
`nds32le-elf`. The [assembler script](../firmware/mt7921e/assemble.py)
verifies the transfer checksum and digest. Choose a fresh output path.

```sh
python3 -IB firmware/mt7921e/assemble.py build-pcie/rx.pda
```

## Connecting a live source

The [companion driver and local producer](https://github.com/m8n6/mt7921e-sdr/tree/dfe8fb0db2cffa39d4f432c7002d091f7ff58e42)
are separate from this build. They require a matching kernel and a paired
test board. Review the companion's checks before deciding to use them.

> [!IMPORTANT]
> Live reception temporarily takes the card away from Wi-Fi and can
> require a board reboot. Keep a local console and wired recovery path.

On an already paired reference board with the companion repository in a
sibling directory, run the following pipeline in Bash. The example counts
converted bytes and discards the output.

```bash
set -o pipefail
python3 -IB ../mt7921e-sdr/tools/receive.py --seconds 2 --stdout |
    build-pcie/birria_pcie_rx | wc -c
```

The MT7961 capture and tuning work comes from BirriaSDR. The
[mt7922-sdr project](https://github.com/unstablerobotgf/mt7922-sdr/tree/ae3e8102fdec1ee0094c8238c8a90950da145e81)
by unstablerobotgf informed the ROM startup order and PCIe event transport
on a different chip. The firmware retains both MIT notices.
