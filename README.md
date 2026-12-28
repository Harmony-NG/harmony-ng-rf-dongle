# Harmony-NG RF dongle

Firmware for an **nRF52840 USB dongle** (Nordic PCA10059 or a compatible clone) that takes the place
of the Harmony Hub's 2.4 GHz radio. With it, a Linux machine running
[harmony-ng-linux](https://github.com/Harmony-NG/harmony-ng-linux) talks to Harmony RF remotes
(Harmony Elite, Companion) the way a Harmony Hub does: pairing, button presses, activity and
config sync, and remote updates over the air.

The dongle shows up as a USB HID device whose reports match the Hub radio's SPI frames. Harmony-NG's
`hub_rf` uses it unchanged through `/dev/hidrawN` (`RF_SPI_DEV`). A CDC serial port gives a
debug console.

Clean-room implementation: written from the protocol documented in
[`docs/HARMONY_RF_PROTOCOL.md`](https://github.com/Harmony-NG/harmony-ng/blob/main/docs/HARMONY_RF_PROTOCOL.md)
and from on-air captures. No Logitech code or firmware is included.

## Status

Verified with a Harmony Elite and `hub_rf` on Linux (aarch64):

| Feature | State |
|---|---|
| Pairing (`hub_rf` pairing API, or the remote's pairing screen) | works, bond kept in flash |
| Remote → Hub (sync requests, buttons press/hold/release, battery, version) | works |
| Hub → remote (activity and config push, time sync, settings) | works, **needs a remote_ui that accepts sub-ID `0x13`** (see below) |
| Remote update over RF (windowed OTA) | works, ~250 chunks/s (331 KB in ~51 s), the remote's own fetch rate |
| Re-hop after the link drops | works (back on the remote's channel within seconds) |
| Companion / screenless remotes | received in the bring-up, pairing not yet tested |

### Hub → remote frame type

A stock Hub sends its frames to a remote with air type `0x12`. The remote's radio chip (CC2544)
keeps air types `0x10`..`0x12` from this dongle to itself, while every other type passes through
unchanged. The dongle therefore sends `0x13`. Harmony-NG's `remote_ui` accepts `0x12` and `0x13`
from [Harmony-NG/harmony-ng#953](https://github.com/Harmony-NG/harmony-ng/pull/953) on. A remote with
an older `remote_ui` pairs and sends, but receives nothing: update it first (over USB, or over RF
from a Harmony Hub).

## Hardware

- nRF52840 Dongle (PCA10059) with Nordic's **Open DFU bootloader** (USB `1915:521f` in DFU mode),
  as shipped. The firmware sits at `0x1000`, the pairings in the last flash page before the
  bootloader (`0x000DF000`).
- LED: blinks every 500 ms while the firmware runs; pulses red in the bootloader.

## Build

Needs the Arm GNU toolchain (`arm-none-eabi-gcc`, tested with 13.3.Rel1), `make` and Python 3.

```sh
git clone --recursive https://github.com/Harmony-NG/harmony-ng-rf-dongle.git
cd harmony-ng-rf-dongle
python3 tinyusb/tools/get_deps.py nrf          # nrfx and CMSIS for TinyUSB
make BOARD=nrf52840dongle                       # _build/nrf52840dongle/harmony-ng-rf-dongle.hex
make BOARD=nrf52840dongle DEBUG_CMDS=1          # with the bring-up console commands
```

The protocol code (pairing, the pipe table, frames to and from the Hub) has host tests that need
only a C compiler: `sh tests/run.sh`.

CI runs them and builds the firmware on every push and attaches `harmony-ng-rf-dongle.hex` and the DFU package
`harmony-ng-rf-dongle-dfu.zip` to the run.

## Releases

Releases are on the [releases page](https://github.com/Harmony-NG/harmony-ng-rf-dongle/releases):
the DFU package to flash, the hex, a hex with the debug commands, and `sha256sums.txt`. A maintainer
makes one by pushing a tag; CI builds and publishes it:

```sh
git tag v0.1.0 && git push origin v0.1.0     # a tag with a dash (v0.2.0-rc1) is a pre-release
```

The console's `v` command shows the version a dongle runs (the tag, or `git describe` for other
builds).

## Flash

1. Put the dongle in the bootloader (`1915:521f`, pulsing red LED, `/dev/ttyACM0`):
   - **Button:** press the small side button (on clones it can sit inside the case).
   - **Software (from running firmware):** send `f\r\n` over the CDC console (115200 8N1) to pulse
     the PCA10059 reset pin via `P0.19` and enter Nordic's Open DFU bootloader without touching
     the dongle:

     ```sh
     stty -F /dev/ttyACM0 115200 raw -echo && printf 'f\r\n' > /dev/ttyACM0
     ```

     Wait a couple of seconds until USB ID `1915:521f` appears as `/dev/ttyACM0`. If a clone's
     bootloader does not enter DFU on a pin reset, `F\r\n` invalidates the application header
     (zeros the initial stack pointer at `0x00001000`) and calls `NVIC_SystemReset()`, forcing
     the bootloader to stay in DFU mode until you flash a new package. (Use `f` first; only use
     `F` as a fallback because it clears the app until DFU completes.)
2. Take the DFU package from the latest release (or make it from your build) and flash it:

```sh
pip install nrfutil==6.1.7      # needs Python 3.9 (or: uv tool install --python 3.9 nrfutil==6.1.7);
                                # Nordic's newer nrfutil with nrf5sdk-tools works as well
nrfutil pkg generate --hw-version 52 --sd-req 0x00 --debug-mode \
    --application _build/nrf52840dongle/harmony-ng-rf-dongle.hex harmony-ng-rf-dongle-dfu.zip
nrfutil dfu usb-serial -pkg harmony-ng-rf-dongle-dfu.zip -p /dev/ttyACM0
```

Pairings survive a firmware update.

## Using it with Harmony-NG on Linux

harmony-ng-linux ([Harmony-NG/harmony-ng-linux#16](https://github.com/Harmony-NG/harmony-ng-linux/pull/16)) installs a udev rule that links the dongle to `/dev/harmony-rf` and starts
`hub_rf.service` with `RF_SPI_DEV=/dev/harmony-rf` (and `RF_PAIR_BUTTON_DEV=none`, as a PC has no
Pair button). Pair a remote from the web UI or with
`curl -X POST 'http://127.0.0.1:8092/api/rf/pair?slot=1'`, then start pairing on the remote.

USB ID: `cafe:4012` for now (TinyUSB's test vendor ID). A proper VID/PID will replace it; the udev
rule has to change with it.

## USB interface

**HID** (vendor page `0xFF00`), the Hub radio's frames as reports:

| Report | Size (with ID) | Direction | Use |
|---|---|---|---|
| `0x10` | 7 | both | HID++ short: radio commands (version, pairing lock, unpair, power mode) |
| `0x11` | 20 | both | HID++ long: pipe table reads (`83 B5 2x/3x`) |
| `0x12` | 30 | both | Hub data frames: `12 <slot> <hdr> <msg> <flags> <payload>` |
| `0x20` | 32 | in | link events, TX status (`20 <slot> 42 ..`), NAKs |

HID++ commands addressed to the radio (device index `0xFF`) are answered by the dongle itself and
never go on air.

**CDC console** (115200 8N1, line based):

| Command | Does |
|---|---|
| `v` | firmware version |
| `s` | status: channel, hopping, frame and ACK counters |
| `l` | paired remotes (pipe, address prefix, EQuad id, name, link) |
| `c<ch>` / `h` | fix the channel / toggle hopping |
| `p` | last received frame |
| `n` | toggle the frame log (every frame with pipe, length and bytes) |
| `o` | open pairing for 30 s |
| `u` | bootloader and retention registers |
| `f` / `F` | enter the bootloader (reset pin through P0.19, PCA10059 / invalidate the app) |
| `z ERASE` | erase all pairings |

With `DEBUG_CMDS=1` there are also radio parameter, raw ACK payload (`Q`) and byte sweep (`W`)
commands, used to work out the protocol; `?` lists them.

## Radio summary

- 2 Mbps GFSK, ESB with dynamic payload length (9-bit PCF), CRC-16/CCITT, no whitening.
- Pairing address `0xBB0ADCA575`; after pairing each remote uses the dongle's 4-byte Hub address
  plus its own 1-byte prefix. Remotes are polled through ACK payloads: every Hub → remote frame
  rides in the ACK to a remote's frame, sent with the hardware turnaround (~130 µs).
- Channel hopping until a remote is heard, then locked; after 1.5 s of silence the dongle hops
  again.

Details: [`docs/HARMONY_RF_PROTOCOL.md`](https://github.com/Harmony-NG/harmony-ng/blob/main/docs/HARMONY_RF_PROTOCOL.md), section 7.

## License

MIT, see [LICENSE](LICENSE). TinyUSB (MIT) and Nordic nrfx (BSD-3-Clause) are fetched at build time.
