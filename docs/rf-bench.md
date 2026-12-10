# Step 2: cabled RF bench with an ADALM-Pluto

This guide takes the simulator from IQ files to a real receiver over coax. Nothing in this setup
radiates. If you remember only one rule: **never attach an antenna to the Pluto's TX port.**

## Parts

| Part | Notes |
|---|---|
| ADALM-Pluto | Rev C or D. The stock firmware covers 1575.42 MHz. |
| 30 dB + 20 dB SMA fixed attenuators | Rated to at least 2 GHz, 1 W or more is plenty |
| SMA DC block | Inner-conductor block, rated to at least 2 GHz |
| 2 short SMA male-male cables | |
| Receiver with an SMA/u.FL antenna input | e.g. a u-blox NEO-M9N breakout |

## Wiring

```
Pluto TX ── cable ── 30 dB ── 20 dB ── DC block ── cable ── receiver ANT input
```

- The DC block goes on the receiver side. Most receivers put 3 to 5 V of antenna bias on their RF
  input, and the Pluto's TX port isn't built to take DC.
- Leave the Pluto's RX port unconnected.
- If your receiver warns about an "antenna short" or "open", that's normal with a DC block. Most
  receivers keep working anyway.

## Build with Pluto support

```bash
sudo apt install libiio-dev          # macOS: brew install libiio
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

CMake prints `libiio found: ADALM-Pluto output enabled`. Plug the Pluto in over USB, and it
appears at `ip:192.168.2.1` (USB networking). You can also use `--pluto usb:`.

## Get a current ephemeris

For a live run with `-t now`, you need today's broadcast ephemeris. Download a daily or hourly
merged navigation file (RINEX 3 `*_MN.rnx`, or RINEX 2 `brdcDDD0.YYn`) from an IGS data center,
such as BKG (igs.bkg.bund.de, under `root_ftp/IGS/BRDC/<year>/<day-of-year>/`) or NASA CDDIS
(free account needed). Then decompress it. The parser reads the GPS records and skips the other
constellations.

A past date (for example the bundled 2022 file) works too, as long as your receiver accepts a
time far from its own clock. Many receivers accept it after a cold start.

## Run

```bash
./build/homesim-gen -e BRDC00WRD_S_20263430000_01D_MN.rnx -t now \
    -l 37.4275,-122.1697,30 -d 600 --pluto --cabled --ext-atten 50
```

The tool refuses to transmit without `--cabled`. It prints its power budget and then streams
until the duration ends. When it stops, or if it's interrupted cleanly, it sets the Pluto back
to maximum attenuation.

### Power budget

Over RF, the receiver supplies its own thermal noise, so `--pluto` turns off the simulated noise
(use `--no-noise` explicitly if you want to be clear about it). The absolute level is then set
by attenuation:

```
power at receiver = Pluto full-scale (~+5 dBm) + satellite level (dBFS) − Pluto TX atten − external atten
```

`--rx-power` (default −128 dBm for a zenith satellite) and `--ext-atten` (default 50 dB) choose
the Pluto TX attenuation for you. A receiver with a 2 dB noise figure then reports about
174 − 128 − 2 = 44 dB-Hz for the strongest satellites. The +5 dBm full-scale figure is
uncalibrated, so compare the C/N0 your receiver reports and adjust `--rx-power` or
`--pluto-fs-dbm` until they match.

Keep the external attenuation at 40 dB or more. That way, even a misconfigured Pluto at 0 dB
attenuation can't put a strong signal into the receiver or onto the cable.

### Pluto frequency error

The Pluto's 40 MHz crystal is typically within a few ppm, and its tolerance is ±25 ppm. Because
the LO and the sample clock share that reference, the receiver just sees the error as extra
clock drift (1 ppm ≈ 1.6 kHz at L1). Most receivers handle a few ppm. To calibrate, compare the
clock drift your receiver reports on the simulator against the drift it reports on the real sky
(for u-blox, `UBX-NAV-CLOCK clkD`). Then set `--xo-correction` (in Hz on the 40 MHz reference)
to the value that removes the difference.

### Real-time headroom

The writer reports how many times generation fell behind the hardware. At 2.6 Msps with 10
satellites, a laptop runs about 10× faster than real time with 4 threads, so this shouldn't
happen. If it does, lower `-s` (the minimum is 2.084 Msps without a custom FIR), use `-p` to
simulate fewer satellites, or raise `--threads`.

## Without a Pluto: stream elsewhere

`-o -` writes samples to stdout, and `--realtime` paces file or stdout output at the sample rate.
For example, to feed another SDR tool or GNU Radio:

```bash
./build/homesim-gen ... -f sc16 -o - --realtime | your_tool
```
