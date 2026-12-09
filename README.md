# homesim-gnss

A from-scratch GNSS signal simulator for home use: testing your own receivers and firmware,
learning how GNSS signals are built, and doing research. It's in the same spirit as commercial
RF constellation simulators, but built from free software and a cheap SDR.

**Status: step 1 of 4.** The software-only GPS L1 C/A generator works. It writes a complex
baseband IQ file that the open-source [GNSS-SDR](https://gnss-sdr.org) receiver decodes to a
position fix within about 0.3 m (mean) of the simulated position.

## Roadmap

1. **Software-only simulator (done).** RINEX ephemeris and a static position go in, and an IQ
   file comes out. Verified with GNSS-SDR.
2. **Cabled RF bench.** Stream the IQ through an ADALM-Pluto into a real receiver over coax
   (see the RF safety section below).
3. **Real-time scenario engine.** Live streaming, moving trajectories, scenario files, a control
   UI, and hardware-in-the-loop with your own receiver firmware.
4. **Expand.** Galileo E1 and BeiDou B1, then impairments (multipath, clock errors,
   interference, spoofing scenarios) and an external 10 MHz reference.

## RF safety (read this before step 2)

Transmitting on GNSS frequencies without authorization is illegal in the US and nearly
everywhere else, even at very low power, and it can disrupt phones, aircraft and emergency
services nearby. This project is designed for **conducted (cabled) use only**:

```
SDR TX ── coax ── 30 dB atten ── 20 dB atten ── DC block ── receiver antenna input
```

- Never attach an antenna to the SDR's TX port.
- Use 40 to 60 dB of fixed attenuation and the SDR's lowest TX gain. The target is about
  −130 dBm at the receiver, which is close to what real satellites deliver.
- Keep the DC block in line. Most receivers put 3 to 5 V of antenna bias on their RF input,
  and that can damage an SDR.
- For any over-the-air test, put both antennas inside a shielded enclosure (an RF test box).

## Build

You need a C++17 compiler and CMake 3.16 or newer. There are no other dependencies.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/homesim-tests
```

## Generate a signal

```bash
./build/homesim-gen -e data/brdc0010.22n -t 2022/01/01,11:30:00 \
    -l 37.4275,-122.1697,30 -d 90 -s 2.6e6 -f sc8 -o sim.bin
```

This writes 90 s of interleaved int8 I/Q at 2.6 Msps, centered on 1575.42 MHz, and prints the
satellites in view with their azimuth, elevation, pseudorange, Doppler and C/N0. Run
`homesim-gen --help` for all the options (output format, PRN selection, C/N0, and switches to
turn off iono, tropo or noise).

`data/brdc0010.22n` is the IGS merged broadcast ephemeris for 2022-01-01. Any RINEX 2 or 3 GPS
navigation file works. Daily `brdc` files are published by IGS data centers such as NASA CDDIS
(free account needed).

## Verify with a software receiver

On Ubuntu 24.04, run `sudo apt install gnss-sdr` once. Then:

```bash
verify/run_gnss_sdr.sh build /tmp/homesim-verify
```

The script generates a scenario, runs GNSS-SDR on it, and compares the NMEA fixes with the
simulated truth. Here's an example result:

```
408 fixes. Mean error: north -0.27 m, east +0.18 m, up -0.80 m
Mean horizontal error 0.32 m, horizontal RMS 2.64 m
PASS
```

## How it works

| Piece | File | What it does |
|---|---|---|
| C/A codes | `src/ca_code.cpp` | G1/G2 LFSR Gold codes for PRN 1 to 32 (IS-GPS-200 Table 3-Ia) |
| Ephemeris | `src/ephemeris.cpp` | RINEX 2/3 parser, Keplerian orbit and satellite clock (IS-GPS-200 Table 20-IV) |
| Atmosphere | `src/atmosphere.cpp` | Klobuchar ionosphere from broadcast coefficients and a Saastamoinen troposphere |
| Nav message | `src/nav_message.cpp` | LNAV subframes 1 to 5 with TLM/HOW, scaled fields and (32,26) Hamming parity |
| Synthesis | `src/synthesizer.cpp` | Signal travel time with the Sagnac correction, code and carrier phase, data bits, C/N0-scaled amplitude, and AWGN |

For each satellite, the receiver at GPS time `t` sees the signal that the satellite sent at its
own clock time `t_sv = t − ρ/c`. Here ρ is the pseudorange: geometric range, minus satellite
clock bias × c, plus ionospheric and tropospheric delay. The code phase and the navigation bit
both come from `t_sv`. The carrier phase is `−ρ_carrier/λ`, which gives the right Doppler
automatically, and the ionosphere advances the carrier while it delays the code. The geometry is
recomputed every 10 ms and interpolated linearly in between.

### Current simplifications

- The receiver is static. Trajectories come in step 3.
- Each satellite uses one ephemeris for the whole run, so keep runs under about 2 hours.
- Subframes 4 and 5 always carry page 18 (iono/UTC) and page 25 (almanac health). There's no
  full almanac yet.
- The simulated receiver clock runs exactly on GPS time.

## License

MIT
