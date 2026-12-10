# homesim-gnss

A from-scratch GNSS signal simulator for home use: testing your own receivers and firmware,
learning how GNSS signals are built, and doing research. It's in the same spirit as commercial
RF constellation simulators, but built from free software and a cheap SDR.

**Status:** The software-only GPS L1 C/A generator works, for static and moving receivers. The
open-source [GNSS-SDR](https://gnss-sdr.org) receiver decodes its output to position fixes
within about 1 m (mean) of the simulated truth. It can stream to an ADALM-Pluto for a cabled RF
bench; see [docs/rf-bench.md](docs/rf-bench.md). That path compiles, but it hasn't been tested
on hardware yet.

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

You need a C++17 compiler and CMake 3.16 or newer. libiio is optional
(`sudo apt install libiio-dev`) and enables ADALM-Pluto output.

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

### Motion, receiver clock and truth output

```bash
# Drive a 200 m circle at 20 m/s around the -l point, with a receiver clock that starts
# 0.5 ms ahead and runs 0.5 ppm fast, and write the truth at 10 Hz.
./build/homesim-gen -e data/brdc0010.22n -t 2022/01/01,11:30:00 -l 37.4275,-122.1697,30 \
    --circle 200,20 --clock-bias 0.0005 --clock-drift 0.5 --truth run1 -d 90 -o sim.bin
```

- `--traj FILE` loads any trajectory from a CSV file with a `t,lat,lon,height` header (degrees
  and meters) or a `t,x,y,z` header (ECEF meters), where `t` is seconds from the start. Points
  are joined with a smooth spline, so the Doppler has no steps. 10 to 100 Hz input is plenty.
- `--clock-bias` and `--clock-drift` model the receiver's clock error. Drift is also how you'll
  emulate an SDR's oscillator error in step 2.
- `--truth PREFIX` writes `PREFIX_rx.csv` (receiver position, velocity and clock) and
  `PREFIX_obs.csv` (per satellite: az/el, range, pseudorange, carrier range, Doppler, C/N0, IODE,
  and iono/tropo delays). Use these to score your own receiver's output.

Satellites rise and set during long runs: visibility and power are re-evaluated every second.
Each satellite also hands over to the next broadcast ephemeris at a 30 s frame boundary, just
like the real ones do.

### Output options

- `-o -` writes to stdout, and `--realtime` paces the output at the sample rate.
- `--threads N` renders satellites in parallel. The default is the machine's hardware threads, up
  to 8.
- `--pluto [URI] --cabled` transmits on an ADALM-Pluto. Read [docs/rf-bench.md](docs/rf-bench.md)
  first.
- `-t now` starts at the current GPS time, which you'd use with today's ephemeris for live runs.

## Scenario files and live control

Scenario files are INI files whose keys mirror the command-line flags. They can also carry
timed events. Anything you pass on the command line after `--scenario` overrides the file.

```bash
./build/homesim-gen --scenario scenarios/drive-circle.ini
./build/homesim-gen --scenario scenarios/static.ini -d 30 -o short.bin   # override
```

`scenarios/` has three examples: a static receiver, the circle drive, and a satellite fault.
In the fault example, one satellite's pseudorange ramps off at 5 m/s, then it drops out while
the others fade, and then it recovers. GNSS-SDR decodes it like this:

```
t= 50- 60 s: mean 3D err    4.0 m      normal
t= 70- 80 s: mean 3D err   13.0 m      PRN 10 drifting; receiver stops reporting fixes at ~77 s
t=110-120 s: mean 3D err    8.1 m      PRN 10 gone, others 3 dB weaker; fixes resume
t=170-180 s: mean 3D err    4.7 m      recovered
```

The same commands work live over a local TCP port:

```bash
./build/homesim-gen --scenario scenarios/static.ini --realtime --control 4600 &
nc localhost 4600
power 10 -6          # PRN 10 6 dB weaker (relative to the elevation model)
offset 23 50 2       # PRN 23 pseudorange +50 m, growing at 2 m/s
disable 18           # PRN 18 off
enable all
status               # satellites, az/el, pseudorange, Doppler, C/N0
help
```

### Impairments

Satellites can get multipath echoes, and the band can get interference. These work as live
commands or as scenario events:

```
multipath <prn|all> <extra_m> <rel_dB> [fading_hz]   # echo: extra path length, relative level,
                                                     #   and slow carrier rotation (fading)
multipath <prn|all> off
cw <offset_hz> <J/N_dB>                              # continuous-wave jammer
chirp <center_hz> <bandwidth_hz> <period_s> <J/N_dB> # swept jammer (like a cheap PPD)
interference off
```

J/N is the interferer power relative to the simulated noise over the full sample bandwidth. See
`scenarios/multipath-urban.ini` and `scenarios/jamming-ramp.ini`. Here's what GNSS-SDR did on
70 s runs:

| Scenario | Losses of lock | Result |
|---|---|---|
| Clean | 1 | 0.07 m mean horizontal error, 2.6 m RMS |
| `multipath all 60 -6 0.05` | 0 | 0.18 m mean, 3.3 m RMS |
| `cw 1000 15` | 18 | no fix |

A single in-phase echo can cancel most of a satellite's power (for example, `multipath all 100
-3` with no fading). That's real multipath behavior, not a bug.

The port only listens on 127.0.0.1. Commands take effect at the next 10 ms block of *generated*
signal. In real-time mode the generator runs up to about 0.25 s ahead of the output, so that's
the latency you'll see.

## Score a receiver against the truth

`tools/homesim_score.py` lines up a receiver's log with the `--truth` files. It accepts u-blox
UBX (NAV-PVT, plus NAV-SAT for C/N0) or NMEA (GGA). It reports mean, RMS and 95% position error,
velocity error, time to first fix, and, for UBX, the reported C/N0 against the simulated C/N0.
The C/N0 comparison is how you calibrate the RF power level on the bench.

```bash
./build/homesim-gen --scenario scenarios/static.ini --truth run1 --pluto --cabled ...
cat /dev/ttyACM0 > receiver.ubx          # in another terminal, while it runs
python3 tools/homesim_score.py --truth run1 --log receiver.ubx --csv errors.csv
```

## Verify with a software receiver

On Ubuntu 24.04, run `sudo apt install gnss-sdr` once. Then:

```bash
verify/run_gnss_sdr.sh build /tmp/homesim-verify
```

The script runs three scenarios through GNSS-SDR and compares the NMEA fixes with the simulated
truth. The first is a static receiver. The second drives a 200 m circle at 20 m/s with clock
offset and drift. The third loads that same drive from `scenarios/drive-circle.ini`. Here's an example result from 60 s runs:

```
== static
115 fixes. Mean error: north +0.10 m, east +0.77 m, up -2.81 m
Mean horizontal error 0.78 m, horizontal RMS 3.98 m
PASS
== moving
116 fixes. Mean error: north -0.62 m, east -0.15 m, up -0.04 m
Mean horizontal error 0.64 m, horizontal RMS 5.16 m
PASS
```

## How it works

| Piece | File | What it does |
|---|---|---|
| C/A codes | `src/ca_code.cpp` | G1/G2 LFSR Gold codes for PRN 1 to 32 (IS-GPS-200 Table 3-Ia) |
| Ephemeris | `src/ephemeris.cpp` | RINEX 2/3 parser, Keplerian orbit and satellite clock (IS-GPS-200 Table 20-IV) |
| Atmosphere | `src/atmosphere.cpp` | Klobuchar ionosphere from broadcast coefficients and a Saastamoinen troposphere |
| Nav message | `src/nav_message.cpp` | LNAV subframes 1 to 5 with TLM/HOW, scaled fields and (32,26) Hamming parity |
| Trajectories | `src/trajectory.cpp` | Static, circle and CSV (Catmull-Rom spline) receiver motion |
| Output | `src/sink.cpp`, `src/pluto_sink.cpp` | File/stdout writers and the libiio ADALM-Pluto transmitter |
| Scenarios | `src/scenario_file.cpp`, `src/commands.cpp`, `src/control_server.cpp` | INI scenarios, timed events, live TCP control |
| Synthesis | `src/synthesizer.cpp` | Signal travel time with the Sagnac correction, code and carrier phase, data bits, C/N0-scaled amplitude, and AWGN |

For each satellite, the receiver at GPS time `t` sees the signal that the satellite sent at its
own clock time `t_sv = t − ρ/c`. Here ρ is the pseudorange: geometric range, minus satellite
clock bias × c, plus ionospheric and tropospheric delay. The code phase and the navigation bit
both come from `t_sv`. The carrier phase is `−ρ_carrier/λ`, which gives the right Doppler
automatically, and the ionosphere advances the carrier while it delays the code. The geometry is
recomputed every 10 ms and interpolated linearly in between.

### Current simplifications

- Subframes 4 and 5 always carry page 18 (iono/UTC) and page 25 (almanac health). There's no
  full almanac yet.
- Ephemeris handover picks the set with the nearest toe. Real satellites switch on their own
  upload schedule.

## License

MIT
