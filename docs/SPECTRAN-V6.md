# Aaronia SPECTRAN V6 and V6 ECO

**Experimental: written from Aaronia's public documentation. The V6 ECO part has since run on a real device (a V6 ECO 150XA-6, see
"Measured on a V6 ECO" below); the full-size V6 has only run against a fake RTSA API. Reports are welcome (issue #482).**

OnAir SDR drives the SPECTRAN V6 and the V6 ECO through Aaronia's **RTSA API**, the C library that comes with the **RTSA-Suite PRO**.
OnAir does not ship it; it is loaded at run time when it is installed. Receive and transmit both go through it.

## Install

1. Install the **RTSA-Suite PRO** from [aaronia.com/downloads](https://aaronia.com/downloads) (64-bit Windows or Linux; Aaronia
   offers no macOS build).
   - Windows: the default folder is `C:\Program Files\Aaronia AG\Aaronia RTSA-Suite PRO`. Choose "Install SPECTRAN V6 driver" in the
     installer.
   - Linux: the default folder is `/opt/aaronia-rtsa-suite/Aaronia-RTSA-Suite-PRO`. Add Aaronia's udev rule as its installer or manual
     explains, then unplug and replug the device. For the high rates, raise the USB buffer memory (kernel parameter
     `usbcore.usbfs_memory_mb`, often 16 MB by default) as Aaronia's Linux notes describe.
2. Start the RTSA-Suite PRO once with the device plugged in, so that it can update the device's firmware, then **close it**: the device
   can be open in one program at a time.
3. Start OnAir and press the refresh button next to the radio list. A V6 appears as `Aaronia SPECTRAN V6 <serial> (experimental)`.
   A V6 ECO appears three times, `Aaronia SPECTRAN V6 ECO <serial> RX`, `... TX` and `... RX+TX` (see "The three entries of a V6 ECO").

OnAir looks for the library in these places:

- Windows: `<install>\sdk\AaroniaRTSAAPI.dll`, then `<install>\AaroniaRTSAAPI.dll`, where `<install>` is the folder above (under
  `ProgramW6432` / `ProgramFiles`). The libraries it needs are loaded from `<install>`.
- Linux: `<install>/libAaroniaRTSAAPI.so`, then `<install>/sdk/libAaroniaRTSAAPI.so`. If the library cannot find its own dependencies,
  start OnAir with `LD_LIBRARY_PATH=/opt/aaronia-rtsa-suite/Aaronia-RTSA-Suite-PRO`.
- Installed elsewhere: set `ONAIR_RTSA_DIR` to the install folder before starting OnAir.

The log (the terminal, or `onair.log` on Windows) says which library was loaded and how many devices the RTSA API lists. Without the
library, starting the device says "Aaronia RTSA-Suite PRO is not installed", and the Fix it panel links to Aaronia's download page.
When an Aaronia USB device (vendor id 2f72) is plugged in but the library is missing, the radio list shows a hint as well.

## What it does

- **Receive.** The device is opened as `spectranv6/iqreceiver` (or `spectranv6eco/iqreceiver`). The RTSA API resamples, so any sample
  rate works: OnAir sets `main/spanfreq` to the rate / 1.5 (Aaronia's README: the packets come at 1.5 x the span) and uses the rate that the
  packets report. On the V6 the receiver clock is the slowest one that carries the rate (46.08 to 245.76 MHz), or the one chosen in the
  radio settings. OnAir sets no limit of its own; what the device cannot do it adjusts, and the start message says so.
- **Below 5 MHz on the V6 ECO.** Its `iqreceiver` takes no `main/centerfreq` below 5 MHz (a lower value comes back adjusted to 5 MHz).
  Below that the device stays at 5 MHz and runs a multiple of the rate, wide enough to hold the wanted frequency, and OnAir shifts it to
  the centre, filters and decimates. The log says so (`... is below the device's lowest centre`). The lowest centre is read from the
  device at every start, so a model with another one is handled the same way. Raw mode is not shifted.
- **Tuning down across 8 MHz on the V6 ECO takes about 12 s.** A V6 ECO that was started above 8 MHz and is tuned below it while it
  streams often stays set up for where it started: what is below about 4 MHz is then weak or missing. So OnAir closes the device, resets
  it and starts it on the new frequency. Tuning around below 8 MHz, and from there upwards, is immediate.
- **Starts.** The first samples come 1.5 to 3.7 s after a start. Before every open OnAir has the RTSA API look for the devices again and
  waits until the device is listed as ready. A start that delivers nothing within 6 s is closed, reset (`AARTSAAPI_ResetDevices`) and
  opened again, at most twice; the device is also reset between receiving and transmitting, which makes that change take 6 to 7 s.
  The reset is for every SPECTRAN the API knows, so it is left out while OnAir has a second one open.
- **Raw mode** (radio settings: Mode = Raw): `spectranv6/raw`, the receiver clock divided by 1 to 512 (`main/decimation`). OnAir takes the
  smallest of those rates at or above what the mode asks for. The V6 ECO runs at 61.44 MHz in this mode.
- **Gain** sets the reference level (`main/reflevel`, the level that fills the converter): 0 dB = +10 dBm, each dB more is 1 dB lower
  (30 dB = -20 dBm). It changes while the stream runs. The received samples count 0 dBm as an amplitude of 1; OnAir scales them so that the
  reference level is 1.0.
  The V6 has no plain gain: the RTSA API takes the reference level together with the RF amplifier (`calibration/preamp`, a radio setting),
  and the reference level is only taken while `device/gaincontrol` is Manual (the V6's default, and OnAir writes it at every start; the V6 ECO
  has no such item). OnAir reads the level back after setting it: when the device kept another one (a Peak / Power gain control, a refused or
  clipped value) the start / retune message says so and the log has the reason. Auto gain uses the same slider.
- **Radio settings:** frequency correction (ppm), Mode, RF amplifier (`calibration/preamp`), DC offset correction (V6 ECO), USB compression, stream clock source (GPS,
  PPS, 10 MHz reference), TX lead time; on the V6 also the receiver clock, the RX 1 / RX 2 input and the gain control (manual, peak, power);
  on the V6 ECO's RX+TX entry "TX port between transmissions" in place of Mode. "Keep" leaves the device's own setting alone.
- **Transmit** (the devices with the TX option): the device is opened as `spectranv6/iqtransmitter`. `main/centerfreq`, `main/spanfreq`
  (the sample rate, and never less than 20 MHz: with a narrower span a V6 ECO takes the packets and sends nothing) and `main/transgain`
  (the TX gain in dB) are set, and the samples go out as timed packets, kept a lead time ahead of the device's stream clock (50 ms on the
  V6, 500 ms on the V6 ECO, as Aaronia's samples; radio setting "TX lead time"). Full scale (1.0) is sent as an amplitude of sqrt(0.05), Aaronia's 0 dBm of the
  transmitter, before `main/transgain` (-3.8 dBm measured on a V6 ECO, see below). OnAir warns but never blocks a transmission; rate and level are passed as given. A frequency the transmitter adjusts
  (a V6 ECO's starts at 22 MHz) is refused with the nearest one it takes, since the signal would otherwise go out there.
- A V6 is opened in one way at a time: the receiver and the transmitter cannot have it at the same time. A V6 ECO can do both at once
  through its RX+TX entry (next section).
- An unplugged device is opened again every second until it is back, as for OnAir's other radios.

## The three entries of a V6 ECO

The RTSA-Suite PRO has three profiles for a V6 ECO (receive, transmit, both), chosen before it connects, because the device is opened in
one of three ways and its TX port is live for as long as it is open in a transmitting way. OnAir lists the device once for each:

| Entry | Opened as | Listed for | TX port |
|---|---|---|---|
| `... RX` | `spectranv6eco/iqreceiver` (or `raw`) | the receivers | never switched on |
| `... TX` | `spectranv6eco/iqtransmitter` | the TX window | on while a transmission runs |
| `... RX+TX` | `spectranv6eco/iqtransceiver` | both | see "TX port between transmissions" |

- The three are one device: what holds one entry holds the others, and the messages say which entry to choose instead. The RX entry
  is the one the single entry of earlier versions became for receiving (it has the same `--device` name part and serial).
- **RX+TX.** The receiver and the transmitter of this entry share one open device, in either order: the one that starts first opens
  it, the other one joins it without a second open, and the one that stops last closes it (`DeviceInfo::txFullDuplex`: the modes that
  pause the receiver to transmit leave it running). So the transmitter can be set up and started first and the receiver looked at
  later, and the receiver can be stopped and started while the transmitter sends. The receiver is at `main/centerfreqrx` and delivers
  1.5 x `main/demodspanfreq` around `main/demodcenterfreq`; the transmit frequency is the one the packets carry, so both are free
  within the device's range.
- **RX+TX from 14 MHz.** The device's lowest centre as a transceiver is 22 MHz, for the receiver, for the band it demodulates
  (`main/demodcenterfreq`) and for the transmitter alike. From 14 to 22 MHz OnAir leaves the device at 22 MHz and moves the signal
  inside the 20 MHz the device carries around it: the transmitter's packets say the frequency itself, and the receiver runs wider
  (up to 30 Msps) and what it delivers is shifted and decimated, as the RX entry does below its lowest centre. Below 14 MHz the
  RX+TX entry refuses (the RX entry receives there); the TX entry still starts at 22 MHz.
- **The transmitter moves while it sends.** Frequency and gain of a running transmission can be changed (`TxSink::retune`): the
  next packets say the new frequency, which reaches the antenna a lead time later. The rate stays what it was opened with.
- **Limits of RX+TX.** It has no raw mode. `main/spanfreq`, the band of both
  directions, is set by the one that opens the device: 20 MHz, or more when the receiver's rate / 1.5 or the transmitted signal is
  wider. While the other one runs it is left alone: a signal wider than it is refused while the receiver runs, and a receive rate
  above 1.5 x it while the transmitter sends.
- **TX port between transmissions** (radio setting of the RX+TX entry):
  - **Off** (the default): `device/transmittermode` is Off, so nothing leaves the TX port and its light is off. It is switched to Stream
    when a transmission starts and back when it ends. Each of the two stops the receiver for about 2 s, and the transmission starts
    when the receiver delivers again. A transmitter that starts first opens the device with the transmitter on: the receiver that joins
    is not interrupted then, only when the transmission ends.
  - **Ready**: the transmitter stays on (the light too) with `device/transmitterautomute`; the receiver is not interrupted. Until the
    first transmission a carrier of about -95 dBm leaves the TX port, so the port needs a load or an antenna from the start.

## The V6 ECO sweeping by itself

Opened as `spectranv6eco/sweepsa`, the device hops and computes the spectra itself and hands over finished ones, far faster than a
computer can retune it and transform the samples, and with its ultra fast sweep faster still. `native::runSpectranSweep`
(`dect2/source/spectran_sweep.h`) runs it for the RX entry and delivers each result as the `sweep::Sweep` of OnAir's sweep panel,
which uses it in place of its own retune loop when that entry is the chosen radio (the panel's settle time and rate are not used then):

- the range is `main/startfreq` to `main/stopfreq` (0 to 8 GHz), the bins are half `main/rbwfreq` apart; the device may move the
  start and the step a little, and the values of its packets are the ones passed on. A step that would give more than a million bins
  is widened to that.
- the device's spectra of the dwell time (at least 100 ms) are averaged, as power, into each sweep that is handed over; its values are
  dB relative to the reference level of the gain slider (the device delivers dBm), as the samples of the receiver are.
- radio setting "Sweep speed": Ultra fast (the default, the device's ultra fast sweep, `main/fsweep`) or Normal, about a third of
  that speed.
- the device has a line of its own at 0 Hz with a skirt that falls for megahertz (see the measurements). In a sweep that starts below
  30 MHz the skirt is taken as the noise floor there, so that it is not listed as signals; what stands on it still is.
- The device is open in that way meanwhile: it does not receive or transmit, and the other entries say so.

## Measured on a V6 ECO

On a V6 ECO 150XA-6 (options: TX, preamplifier, 9 kHz) with the RTSA-Suite PRO 3.0.3 (RTSA API 1.4) on Windows 11 and a USB 3 port.
A second receiver (an RTL-SDR on the TX output behind an attenuator and a limiter, an IC-705 on the same antenna for short wave) said
what was really there.

- RX+TX entry: with the 20 MHz span the transmitter needs, the noise rises around the receiver's own centre (146.55 MHz, 4 Msps:
  2.7 dB within 400 kHz, 11 dB with the DC offset correction off; flat in the RX entry and with a span as narrow as the rate).
  With `main/centerfreqrx` 3 to 8 MHz beside `main/demodcenterfreq` the floor is flat and within 1 dB of the RX entry's, so the
  driver tunes the receiver half the rate and 1 MHz above what it delivers, as long as that fits in the flat part of the span
  (rates up to about 10 Msps).
  Tuned so, a carrier 100 kHz from the middle of the delivered band no longer makes the false line of the fast DC offset correction
  (-73 dBc with both centres equal), and what lies exactly in the middle is delivered too: the transmitter's own carrier (-60 dBc)
  and its mirror image (-50 dBc) show as they are on the cable. `device/centeroffsetenable` removes the false line as well
  (tried in this mode only).
- The library paths, `AARTSAAPI_Init_With_Path`, the packet and device-info layouts and the result codes are right.
- `iqreceiver`: the rate is 1.5 x `main/spanfreq`, exactly, and stops growing at 59.2137 Msps (not 61.44). The packets' band is
  `spanFrequency` wide: the centre is `startFrequency + spanFrequency / 2`.
- Received samples: 10 log10 |IQ|^2 is dBm (see "Levels against an instrument" below). `main/reflevel` goes from -55 to +23 dBm in 0.5 dB steps; it and the RF amplifier
  (`calibration/preamp`: auto, off, amp1, amp2) act while it streams. OnAir's gain slider still starts at +10 dBm.
- `main/centerfreq` has a minimum of 5 MHz in `iqreceiver` and of 22 MHz in `iqtransmitter`; a lower value returns
  `AARTSAAPI_WARNING_VALUE_ADJUSTED` and reads back as the minimum.
- `main/spanfreq` and `main/centerfreq` can change while the receiver streams; the new rate arrives within 0.1 s, behind a few packets
  still at the old one. A disconnect and connect of the open device leaves it without samples.
- An open has to wait for a finished `AARTSAAPI_RescanDevices` (not `AARTSAAPI_RETRY`) and a device that `AARTSAAPI_EnumDevice` reports
  as ready; otherwise it fails with "not found" or connects and delivers nothing. With that wait a start right after a stop takes 1.5 s.
- About one start in ten reaches the running state and delivers nothing; a reset cures it, at times only the second one. The device is
  ready again 2.7 s after a reset.
- After the transmitter, the receiver delivers nothing without a reset; after the receiver, the transmitter did not reach its running
  state at two of four starts without one.
- Transmit: `iqtransmitter` has `main/centerfreq` (22 MHz to 8 GHz), `main/spanfreq` and `main/transgain` (-100 to +10 dB), and
  `device/transmittermode` is "Stream" by default. A 1 Msps tone on 433.92 MHz: nothing at a span of 1 and 10 MHz, there at 20 and
  50 MHz, on the right frequency and side, gone after the stop. A lead of 0.15 s was enough.
- Started at 10.1 or 9 MHz and tuned to 5.5 or 5 MHz while streaming, a broadcast carrier on 3.955 MHz was missing in 11 of 21 tries;
  started at 8 MHz or lower, or on the frequency itself, in none of 19. Small retunes afterwards did not bring it back. A change of the
  rate alone never did that.

Later, for the RX+TX entry: the same device on a USB 3 port of the computer, its TX port on its RX port through a cable and Aaronia's
limiter, the transmit gain at -30 dB and below, 433.92 and 435.92 MHz.

- `iqtransceiver` has `main/centerfreqrx` and `main/centerfreqtx` (22 MHz to 8 GHz each), `main/demodcenterfreq`, `main/demodspanfreq`,
  `main/spanfreq`, `main/reflevel` and `main/transgain`. It starts in 3.5 to 3.7 s and receives while it transmits. The receive rate is
  1.5 x `main/demodspanfreq`: 1.5 to 90 Msps without a gap in 1 s, dropped samples at 120 Msps.
- A 1 Msps carrier at full scale and `main/transgain` -30 dB arrives at -24.0 to -24.6 dBm, within 23 Hz, its image 57 dB down, 11.2 ms
  after its packet time. Half the amplitude is 6.1 dB less; -50 dB gives -44.6 dBm. (Read with the receive scale of that time, which was 13 dB too
  high: see "Levels against an instrument".) 1, 2.048 and 10 Msps go out with a span of
  20 MHz; with 5 MHz nothing does.
- `device/transmittermode` changed while it streams, Off to Stream or back: taken, and the receiver delivers nothing for 2.0 s. Off:
  no carrier on the cable (below -100 dBm) and the TX port's light off; Stream: about -95 dBm when idle, light on.
- `device/transmitterautomute` set before the start: a transmission is as without it, and from the end of the first one the idle
  carrier is gone. Changed while it streams: no effect.
- While it streams: `main/transgain` is taken (-30 to -40 dB: 10 dB less, no gap), `main/demodcenterfreq` (0.1 ms without samples),
  `main/centerfreqrx` (5 ms), `main/reflevel` and the RF amplifier (the reading stays within 0.8 dB over auto, off, amp1 and amp2).
  `main/centerfreqtx` changed while it streams moves nothing: the transmit frequency is the one in the packets.
- Through OnAir's driver: the RX+TX entry with "Off" delivers nothing for 2.1 s when a transmission starts and for 2 s after it ends,
  and with "Ready" loses nothing (2.0009 Msps counted of 2 Msps over 14 s with two transmissions). In one of six such starts with
  "Off" the receiver stayed silent after the transmitter was switched on, until it was switched off and on again; the driver does
  that itself when the receiver is not back within 6 s.
- The transmitter first: it opens the transceiver in 3.4 s and sends with nobody receiving (the driver takes the received packets off
  the device meanwhile). A receiver that starts then delivers within 0.1 s, and stopping and starting it does not disturb the
  transmission (no write of 50 ms of signal took longer than 55 ms over 16 s).
- **The USB port matters.** On the USB hub of a monitor this device lost about 0.65 % of the samples at 2 Msps for 21 s of every 43 s
  (its packet times jump then), one start in three delivered nothing, and the transmitter did not follow `device/transmittermode`. On a
  USB 3 port of the computer itself, none of that. A SPECTRAN with gaps or dead starts: try a port of the computer first.

- In the app: the RX+TX entry for the receiver and in the TX window, the transmitter started first and the receiver after it, and
  the other order.
- In the app at 10 Msps in both directions on the RX+TX entry, over the cable: analogue TV (PAL B/G, test card) sent at 600 MHz
  with -40.8 dB and received by OnAir's analogue TV decoder at the same time: locked, video SNR 22 dB, sync 100 %, 3591 fields
  good and 14 bad, no samples lost, receiver load 87 %.

Later still, the same device, receiving only:

- Raw mode through OnAir's driver at 61.44 Msps (the full clock): 61.440 and 61.418 Msps counted over 6 s each. The whole band
  read 15 dB more power than the IQ receiver mode at 59 Msps. That is not the scale: with the library alone, reference level
  -20 dBm and only a cable on the input, raw mode at clock / 32 and the IQ receiver at the same 1.92 Msps read -146.8 and
  -148.1 dBm/Hz. At the full clock raw mode has a line at the centre of the band, where the device's oscillator is (-57.7 dBm, the
  whole band -57.3 dBm); the IQ receiver takes it out (`calibration/SpectranV6EcoDCOffset1`), raw mode does not. Without the line
  the noise of the two agrees within about 2 dB.
- Every packet of this device carried the flag "inaccurate" (0x400, "missing calibration or unstable clock" in the SDK's header)
  in the IQ receiver, raw and sweep modes alike. RTSA-Suite PRO says why in its status bar: "Calibration expired" for this
  device. OnAir does not look at the flag.
- Below the IQ receiver's lowest centre: 500, 100, 50, 30 and 9 kHz through the driver, the samples at the asked rate. At 0 Hz the
  device has a strong line of its own (-6 dBm at a reference level of 0 dBm), so a band that holds 0 Hz is ruled by it; 100 kHz at
  48 ksps is clear of it (noise -64 dBm). No signal was at hand down there: the sensitivity is not measured.
- 5990, 6500 and 7990 MHz: samples at the asked rate.
- `sweepsa`: `main/startfreq` and `main/stopfreq` 0 to 8 GHz, `main/rbwfreq` 0.01 Hz to 10 MHz (the packets say 5.27 MHz at most).
  Packets of 1 to 9 spectra in dBm, the bins half the resolution bandwidth apart, the first one 3.5 s after the start. With
  `main/fsweep`, the ultra fast sweep, 9 kHz to 6 GHz at 1 MHz came 3.3 times as often as without, and 400 to 500 MHz at 10 kHz
  1.7 times; through OnAir's driver the same as from the library alone.
- The line at 0 Hz in `sweepsa` (reference level -20 dBm, nothing but a cable on the input): at a resolution of 1 MHz -38 dBm at
  0.5 MHz, -80 dBm at 1.5 MHz and the noise from 12 MHz; at 20 kHz -18 dBm at 19 kHz, -65 dBm at 0.4 MHz, -85 dBm at 2 MHz and the
  noise from 20 MHz, with a bump of 10 dB at 60 to 80 kHz; at 200 Hz no more than -97 dBm at 9 kHz. Lines of the device or of the
  bench at 24.0 and 48.0 MHz, -65 and -67 dBm; which was not looked for.
- The computer's share: the Aaronia library alone takes 1.2 to 1.7 processor cores while the device sweeps, at either speed (17 s of
  processor time in a run of 14 s, of which 10 s sweeping); OnAir's driver adds 0.3 of one with the ultra fast sweep and 12000 bins.
- **Levels against an instrument** (Anritsu S332E as a spectrum analyzer, RBW 1 kHz, a Sucoflex 104 cable, 500 MHz; the device's
  calibration had expired, which RTSA-Suite says in its status bar and the SDK with the flag below):
  - the transmitter: a carrier at full scale from OnAir's driver with `main/transgain` -30 dB is -33.8 dBm at the analyzer, from the
    TX entry and from the RX+TX entry alike; a 0 dBm CW of RTSA-Suite PRO's own IQ generator with the same gain is -33.9 dBm. So
    OnAir sends what Aaronia's software sends, and that is 3.8 dB below the nominal level on this device.
  - the receiver: the same carrier, on the cable to the RX port, is -36.8 dBm in RTSA-Suite PRO's spectrum (max hold) and
    -37.4 dBm as 10 log10 |IQ|^2 of the SDK's samples, which is how Aaronia's loopback sample prints it. That is 3 dB below the
    analyzer. OnAir's driver had taken the receive samples for volts as on the transmit side (0 dBm = sqrt(0.05)) and so read
    13 dB more than RTSA-Suite; it now counts 0 dBm as an amplitude of 1 and reads -37.4 dBm (-47.6 dBm with -40 dB).
  - the device's own generator (`device/generator`, Absolute Tone) is 3.0 dB above a full-scale carrier of the stream; it is
    accepted in `iqtransceiver` and refused (0x40000002) in `sweepsa` and `raw`. The limiter that was on the cable before loses 0.5 dB.
  - carrier of the stream above `main/transgain` as the device's own receiver reads it, old scale: 5.5 dB at 100 MHz, 5.7 to
    5.9 dB at 500 MHz, 5.3 dB at 2400 MHz, 3.9 dB at 5800 MHz; so the loop is flat within 0.6 dB up to 2.4 GHz.
- **RX+TX below 22 MHz and retuned while it runs** (cable from TX to RX, -30 dB): a full-scale carrier 100 kHz above the centre,
  receiver and transmitter moved together without a stop from 24 to 18, 15, 24, 21, 500, 14.5 and 30 MHz: every time at +100.0 kHz
  (+99.9 at 15 and 14.5 MHz), -36.3 to -36.5 dBm from 21 MHz up, -37.8 to -38.0 dBm at 18, 15 and 14.5 MHz, 2.000 Msps throughout.
  A carrier stepped from 15 MHz to 6 GHz by retuning both (1198 points): -35.6 to -38.0 dBm from 30 MHz up, falling to -41.7 dBm
  at 15 MHz. `main/demodcenterfreq` set below 22 MHz comes back adjusted, which is why the receiver is shifted by OnAir.
- **The fast DC offset correction answers a carrier near the centre with a line of its own.** The RTSA API corrects the receiver's DC offset
  fast over a width around the tuned frequency (`calibration/SpectranV6EcoDCFastOffset1`, 400 kHz as delivered). A carrier nearer the
  centre than about 0.8 of that width is taken for an offset, and a line appears 0.66 of the width from the carrier, towards the centre:
  264.8 kHz with 400 kHz, 132.4 kHz with 200 kHz, 66.5 kHz with 100 kHz. It is the same at 100, 500 and 1500 MHz and at 2, 5 and 20 Msps,
  follows the receiver's centre and not the transmitter's, and sits about 76 dB under the reference level whatever the carrier's level
  (-65.8 / -75.7 / -85.7 dBm at a reference level of 10 / 0 / -10 dBm), so beside a weak carrier it is as close as 20 dB. Two carriers at
  +200 and +300 kHz also gave a line at +100 kHz, 53 dB under them, that looks like a third-order product and is not one.
  The same correction is what keeps the noise near the centre low. Noise density by distance from the centre (dBm/Hz at a reference level
  of 0 dBm, 145.5 MHz, no signal in the band):

  | Width | 2-5 kHz | 5-10 kHz | 10-20 kHz | 20-50 kHz | 50-100 kHz | 100-200 kHz | A line of its own for a carrier within |
  |---|---|---|---|---|---|---|---|
  | Keep (400 kHz) | -131.4 | -133.9 | -135.0 | -134.9 | -134.8 | -135.0 | about 330 kHz |
  | 100 kHz | -129.7 | -130.1 | -130.1 | -130.9 | -132.7 | -134.6 | about 85 kHz |
  | 20 kHz | -124.2 | -125.2 | -127.4 | -130.4 | -132.7 | -134.5 | about 17 kHz (not measured) |
  | Off | -121.7 | -124.8 | -127.3 | -130.3 | -132.7 | -134.5 | never |

  The radio setting **DC offset correction** chooses between these. The device keeps a change until it is opened anew, so *Keep* after
  another choice puts back the width it had. The products that are really the device's own (below) read the same within 2 dB with the
  correction on and off. *Keep* is the default: nothing changes for who does not ask.
- **A carrier exactly on the centre is taken out** by the receiver (it removes its own oscillator's line there): one sent on the
  centre read up to 40 dB low. Keep a narrow signal some hundred kHz off the centre when its level matters.
- **The device's own products** (two carriers of -43 dBm each on the cable, 500 kHz apart, third-order products relative to one
  carrier): -72 to -79 dBc from 15 to 250 MHz, -80 to -87 dBc at 1 and 2.4 GHz. They do not move with the receiver's centre.
  Other lines, relative to a single carrier: the transmitter's oscillator on its centre -48 dBc, the carrier's mirror image about
  the transmitter's centre -55 dBc. The receiver is flat over a third of its rate to each side of its centre; at 0.8 of half the
  rate it reads 11 dB low.
- In that mode the device also has a signal generator (`device/generator/...`: tones, steps, sweeps, noise; `device/transmittermode`
  Signal Generator). Not used yet.

Not tried on the ECO: USB 2, Linux, the absolute transmit level with a power meter, the phase between the directions, and
from OnAir's TX window other rates than 1 Msps.

## Not verified on a device

Everything below comes from Aaronia's public samples and README and from how SDR++ and SatDump use the API, not from a measurement
(for the V6 ECO, see above for what has been measured since):

- the library paths and `AARTSAAPI_Init_With_Path` with the install folder (older libraries without it get `AARTSAAPI_Init`)
- the layouts of `AARTSAAPI_Packet` and `AARTSAAPI_DeviceInfo` and the result codes (declared in `core/src/source/aartsa_min.h`)
- the sample scale of the larger V6: 0 dBm = an amplitude of 1 on the receive side and of sqrt(0.05) on the transmit side, as
  measured on the V6 ECO; a different scale only moves OnAir's level meter, the AGC copes
- the reference level range (the device adjusts it; OnAir reads back what it took) and the RF amplifier names of each model
- that the iqreceiver rate is 1.5 x the span on every model, and the receiver clock names the V6 accepts
- transmit: the packet times and `startFrequency` = centre - rate / 2, the span OnAir sets (= the rate), the `main/transgain` range, the
  lead times, and the end of a transmission (a short silent packet with the end flags)
- the frequency ranges OnAir shows (9 kHz to 20 GHz for the V6, 9 kHz to 8 GHz for the ECO) are notes only; the RTSA API decides

The tests (`tests/source/test_spectran.cpp`, `tests/source/test_spectran_missing.cpp`) run the driver against
`tests/source/spectran_fake.cpp`, a stand-in library with the same function names: listing, both receive modes, the rate plan, the
level and scale, the order of I and Q (a tone at +rate/8 must come out at +rate/8), live retunes, rate changes (nothing that sets the rate
is sent while the device streams), an unplug, a busy device, transmit pacing, gaps and flags, a missing library and a library that does
not start. They show the driver follows the documentation; they cannot show the documentation matches the device. With `eco_real` set,
the fake behaves as the measured V6 ECO (the lowest centres, a span that changes while it streams, a start that delivers nothing): the
tests then check the shift below 5 MHz, a retune and a rate change without a stop, the new start below 8 MHz, the reset after an empty
start and before the transmitter, and the refusal of a transmit frequency below 22 MHz. For the three entries: what each can do, the
transceiver's set-up, a transmission through the receiver's open device (no second open, the transmitter on only for it, the packets
held back while the receiver is silent, also when it stays silent), a retune and a new rate of the receiver meanwhile, the receiver
stopped and started under a running transmitter, the transmitter first and the receiver joining it, who closes the device, "Ready",
the transmitter retuned while it sends, both directions between 14 and 22 MHz with the device left at 22 MHz,
and the refusals (below 14 MHz, a signal wider than the span, a rate beyond it, one device in two ways).
For the device's own sweep: the set-up, the spectra averaged into a sweep with its noise floor and its signals, the speed setting,
a step too fine for the range, the two ways to stop, and the refusal while the device receives.

## Test checklist (for someone with the device)

Close the RTSA-Suite PRO first. Note OnAir's version, the operating system, the model (V6 / V6 PLUS / V6 ECO) and the RTSA-Suite PRO
version. Attach the log (the terminal output, or `onair.log` on Windows) to the report.

1. **Listing.** Is the device in the radio list? Does the log show `radio library: ...AaroniaRTSAAPI...` and `SPECTRAN: the RTSA API lists 1 device(s)`?
2. **FM broadcast.** Pick the device, mode FM, a strong local station, sample rate left at the default. Does it play? Is the station at
   the right frequency (no offset, not mirrored)? Does the log say `the device delivers ... Msps`, and is that the rate the app shows?
3. **Gain.** Move the gain slider from 0 to 60 dB while it plays. Does the level change smoothly, with no dropouts? Any "adjusted by the
   device" note? At what gain does a strong station start to distort?
4. **Rates.** Try 1, 10, 50 Msps (V6 ECO: up to 61.44) and on the V6 also 100 and 245.76 Msps. Does the waterfall stay continuous? Any
   USB errors in the log?
5. **Raw mode.** Radio settings, Mode = Raw, restart. Same FM station: does it still play, and at which rate?
6. **Retune.** Click across the band and type frequencies far apart (100 MHz, 1 GHz, 2.4 GHz). Does it follow at once?
7. **Unplug.** Pull the USB cable while receiving, wait 5 s, plug it in. Does the stream come back by itself?
8. **Transmit (into a dummy load or an attenuator, on a frequency you may use).** Open the TX window, choose the SPECTRAN, send a carrier
   or a test tone at -30 dB TX gain. Is it on the right frequency? Is the level roughly 0 dBm + TX gain (the V6 ECO measured was 4 dB below that)? Any gaps or clicks (try TX lead
   time 0.05, 0.2 and 0.5 s)? Does it stop cleanly when you stop it?
9. **Other model.** If a second SPECTRAN model is at hand (V6 PLUS and V6 ECO), repeat 1, 2 and 8 with it.
10. **V6 ECO, both at once (TX port on a load, or on the RX port through at least 30 dB and a limiter).** Receive with the RX+TX entry,
    open the TX window, choose the same entry and send a tone at -30 dB TX gain near the receive frequency. Is it in the waterfall while
    it is sent? With "TX port between transmissions" Off: is the TX port's light off before and after, and how long is the receiver
    silent at the start and at the end? With Ready: does the receiver go on without a break? Then the other order: start the
    transmission first and the receiver after it; stop and start the receiver while it is sent.
