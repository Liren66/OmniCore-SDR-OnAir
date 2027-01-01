# OnAir 5.9

## In short

- **Unknown signal reader** (experimental): tune to a signal you do not know, and it measures it and shows its bits and text.
- **HDZero** digital FPV video (experimental) and the French time signal **ALS162** (experimental). OnAir has 414 modes now.
- **Much lower processor load** in many modes, TV above all.
- **Look back** through minutes and hours of the waterfall.
- **More network radios**: RFspace NetSDR and compatible, R&S PR100 / EB200. **PlutoSDR over USB on Android.**
- **Only the tuned channel**, a decoder in a window of its own, and many of your requests.

## New modes

- **Unknown signal reader** (experimental): finds the signal inside the width you set, measures the keying (FSK, PSK, OOK), symbol rate and shift, and says why. It shows the points, the bits in rows of the repeating frame, the text it can read and the frames that pass their check. Nothing is decrypted or guessed. Tested with our own test signals only.
- **HDZero** (experimental): digital FPV video on 5.8 GHz, receive only, with the picture, the status packet and the on-screen text. The wide signal needs 27 Msps or more, the narrow one 17 Msps or more. Tested with our own test signal only.
- **ALS162** (experimental), in the Time signals mode: the French time signal on 162 kHz. You need a radio that tunes that low, or an upconverter. Tested with our own test signal only.

## New features

- **Waterfall look back**: Shift and the mouse wheel over the waterfall, or "Look back" in its menu. A Live button brings you back.
- **A sharper waterfall**: thin carriers and short bursts show at once. The waterfall and the trace move evenly.
- **Signal density** behind the spectrum trace, off by default.
- **Only the tuned channel**, on the desktop and on Android (#1061).
- **A decoder in a window of its own**, for a second screen (#1052).
- **Two receivers on both tuners of an SDRplay RSPduo** (#1080).
- **RFspace NetSDR, SDR-IP, CloudIQ** and **R&S PR100 / EB200** over the network, receive only (#1068). Not tried on real devices yet: please tell us how it goes.
- **A location of its own for a radio on the network** (#1056).
- **Every radio keeps its own gain** and Auto gain settings (#1051).
- **Signal identification reworked**: it looks for weak, narrow and short signals, joins the parts of one signal and names it from all its measurements together. It can still be wrong.
- **Memory**: groups inside groups, and "Scan group" (#1093).
- **Traffic messages on a map** in FM, when your location table has coordinates (#1104).
- **DMR**: Motorola Basic Privacy calls play with a key number you typed in (#1106). Each call can be written to a CSV file.
- **DSC**: all the channels you chose inside the span at once, with a table of what each one hears.
- **Inmarsat-C**: warning areas written in a message are shown on the map.
- **Balloons heard on CATS** can be reported to SondeHub's amateur map, off by default (#1042).
- **Keys** for Reset spectrum and Reset this mode, and a mode of your choice on 1 to 9 (#1116).
- **Also**: step buttons beside the frequency, the window opens where you closed it, table columns keep the width you give them (#1041), the warnings under the level meter stay in place and can be folded away (#1119), and the FM multiplex spectrum reaches 100 kHz.

### Transmit

- **Digital predistortion** for a nonlinear power amplifier, off by default. Not tried on real radios yet.
- **RF painting**: a picture or a greeting on the receiver's waterfall.
- **SoapySDR radios**: the driver's own transmit settings and the choice of antenna.

### DRM and TV

- **DRM**: record and play the multiplex as MDI / RSCI files (#936), a list of previous text messages, and pictures of broadcast websites.
- **Interactive TV (Red Button)** on Android, and more UK and Hong Kong applications work.

### Android

- **PlutoSDR over USB OTG**, receive only.
- **Simplified and Traditional Chinese.**
- **DAB stations can be picked from Audio**, next to Signal.

## Faster

Processor load with a signal present, in parts of one core. Measured with the built-in test signals on a Linux machine at GitHub. Your computer will give other numbers. Reception was compared before and after and is not worse.

| Mode | Before | Now |
|---|---|---|
| Wi-SUN | 1.18 | 0.25 |
| Auracast | 0.79 | 0.10 |
| Analog TV | 1.03 | 0.30 |
| FPV video | 0.95 | 0.31 |
| ISDB-T | 0.90 | 0.27 |
| ISDB-S | 1.01 | 0.84 |
| DVB-C2 | 2.17 | 1.07 |
| DTMB | 0.77 | 0.39 |
| ATSC | 0.68 | 0.54 |
| ATSC 3.0 | 0.57 | 0.25 |
| DVB-T | 0.53 | 0.18 |
| GNSS | 0.48 | 0.26 |
| Mode A/C | 0.42 | 0.18 |
| SBAS | 0.35 | 0.15 |
| Meteor HRPT | 0.32 | 0.08 |
| HFDL | 0.24 | 0.05 |
| FM | 0.13 | 0.05 |
| ADS-B | 0.12 | 0.06 |
| AM | 0.11 | 0.01 |

Many other modes need less too, above all while there is only noise.

## Fixed

### Radios

- **Decimation** no longer asks a radio for more than it can run (#1133, in part).
- **SDRplay**: a stuck service no longer stops the server (#1101) or hangs a rescan.
- **SDRplay on Android**: models without a driver say so (#1049).
- **ELAD**: the failed step is named, and a new FDM-S2 rate is applied (#1108).
- **PlutoSDR**: a refused sample buffer is asked for smaller, and you are told why (#1122).
- **ANAN**: the antenna and filter relays are switched now (#939). Not tried on a real one yet: please tell us.
- **RTL-SDR** moved to another USB port is still the same stick (#1085).
- **Android**: radios with fixed sample rates offer their own rates (#1098).
- A radio whose stream stops at once is no longer reopened twice a second (#746).
- A mode change never moves to a network radio by itself, and a dead address is asked only once (#1036).
- Network radios: the sound waits as long as the link needs (#1074).

### Sound, tuning and windows

- **Main gain and Auto gain** work again after all gain stages were set by hand (#614).
- **A sound card that carries a receiver's sound** is read as audio by itself (#1059).
- **Shortwave decoders** find the signal you hear in USB or LSB (#1055).
- **AM**: a narrowed filter cuts off what is beside the station (#1095).
- **CW with Whole span on**: Listen, pitch and threshold work (#1113).
- The tuning marker stays near the middle at slow sample rates (#1114), the step follows the band plan, and there is a 500 Hz step (#1115, #1112).
- The dial stays inside what the radio receives, in every mode (#681).
- Calls are saved with their channel's frequency (#1107).
- Workspaces bring their panes back (#1087), and a pane moves by its title only (#1117).
- Every receiver stays on the tab you left it on (#1084).
- The Memory button opens its menu again (#1121).
- Long menus of the spectrum and the waterfall stay inside the window and scroll.
- The ADS-B band list opens the UAT mode on 978 MHz (#1134).
- The setup wizard opens on a new user's first start (#1110).
- **Updates**: one installer at a time, none over a running OnAir, a failed update is reported (#1124), and closing the program installs a downloaded update (#1054).
- **Windows**: codecs, plug-ins and radio libraries load from folders with non-English letters.
- **Windows Remote Desktop**: reconnecting no longer crashes some graphics drivers (#783).

### Modes

- **DVB-S / S2**: a short stall of the computer no longer costs the lock (#994).
- **DVB-T2**: needs less again on computers that began to drop samples (#1118).
- **DTMB**: the work is shared between two threads, and a change of the signal's mode is followed (#1004).
- **DVB-T**: a radio tuned almost exactly on the channel no longer weakens the middle of the signal. Strong impulses can no longer stall the receiver.
- **DVB-C2**: 1024-QAM or 4096-QAM received first no longer closes the program.
- **ATSC 3.0**: a failing AC-4 decoder costs one frame, not the program (#650).
- **HD Radio AM**: packets play in order, Whole span no longer blocks it, and it is tuned beside the radio's centre spike (#1063).
- **DRM guide**: station names show also without service numbers (#1123).
- **DAB**: MP2 stations carry over short fades better.
- **dPMR** follows the published standard, and the old form is still read (#1109).
- **ZVEI and other selective calls**: long and slightly off-tone calls decode (#1097).
- **Pulsar**: long observations keep up, with far fewer false detections from interference (#1125).
- **Horus balloons**: the first message on a new frequency decodes (#835).
- **Radiosondes**: GTH6 and CF-06-AH decode through long gaps (#214), MRZ drops old calibration data (#733), and DFM height goes to SondeHub as sent (#526).
- **Bluetooth and Auracast**: strong packets that are off frequency are no longer lost, and a restarted Auracast broadcast is picked up again.
- **Time signals and weather alerts**: stations that send no year (HLA, CHU, SAME alerts) are no longer a year off around New Year.
- **DVB-T2**: one T2-Lite signal, or interference that looked like one, no longer hides every normal DVB-T2 channel until the program is restarted.
- **TV scan**: on a busy computer, an empty channel no longer shows the name of the strong one before it for a moment.
- **Signal identifier**: a strong DRM station is no longer called "pulses", or missed, in a few captures of a thousand.
- **AI control**: a scan on a busy computer waits for the new frequency before it names what is there.
- **TV transmit**: audio timing in transport streams (#722).

## Thanks

terry-reinert for safer updates, recordings and service, PWxDev for DRM, interactive TV, Android and many fixes, aeburriel for SoapySDR transmit, chang2005 for PlutoSDR on Android and Chinese, datosg for RF painting, destmaster84 for predistortion, venglin for USRP at high rates, ZHLHZHU for the Memory button, and everyone who reported bugs and asked for features on GitHub and Discord.
