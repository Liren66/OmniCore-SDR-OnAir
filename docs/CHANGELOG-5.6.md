# OnAir 5.6

5.6 is the analog TV release: every colour system, stereo, teletext, PALplus and D2-MAC, received and transmitted. It also brings mode bookmarks on the spectrum, new level bars and smoother controls.

## Analog TV

- **TV before 1950 and unusual rasters**: 405, 441, 525, 625 and 819 lines and the rest of the old systems, NTSC on 405 lines, PAL-60 and NTSC 4.43, and any raster you type in, now in colour too.
- **PALplus**, received and transmitted: 16:9 with all 576 lines, Colour Plus, film and camera mode.
- **D2-MAC and D-MAC** as real channels sent them: all sound formats, stereo, teletext and the clock. Encrypted channels are named, not descrambled.
- **Sound**: A2 stereo with the Korean system M and the D/K1 and D/K3 carriers, EIAJ stereo, BTSC and NICAM.
- **Data in the picture**: teletext, captions, station data, VPS, time code, CGMS and XDS, received and transmitted.
- **Slow radios**: an RTL-SDR shows the picture in black and white from 2 Msps. Colour and sound come with 6 to 8 Msps.
- **16:9 video on a 4:3 raster**: crop, black bars or squeeze.
- **FPV transmit** sends a camera or a video file with its own sound.
- Weak pictures are no longer pulled sideways by a bright line end, and a picture with a white left edge is no longer taken for an inverted signal.

[docs/ANALOGUE-TV.md](ANALOGUE-TV.md) lists every system and what is not covered.

## New

- **Mode bookmarks**: place a bookmark on the spectrum with a mode and its settings (an FT8 one, a wefax one). A click opens the mode with those settings; right-click edits or deletes it.
- **Level bars**: SNR, ADC, S-meter, headroom and transmit levels share one segmented bar. It holds the highest level for a second, shows where the warning and clipping zones start, and stays red for two seconds after a clip. The S-meter tells the noise from the signal.
- **Smoother controls**: switches, tabs, buttons, menus and the frequency digits move briefly instead of jumping. Reduce motion switches all of it off.
- **The server's radio**: gain, notches, AGC, ppm, bias tee and antenna input of a radio on an OnAir server can be set from the desktop app, the browser page and the API.
- **DRM transmit**: stereo, protection levels, SDC modulation, country, other frequencies, several text messages and web pages.
- **DRM receive** shows the data services a station signals, on the desktop and on Android.
- **BeiDou B1C** on 1575.42 MHz.
- **FRS / GMRS**: ignore a channel, so it never opens the sound.
- **ISM**: Emax W6 weather stations and their rebrands.
- **SPECTRAN V6 ECO** receives and transmits at once, and sweeps by itself.
- RS41 radiosondes: humidity and firmware details.

## Android

- Zoom buttons on the spectrum.
- The Modes page opens with its groups closed.
- CMMB shows its signal details.
- The network radio dialog lists the Hermes Lite 2 and every other usable type.
- Step buttons and taps land on whole steps with "Tap tunes in steps".

## Fixed

- Windows: OnAir stays open when a Remote Desktop session ends, and the positions still go out with the screen locked or the window minimised.
- OnAir on an OnAir server: mute, volume, automatic sample rate, the ADC meter and long lists work as with a local radio.
- Auto gain no longer stops far too low on a weak FM station.
- Hunt finds airband carriers on 8.33 kHz channels and offset carriers.
- TETRA calls in the voice monitor have their IDs, length and frequency, and stay in the list between captures.
- Marine VHF: the squelch opens on softly spoken stations and stays open through pauses in speech, and one side of a duplex channel feeds the sound.
- Whole-span modes: the channel filter of each carrier is as sharp at 6 Msps and more as at low rates. It let in up to 7 dB more noise at 10 Msps, and the neighbours.
- ATSC 3.0: changing the service no longer crashes the AC-4 sound.
- GOES GRB and GEO-KOMPSAT UHRIT: a crash during live reception is gone (two threads used the same lists).
- STANAG 4481: a full band of 16 channels is read without errors (most of its text was damaged), and noise no longer shows a channel for a moment.
- Whole-span and scanning use less CPU: the Auracast receiver, the scanner's sync search, the DC and IQ correction and the level statistics.
- CMMB service names, and CDR's idle services are told apart from broken ones.
- The map's grid keeps its colour in the Light theme.
- Whole-span RTTY and DTMB need less CPU.
- More of the interface in Simplified Chinese.

## Thanks

PWxDev for the DRM, CMMB, CDR and analog TV work, datosg for the SPECTRAN V6 ECO and the OnAir server fixes, zjveal for the DTMB speed-up, thalorex for the Chinese translation, f-alex, xxj737, t4nn3r1t3, PMA81, Axpelle, MattB-3067, parnaudet-cyber, charles, YZYMC, king1233, pietss, NiX0N555, aripp, Oojimentis, Saga24, WasyaTheWolf, PhillSpinyNorman and xssfox for their reports and requests, wbus#2125 on Discord, and everyone who reported bugs and asked for features on GitHub and Discord.
