# OnAir SDR 5.5

5.5 brings a cleaner, flatter look, undo and redo, band plan bars, and a long list of requested features and fixes.

## Look and feel

- A flat style: frames, buttons, panels and headers have no outlines, and areas are told apart by their fill.
- Sections slide open, pop-ups and panels fade in, and meters glide. It follows the reduce-motion setting.
- Notices sit in a strip of their own and never cover what is under them.
- Spectrum range sliders, and a Modes section in the sidebar.
- The favourite star has its own colour, and the ADS-B and AIS maps show the same detail panel.
- Memory Bank groups have one Collapse all / Expand all switch.
- Band names on the band strip no longer draw over each other (Marine inside VHF mobile).
- Screens no longer scroll as a whole, and nothing overlaps on analog TV, the spectrum or Iridium.

## New

- Undo and redo of frequency, mode and receiver settings: Ctrl+Z, and Ctrl+Shift+Z or Ctrl+Y (Cmd on macOS), in the File menu and as two arrows in the top bar.
- Band plan bars over the spectrum, from the active band plan, each service in its own colour (a plan file can set a band's colour). Point at a bar to see the band's name and edges. A thin strip in the same colours runs along the top of the waterfall.
- Scanner skip list: the Scan view's Memories tab has a Skip list and a Skip this frequency button. The memory scan, the band scan and the General receiver's Scan bar all skip them.
- Satellite passes: list only the satellites you ticked, follow several satellites at once, and choose whether a pass saves its IQ recording.
- Airband: saved channel lists can be renamed.
- ADS-B: a helicopter gets the helicopter icon from its type in the aircraft database when it sends no category.
- TETRA: text messages in the other ISO 8859 character sets and PC code pages, and long messages sent in parts are put back together.
- DVB-T and DVB-T2 in narrow channels, from 1 MHz down to 125 kHz.
- Radiosondes: right-click a sonde in the list to remove just that one and its track. The full-screen map shows the list of sondes too.
- The divider between the spectrum and the panels below it moves freely, so the map can grow. Double-click it to go back to the automatic size.
- SondeHub upload is on again, following SondeHub's rules (reference time, upload intervals). Uploads go to SondeHub's validation database for now, and Advanced can keep a validation log.
- SimTX shows the bandwidth to enter for the mode.

## Android

- GSM-R cells show as on the desktop, with the cell's channel lists and system information when you tap a row.
- A converter setting (upconverter, downconverter or LNB) with its oscillator frequency, saved per radio.
- Tap tunes in steps: a tap on the spectrum lands on the step, dragging still tunes freely.
- WAV files show their real format and rate, and tune to the centre frequency in the file.
- DAB+ plays through the phone's own decoder, and SpyServer shows its stream rates and gain steps.

## Transmit

- Analog TV sends a video file's own sound instead of a test tone.
- Faster transmit with less CPU: ISDB-S about 5 times, HaLow about 6 to 9 times, Remote ID about twice, and LTE, GSM-R, FPV, HRPT and Wi-Fi about 1.6 to 1.9 times as fast. ISDB-T no longer stalls on its slowest blocks. The signals are the same as before.

## Fixed

- Limits that delete things (keep at most N clips, and the like) apply once you have finished typing, so typing 25 no longer deletes down to 2 on the way. Escape cancels.
- Record TV is back on analog TV.
- Windows: no crash at start when the TEMP folder has non-English characters in its name.
- Linux: starts on older processors without SSE4.2 (it stopped before the window opened).
- GSM-R frequencies no longer show in exponential format on Android.
- The bookmark star no longer sits against the mode name.
- BGAN no longer crashes on a channel too narrow for its rate.
- SpyServer asks for automatic digital gain on 8-bit IQ.
- Faster DVB-S and DVB-S2 at high symbol rates.

## Thanks

maedula for the high-rate DVB-S/S2 front end, PWxDev for the Android DAB+, SpyServer and stream rate fixes, xssfox and the SondeHub team, BG2CAZ, georgjorge, MattB-3067, vgasparyan, thalorex, charles, CHR2222, f-alex, t4nn3r1t3, pbranly, Elektronicahobbyist and xxj737 for their reports and requests, DG9BFC_Sigi and vril on Discord, and everyone who reported bugs and asked for features on GitHub and Discord.
