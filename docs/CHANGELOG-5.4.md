# OnAir SDR 5.4

5.4 brings much more control to analog TV, a number of requested features, and fixes.

## Analog TV

- The test card has more tests. Edge blocks with corner arrows and a grid check overscan, centring and geometry. Bars below and above black set the black level. A 2T pulse and bar show ringing and smearing, and skin tone, red and blue patches check colour. A strip lights one cell per frame, so dropped or repeated frames show. A hand sweeps round the circle, the field number shows each field, and a white flash at each second comes with a new Sync beep sound, to check that sound and picture are in step.
- Narrow band TV can send the same test card as a picture.
- Record TV: the record pop-up can save the received picture and sound, in one file or in separate files. The picture is MPEG-2 in an .mkv file, the sound FLAC or WAV.
- Any raster: set the lines, the frame rate and the aspect yourself, or pick a preset.
- Manual sync: set the line and frame sync by hand when the automatic lock cannot find it, and set the picture polarity yourself. A polarity set by hand now stays as you set it.
- USB, LSB and VSB reception, each with a BFO and its own filters.
- Analog TV transmit, including narrow band TV on USB, LSB and VSB.
- Narrow band TV can send its sound on a carrier of its own, in wide FM or AM, with its own offset, bandwidth, deviation and level, and a sound timing control to line the sound up with the picture. Thanks wbus.

## OnAir server as the radio

- The desktop app can use an OnAir server as its radio, with no IQ over the link: Radio > Add network radio > OnAir server, then paste the link the server prints. The app tunes the server and shows its spectrum, waterfall and sound, at about 0.5 Mbit/s, so mobile data is enough.
- Each mode's own screens (tables, maps, decoded text, pictures) fill from the server's results.
- Scheduled jobs on the server: in Schedule, choose Jobs run on: The OnAir server. The jobs run there with the app shut and record IQ, sound and the decoded results. A past run's results can be shown again on the mode's screens.

## Transmit

- DAB / DAB+ carries your own sound: the microphone or any sound file, coded live as DAB+ (AAC) or DAB (MPEG Layer II).
- Up to four DAB services, each with its own sound (your audio, two tones, a melody or silence), coding, bit rate, sample rate, stereo or mono, protection level, service ID, programme type and slide show. The ensemble ID, UTF-8 labels and the transmitter's TII code can be set too.
- ATSC 3.0 sends your own picture or video file with its sound, encoded into the programme (up to 64 s of it go round).
- HD Radio AM: the analog AM level and the reduced digital bandwidth can be set.
- DVB-SH and ISDB-S send your transport stream or video file, or the multiplex with your programme names, like the other TV modes.
- Station: a song list plays as the transmitter's sound (add, remove, move, play, next, previous, shuffle, repeat). It shows now playing and the next songs, and has a station name and text. FM sends the song's artist and title over RDS, with RadioText+ tags. The remote API controls all of it, can set now playing from another player, and has events to wait on for song changes.

## Radiosonde prediction

- SondeHub has limited its public flight predictor to approved apps, so OnAir SDR no longer uses it. OnAir SDR's own predictor now does the whole job: while a sonde climbs it shows the path, the burst with its time and height, and the landing with its uncertainty circles.
- The wind forecast and terrain download for the prediction is now on by default (Offline mode still turns it off).
- "Predict now" in "me / prediction" works the prediction out again at once with a fresh wind forecast.

## New

- Band plans: Germany's full Frequenzplan. Download the PDF from the Bundesnetzagentur and pick it in Scan > Band plan > Import...: about 1800 bands from 0 to 300 GHz, each with its use. OnAir reads it on your computer and ships none of it. A plan can now have up to 5000 bands.
- Android: HD Radio has its own **Sound** tab: the station and logo, emergency alerts, the programs HD1, HD2 ... with song title, artist, album and album art, a **Listen** button per program, and the HDC codec imported in Settings > Codecs (build steps in docs/CODECS.md).
- Whole span: a skip list. The Skip button of a carrier, or Settings > Skip (MHz), keeps frequencies and ranges from taking one of the decoders (#971).
- Background brightness: choose how light or dark the background is. Graphite is the new default.
- The large "Choose a mode" window is back as an option, next to the compact mode picker.
- The show-spectrum button sits in the title bar of the mode window.
- Memories:
  - A "Save changes" button puts the current settings into the selected memory and keeps its name, group and notes.
  - A memory also keeps the spectrum and waterfall view: the frequency span and both dB ranges.
  - Shift+click on a group, or its right-click menu, folds or opens every group.
  - Memory names are shown next to calls in the DMR, TETRA and wide tables.
- Mouse wheel over the spectrum zooms the frequency only. Ctrl zooms both, Alt zooms the level.
- DMR: IDs and talkgroups can be shown as Tier III fleet numbers (328-20-223).
- DVB-T and DVB-T2: channel widths down to 125 kHz (1 MHz, 500, 333, 250 and 125 kHz).
- Airband: an Airport column, and channel lists you can save, load and bring back.
- Channelised voice: right-click a channel to ignore it.
- ADS-B map: a helicopter icon.
- Feeds: one tick sends the ACARS and VDL2 messages you decode to FlightDeck (Settings > Feeds > Upload).
- Map: the info box of a station has a Track choice: normal, highlighted with each report and its length, or hidden.
- FM: listening to the SCA audio subcarriers (67 and 92 kHz) is offered on every station, each marked when it is heard.
- Quansheng UV-K1 / UV-K5 V3 with the KScope app on the F4HWN firmware: Advanced > Quansheng scope shows the levels the radio sweeps over its USB cable, and a click makes the radio listen there (Mac and Linux).
- USRP: a field for UHD device arguments, and `--args` on the command line.
- Airspy: 12-bit sample packing can be switched on.
- Sample rates of 12, 13, 14 and 15 Msps.
- Keys for volume, the listening filter and transmit.
- Android: the HackRF RF amplifier, LNA and VGA can each be set in the radio settings, and the gain slider covers the full range again.
- ELAD FDM-S2 over USB, at 192 kHz to 6.144 MHz, with its attenuator. The radio needs ELAD's own FPGA image loaded first. Untested on a real FDM-S2: reports are welcome.

## Fixed

- Closing OnAir could end in a crash report ("terminate called without an active exception") when a background job had run, for example after radio restarts that failed (#871).
- Android: a SpyServer with an Airspy HF+ or another radio than the Airspy R2 now gets its own gain range and sample rates once connected; the gain stopped at 21 (#962).
- Horus balloons: a "Listen (USB)" switch plays the dial channel as upper sideband, so a balloon can be tuned by ear (#835).
- The Schedule window showed the last server's jobs after connecting to another OnAir server, and its buttons acted on that server's job numbers.
- A job's tick box in the Schedule window on a server stays as the server has it when the change does not go through.
- ATSC 3.0 let go of the old service's demuxers only on stop, so changing services often kept adding memory.
- The DRM programme guide of a service sent in stream mode was matched to the wrong service.
- TETRA: text messages over the transport layer (protocol 0x82 / 0x89) and plain ASCII under any other protocol or coding scheme show as text, not hex (#973).

- DMR: calls encrypted with ARC4 (enhanced privacy) are decrypted with a key you imported; the receiver never used your DMR keys (#972).
- The Favourites row of the mode list is always there, so mode favourites are found; the star at the top bar bookmarks a frequency (#977).
- AMBE voice (DMR, NXDN, dPMR, D-STAR, P25 phase 2): a clean frame skips the slow error correction, as was always meant (it never did).

- ISDB-S transmit: the main stream sent empty packets instead of the programme.

- DRM+: in the VHF bands DRM now gets its 100 kHz width, so the radio's DC spike no longer lands inside the DRM+ channel.
- Building from source on older Linux systems (glibc before 2.25) failed on a missing header.
- The analog TV raster window kept its place in every language.
- AM: after a retune, another station's sound could stay mixed in until a restart. A retune now clears the old station (#988).
- Pressing the X on a suggested-mode badge tuned to that spot as well. It now only dismisses the badge (#989).
- DMR: the panel and the sound follow the repeater you tuned, not a stronger neighbour (#990).
- Android: maps no longer run past the edge of their panel on a phone screen (#991).
- Passes: the map stays when the window is made narrow; it sits above the next pass (#984).
- CW zero beat finds the tone in a narrow passband.
- The mode list search reacts faster: it no longer scores every mode several times each frame.
- "Hear the signal" beside the volume works again in every build.
- MSK144 could crash on silence or on a signal at the top of its band.

## Thanks

venglin for the spectrum analyser and USRP fixes, and everyone who reported bugs and asked for features on GitHub and Discord.
