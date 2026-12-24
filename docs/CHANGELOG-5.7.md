# OnAir 5.7

5.7 stops the blinking of 5.6 and brings the features people asked for: DMR calls with your own key, narrow band TV with sound, a DRM website reader and more to send in DRM.

## Fixed first

- **The window no longer blinks.** 5.6 redrew everything every few seconds, on every system.
- **The panels on the left of the General receiver fold again.** Since 5.5 a click could open them but not close them.

## New

- **DMR with your own key**: encrypted (RC4) calls play with a key you typed in, also when the key has no ID and when OnAir joins in the middle of a call. If a call stays encrypted, the slot says why. OnAir only uses your own keys and never looks for one.
- **Narrow band TV**: the sound carrier beside the picture is found and played (WFM or AM). AM, USB, LSB and VSB pictures find their carrier by themselves and follow it, weak pictures hold better, and colour no longer turns green.
- **DRM broadcast websites**: read the pages a station sends, as text on the desktop and as the real pages on Android. Nothing is loaded from the internet.
- **DRM transmit**: a second station in the same signal, a programme guide you type in, a TPEG file, and a second slide show or website.
- **Meshtastic**: the European Narrow and Lite regions (EU_N_868 and EU_866) with their four presets.
- **ADS-B and AIS maps**: range rings can be set in the map's grid menu.
- **Russian**: the whole translation reviewed and extended.

## Android

- Update checks work again: the app read version numbers like 5.6 wrong and never saw a new one. Phones on an older version have to be updated by hand once.
- FM is clear on HackRF, SDRplay RSP1 and MSi2500 sticks: the radio's own spike no longer sits on the station. "Spike in the middle" in the settings lets you choose.
- "Tap tunes in steps" can also be switched where you pick the step.

## Fixed

- Narrow band TV transmit: the sound carrier sends your microphone, sound file or video sound. In 5.6 it sent a test tone instead.
- SpyServer with an Airspy HF+: stations below 635 kHz are where they belong.
- Hunt and the scanners take the radio's converter into account.
- TETRA shows its SNR in the top bar.
- DVB-T2: closing the receiver can no longer freeze OnAir.
- DRM: TPEG frames are counted correctly, and the log names the station that is playing.

## Thanks

PWxDev for the DRM website reader, Delta154 for the Russian translation, christofproft, perseus68-github, qmzz, xxj737, f-alex, el3ctr, sirevag, vgasparyan, hdphilip, ur8us and ur5fan for their reports and requests, and everyone who reported bugs and asked for features on GitHub and Discord.
