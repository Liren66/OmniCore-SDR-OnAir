# HDZero digital FPV video (5.8 GHz)

The mode **HDZero (digital FPV)** (TV group) receives the digital video link of HDZero FPV transmitters. Receive only.

**Tested only with our own test signal.** No real HDZero transmitter has been received yet. There is no official specification of the signal: the receiver
follows a published description measured by others on a few transmitters, and our test generator follows the same description, so both can be wrong
together. If you have a transmitter, an IQ recording is very welcome.

## What you need

| Signal | Width | Sample rate needed |
| --- | --- | --- |
| Wide (720p60, 960x720p60, 540p90, 540p90 crop, 1080p30) | 27 Msps clock | 27 Msps or more (bladeRF, USRP) |
| Narrow (540p60) | 17 Msps clock | 17 Msps or more (a HackRF at 20 Msps is enough) |

The default is 30 Msps on race channel R1 (5658 MHz). The channel list on the right holds R1 to R8, E1, F1, F2 and F4; any other frequency can be typed in.
When a signal is found but the sample rate is too low for it, the screen says so.

## What you see

* The live picture, shown with the aspect the transmitter says it has (720p60 is coded as 960x720).
* State, video mode, modulation error ratio, frequency offset, pictures received whole or damaged, pictures decoded or dropped.
* The status packet: flight controller name and version, aspect, video format code, camera, font, controller lock, temperature level and counter.
* The on-screen text rows the transmitter sends (characters outside plain ASCII show as a middle dot; the font is not reproduced).
* The constellation, the capture's level, the sample clock error and the number of lost symbols and damaged packets.

The picture has no error correction on the air, so a weak signal shows as noise in the picture and not as missing frames. When the computer cannot keep up with
decoding, pictures are dropped and counted.

## Test signal

The built-in synthetic source sends a test picture with a moving bar, a status packet and two rows of text. Below a 26 Msps sample rate it sends the narrow
signal.
