# Unknown signal reader

The mode **Unknown signal reader** looks at one digital signal, works out how it is sent, turns it into bits and shows any plain text or checked
frames in them. Receive only.

**Tested only with our own test signals so far.** Nothing is decrypted or guessed: what is encrypted or not understood stays as bits.

## How to use it

1. Tune to the signal. It does not have to be in the middle, only inside the width.
2. Leave **Width** at 12.5 kHz, or set it at least as wide as the signal. A preset or any typed value works (800 Hz, 6.25k, 0.05 MHz). The
   reader finds the strongest signal inside the width and reads in that signal's own band. **reads in** shows this band: how wide it is and how
   far from the tuned frequency. Make the width narrower when another signal in it is stronger; too narrow cuts the signal.
3. Wait a few seconds. The state goes from *listening* to *signal found* to *reading* once two measurements in a row agree.

Rest the mouse on the headline to see why the reader decided so.

## What it finds out

* The keying: on/off (OOK), two or four frequencies (2-FSK, which includes MSK and GMSK, and 4-FSK), two, four or eight phases (BPSK, QPSK, 8PSK).
* The symbol rate, the shift between the frequencies, the carrier's offset, the width used, the signal-to-noise ratio, and the length and
  spacing of bursts.
* The bits, in rows. When a frame repeats, each row is one frame long, so its fixed parts stand in columns.

## What it can read in the bits

* Text in ITA2 and MTK-2 (teleprinter), ITA3 and CCIR 476 (error-detecting teleprinter codes, also sent twice), and 7 or 8 bit ASCII, with or
  without start and stop bits, in either polarity and bit order.
* HDLC frames, as used by packet radio, when their checksum is right. They are shown as bytes.

Signals and frames that were read are kept in the list on the right and can be saved.

## Limits

* It needs a clear signal. Near 10 dB, GMSK, 8PSK and some FSK signals are often not read.
* A signal is recognised after several seconds. One that took longer than about ten seconds loses its beginning in the text.
* Sync words, other checksums, line codes and scramblers are not worked out yet. Such signals stay as bits.
* Teleprinter signals with one and a half stop bits have not been tested.
* It reads one signal at a time, the strongest inside the width, and stays with it until it ends. A steady carrier counts as a signal too.
* When nothing is read in the band it found, it tries a wider one after some seconds, then the whole width, and then starts again.
* Analog signals and signals with many carriers are not read.
* With a width above about 0.4 of the sample rate the radio's own centre line falls inside the channel. Choose a higher sample rate then.

## Test signal

The built-in synthetic source sends teleprinter text, packet frames, frames of a fixed length, or bursts.
