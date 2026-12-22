# The main window

There is one interface. From top to bottom:

1. **Menu row** (26 px): File, View, Tools, Settings, Help. At the right end: Receive | Transmit | Ham | Scan.
2. **Control row** (46 px): Start / Stop, the frequency to the hertz, the bookmark star, the mode button, the SNR and ADC level bars; at the right end mute, volume, sound settings and Record. Each of these controls is only here.
3. **Receiver tabs** (25 px): one tab per receiver with its mode and frequency, and + for another radio.
4. **The body**, in three columns. Both dividers can be dragged; a double click puts them back.
   - Left (272 px): folding sections. Source (device, sample rate, gain, correction), the mode's own settings under the mode's name, Display (FFT size, averaging, levels, waterfall) and Advanced (the radio's own settings).
   - Middle: a line with the span, the bin width, the strongest signal and the value under the mouse, then the spectrum and the waterfall. F6 folds them.
   - Right: the mode's data, its tabs (Receiver, History, Log and the mode's own) and its list (stations, aircraft, messages).
   A window too narrow for the right column stacks the data and the tabs under the spectrum.
5. **Status line** (22 px): state, signal, sample rate, load, dropped samples, CPU, memory, the last log line, the clock.

The mode button opens the mode list under it: a search field, the groups on the left, the modes in two columns (M opens it from anywhere).

The General receiver has its own body ([GENERAL-4.0.md](GENERAL-4.0.md)). View > Workspace and View > Docking arrange the same panels freely, and View > Touch interface is the layout for tablets and phones.

Colours: neutral greys, 1 px rules, square corners, blue only for what is selected, amber and red only for a warning or an error. They are data in `app/ui/palette_data.h` (`tests/app/test_palette.cpp` checks the contrast); Light and High contrast are in View > Brightness.

Code: `app/ui/ui2.cpp` (the body), `ui2_shell.cpp` (the rows and the side panel), `ui2_widgets.cpp`, `ui2_theme.cpp`, `mode_picker.cpp`, `app/state/receivers.cpp` (the tabs).

## Timestamps (#218)

View > Time display > "Timestamps in logs and exports": **From the computer clock** (default) or **From the signal time**. The computer clock is read when a result is decoded (`dect2::timesrc::stamp()`, `core/include/dect2/common/time_source.h`), so lost samples and Stop / Start cannot shift it; signal time counts from the start of the stream and is repeatable for files. Decoders store the stamp with the result and the screens and exports call `timesrc::epoch()`; exports use ISO 8601 with milliseconds and the offset (`timesrc::iso8601`). The mesh decoders use it so far; other modes already stamp results with the computer clock when they are decoded.
