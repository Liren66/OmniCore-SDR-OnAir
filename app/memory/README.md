# app/memory

The Memory panel: the frequencies a user keeps, with the mode and receiver settings they were stored with. The model, the files and the recall order are in core (`core/include/dect2/channels/memory_bank.h`, `core/src/channels/memory_*.cpp`); this folder is the receiver side and the screens.

## What you can do

- **Open it:** Receive > Memory..., `Ctrl+M`, or the **M** menu in the menu bar. The General receiver also has it as a tab under the waterfall.
- **Store current:** keeps the frequency, mode and sub-mode, sample rate, channel bandwidth, the gains of the radio and the mode's options. The name is prefilled with the station's own name when the mode reports one (FM: the RDS name), else "mode frequency". A memory on the same frequency and mode asks: update it, add another, or go back.
- **Recall** (double-click a row, the Recall button, or a line of the **M** menu): switches to the stored mode, applies its options, gains and sample rate, then tunes. A running receiver is stopped and started again when the mode or the sample rate changes, retuned live when only the frequency does; a stopped one is set up for its next start. **Frequency only** tunes and leaves the mode alone. A memory whose mode this build does not have says so and changes nothing.
- **On the spectrum:** a bookmark's name stands at its frequency on the spectrum and the waterfall, in its own colour. A click opens its mode with the settings it keeps. A right click on the spectrum offers **Add a bookmark here...** (this mode or another one, a name, a colour); a right click on a name opens, edits or deletes the bookmark, or puts the current settings into it.
- **Receivers:** with several receivers open a "Recall on" box picks RX1..RX4; by default it is the receiver on screen.
- **Find and order:** the search box matches name, notes, tags, group, mode, and a typed frequency (`162.4` finds 162.4000 and 162.4125; `162` finds the 162 MHz band). Sort from the box or by the table headings; drag a row to reorder in "Manual order" (no search, no groups). Favourites (the star) stay at the top; groups are folded sections.
- **Sub-groups:** a group name can be a path, `Public Safety/City/Fire`; the panel shows the groups as a tree, a parent counts what is below it, and the folds are remembered. The right click on a group scans it (with every group below it, each memory with its saved settings), renames or deletes it; drag a memory or a group onto a group to move it, with a 20-second **Undo**. A `/` with a blank beside it (`Fire / EMS`) is part of the name.
- **Delete** has a 20-second **Undo delete**. **Edit** changes every field, including the options as `key=value` lines.
- **Import / export:** CSV and JSON (UTF-8). Import also reads a plain list of `frequency,name` lines (MHz; `kHz` / `Hz` units accepted; a bare number of 30000 or more is Hz) and SDR++ Frequency Manager / Bookmarks Manager exports (frequency, bandwidth, name and list; its mode numbers are not mapped). Dedicated Bookmarks manager fields `notes` and `geoinfo` are added to the memory's Notes field; SDR++ JSON export writes them back as separate fields, splitting `Geoinfo:` from Notes (further info: https://github.com/darauble/bookmark_manager). Duplicates are skipped.
- **RadioReference:** the **RadioReference...** button next to Import brings in a county's frequencies. United States: type your own RadioReference user name, password and application key (RadioReference issues the key; OnAir SDR ships none) and a ZIP code; they are kept in OnAir's settings on this computer and sent only to RadioReference. United Kingdom: save the list from radioreferenceuk.co.uk as a CSV file and use **Load CSV...**. Either way you get the usual import list with tick boxes before anything is added; the imported names show on the waterfall like any memory (Auto labels). More in `docs/radioreference.md`.
- **Scan memories:** hands the memories marked "Include in the memory scan" (and that have a mode) to the Scanner, which tunes each one, switches the mode, listens for the dwell time and stops while the receiver reports a signal or lock. The Scanner's own list is kept aside and comes back with "Back to my list".

## Where it is kept

`memories.json` in the data folder (the same folder as the results; `DECT2_DATA_DIR` moves it). Saved after every change, by writing `memories.json.tmp` and renaming it over the file. A file that cannot be read at all is copied to `memories.json.corrupt` before anything can overwrite it; unknown fields and bad entries are ignored with one log line each on stderr. At most 10000 memories.

File format, version 1: `{"format":"onair-memories","version":1,"memories":[ {...} ]}`. Every field but `freqHz` is optional: `name`, `freqHz`, `mode` (the Scanner's mode id: a protocol id such as `pocsag`, the mode's own id, or `dvb atsc dab atsc3 isdbt fm`), `subId`, `family`, `stdMode`, `sampleRateHz` (0 Auto), `bandwidthHz`, `radio`, `gain` {`lna`,`vga`,`amp`,`db`}, `options` {key: value}, `group`, `tags` (comma separated), `notes`, `colour` (0xRRGGBB), `lastUsed`, `created` (unix time), `favourite`, `scan`, `dwellSec`.

CSV: a header row, then one memory per line, RFC 4180 quoting (commas, quotes and line breaks inside quotes), comma or semicolon delimited, columns `name, frequency_mhz, mode, sub_id, family, std, sample_rate_hz, bandwidth_hz, radio, lna, vga, amp, gain_db, group, tags, notes, colour, last_used, created, favourite, scan, dwell_s, options`. `options` is `key=value;key=value` with `%3B`, `%3D`, `%25` for those characters.

## The settings of a mode

A bookmark keeps every setting the mode's own screen saves (WEFAX lines a minute and slant, FT8 sub-mode and period, pager speeds ...) as options `set.<name>`, without anything written per mode: a screen loads its settings inside a `modeset::Load` (`app/state/mode_settings.h`), and what it reads there is what a bookmark keeps. A recall writes the values back and has the screen load again; a running receiver is started again when one of them changed. A bookmark can only set what the open mode reads itself, and never credentials, positions, addresses, consents or anything that sends data out (`modeset::allowed`), so an imported list is safe. "Open with the mode's settings" in the edit dialog drops them.

## Adding the options of a mode

For settings that are not saved by the mode's screen.

A mode keeps its settings in `App` fields or in its own state. To have a memory carry them, register them where the mode is, with no other change:

```cpp
static MemoryOptionReg reg{{"myKey", [](const App& a) { return a.family == 99; },       // exists in this mode
                            [](const App& a) { return std::to_string(a.myValue); },     // read
                            [](App& a, const std::string& v) { a.myValue = atoi(v.c_str()); }}};   // put back (as the mode's own control does)
```

The built-in options are in `memory_options.cpp` (FM de-emphasis, mono, channel filter, RDS region; pager and packet width; DTMB and ISDB-T width; DVB-T/T2 width; analog TV); the general receiver registers its own in `general_ui.cpp`.

## Files

`memory_options.*` (capture, recall, the shared bank), `mode_bookmark.*` (the mode's settings in a bookmark), `memory_ui.cpp` (window, tab, tables, the **M** menu), `memory_edit.cpp` (edit and duplicate dialogs), `memory_selftest.cpp` (`--memory-selftest`).

## Tests

`tests/channels/test_memory_bank.cpp` (the model, files, recall order), `tests/app/run_memory_recall.cmake` (a hidden run of a renamed copy of the program applies memories to a receiver and checks the state; macOS and Windows).
