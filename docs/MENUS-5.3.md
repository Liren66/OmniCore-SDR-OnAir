# Menus and windows 5.3

Every tool has one entry in one menu, and no menu has submenus of tools. Windows that do the same kind of job are the tabs of one window.
The table is in `app/ui/menu_groups.h` (test: `menu_groups`); the shared windows are in `app/ui/window_groups.cpp`.

| Menu | Entries |
|---|---|
| Receive | Frequencies, Memory (quick list), Shared channel list, Passes, Multi-radio trunking |
| Decode | Map, Messages, Transcripts, Signals in view, Recordings, Alerts, Voice keys, Data and backup |
| Analyse | Signal Lab, Mode Builder, Direction finder, Passive radar, Interference hunter, Propagation, Antenna designer, Antenna rotator, Calibrate frequency |
| Server | Data feeds, EchoLink, LAN swarm (after the server's own items) |
| Advanced | Transmit, Signal generators, nRF24 / ESP32 radio, Plugins |

## Windows with tabs

| Window | Tabs |
|---|---|
| Frequencies | Memory, Known frequencies, Satellites |
| Alerts | Watchlists, Automations, Record on decode, Scan hits |
| Recordings | Recordings, Schedule, Images |
| Messages | Messages, Search everything heard |
| Signals in view | Everything in view, Conversations |
| Signal Lab | Signal Lab, Protocol lab |
| Data and backup | Datasets, Data packs, Backup and restore |
| Signal generators | TX studio, Digital video generator |
| Data feeds | Data feeds, Integrations, Wireshark |

- The menu opens a window on the tab it was last on. Ctrl+M opens Memory, Ctrl+Shift+F Known frequencies, and the command palette finds every tab by name.
- Frequencies can be popped out into a window of its own (the button at the right of its tabs).
- Each tab keeps its own "is open" flag in `App`, so a saved workspace from an older version still opens the right one.

## Scan view

The old Scanner and Sweep scanner windows are the **Memories** and **Survey** tabs of the Scan view (the Scan button at the top):
Sweep, Hunt, Memories, Survey, Channels, Radios, Lists, Log.

## Gone

Reception doctor, Insights, RF fingerprint, Station health, My station, Surprise me, the guided tour and lessons, the star prompt, the
recording library (its "open in another mode" is in Recordings), Memory and Frequencies as tabs of the main screen, and the Tools section of the side panel.
Tags and notes of the recording library are taken over by Recordings.
