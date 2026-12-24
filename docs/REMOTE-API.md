# Remote control API

A small HTTP/1.1 + WebSocket server so scripts and other programs can control OnAir SDR. Version 1, all paths under `/api/v1/`.
Settings: Server > Data feeds > Remote control API. It is off until you turn it on.

## Safety rules

- Listens on `127.0.0.1` only. "Let other computers connect" (LAN) is an explicit switch and needs a token.
- Token: generated on first use, stored in the preferences, never written to the log. Send `Authorization: Bearer <token>` (or `?token=` for WebSocket
  clients that cannot set headers). Compared in constant time. "Programs on this computer need the token too" is on by default.
- No CORS headers are ever sent; a request with a foreign `Origin` or a non-loopback `Host` on a loopback connection is refused (403).
- Rate limit 20 requests/s per address (burst 40), then `429` with `Retry-After`. Header block at most 8 KB, body at most 4 KB, path at most 512 bytes,
  16 connections (8 WebSockets), 5 s to send a request. POST needs `Content-Type: application/json` and a flat JSON object.
- The API can transmit (3.2): `GET /api/v1/tx` (state), `POST /api/v1/tx/start` (body: `mode`, `mhz` or `hz`, `gain_db`, `amp`, `loop`, `seconds`, `test`, `callsign`, `grid`, `dest`, `name`, `text`, `device`, `carrier`, `sound`) and `POST /api/v1/tx/stop`; rigctl `T 1` starts the transmission set up in the Transmit window, `T 0` stops it, `t` reads it. The explicit command is your decision: the answer carries a `warnings` list (licence, band, gain, amplifier, hardware). You are responsible for the law and for your hardware; overdriving or a long duty cycle can damage the radio. The one-time transmit notice must have been accepted in the app. The map guard applies: nothing is uploaded to the map server while transmitting and for 10 minutes after.
- The API has no way to read or write voice keys or credentials, or change security settings. A path naming such a thing
  (key, credential, password, secret, token, security, settings, config, ...) is refused with 403 whatever the program offers.
- Errors are `{"error":"..."}` with the HTTP status. `501`: this program does not offer that endpoint.

## Endpoints

GET (no body):

| Path | Answer |
|---|---|
| `/api/v1` | name, version, the endpoint list |
| `/status` | running, device, mode, frequency, rate, gain |
| `/devices` | the radios and sources |
| `/radio` | the radio's own settings (`settings`: key, type `bool` / `choice` / `number` / `text`, label, help, value, default, allowed values or range), `hasBiasTee`, `biasTee`, the converter and decimation (`extra`), the radios to choose from. onair-server 5.6; the status has `radioSeq`, which changes when this does |
| `/modes` | modes (`family`, `name`, `sub`) that `/mode` accepts |
| `/telemetry` | the active mode's telemetry |
| `/spectrum?bins=N` | latest spectrum line, 16 to 4096 bins (dBFS, strongest bin of each group) |
| `/memories` | memory list, read only: id, name, freqHz, mode, group, tags |
| `/scheduler` | the TV recorder's scheduled jobs, read only |
| `/audio` | `{"volume":0..1,"muted":bool}` |
| `/recording` | IQ and audio recording state (file name only) |
| `/metrics` | Prometheus / OpenMetrics text: running, frequency, rate, gain, dropped samples, signal lost, load, delivered percent, decoded messages (`onair_*`). Plain text, not JSON; same token rules as the rest. Scrape it with Prometheus or Grafana Agent (`metrics_path: /api/v1/metrics`, `authorization: credentials: <token>`) |
| `/events?since=N&max=N` | decoded messages since number N (omit `since`: from now); answer `{"gap":bool,"next":N,"events":[...]}` |
| `/rotator` | antenna rotator state |
| `/ws` | WebSocket, see below |

POST (JSON body, answer `{"ok":true}`):

| Path | Body |
|---|---|
| `/start` | `{"device":2}` (optional index) |
| `/stop` | `{}` |
| `/mode` | `{"family":N,"sub":"id"}` (receiver must be stopped) |
| `/frequency` | `{"hz":162550000}` or `{"mhz":162.55}` |
| `/samplerate` | `{"hz":2400000}` or `{"msps":2.4}`; 0 = automatic |
| `/gain` | `{"db":30}` (also turns the AGC off) |
| `/radio` | `{"key":"rfnotch","value":"1"}`, or several at once: `{"ppm":-1.5,"bias_tee":true}`. An unknown key or a value outside the list or range answers 400 and changes nothing; an empty value goes back to the default. onair-server 5.6 |
| `/autogain` | `{"on":true}` |
| `/bandwidth` | `{"hz":12500}` or `{"khz":12.5}` (not the General receiver) |
| `/squelch` | `{"on":true,"auto":false,"db":-60}`, optional `"tone":"88.5"` or `"D023N"` (General receiver, NFM) |
| `/volume` | `{"level":0.5}` |
| `/mute` | `{"on":true}` |
| `/recording/start` | `{"kind":"iq"}` or `{"kind":"audio"}` (General receiver) |
| `/recording/stop` | `{}` |
| `/rotator/goto` `/stop` `/park` | `{"az":120,"el":30}`, `{}`, `{}` |

Waterfall: poll `/spectrum` or use the WebSocket spectrum stream (`fmt:"u8"` gives bytes); a client builds the waterfall from the lines.

## WebSocket `/api/v1/ws`

Send flat JSON to choose what you get: `{"telemetry":true,"spectrum":true,"bins":512,"fps":5,"fmt":"u8","events":true,"audio":true,"arate":16000}`.
Frames: `{"type":"telemetry","data":{..}}`, `{"type":"spectrum","data":{..}}`, `{"type":"event","data":{<message line>}}`, `{"type":"gap"}` (messages were
dropped because you were too slow), `{"type":"error",...}`.

## Decoded-message line

One JSON object per message (WebSocket, `/events`, UDP):

```
{"v":1,"type":"pager.message","time":1760000000.5,"mode":"POCSAG","freqHz":153350000,"fields":{"text":"hello","address":1234}}
```

`type` is the automation event type; `fields` depends on the type. A line over 1399 bytes is sent without `fields` and with
`"truncated":true`. The ring behind `/events` keeps the last 512 messages.

## UDP output

Settings: "Send decoded messages as UDP JSON lines". One line per datagram (newline ended, at most 1400 bytes) to the dotted IPv4 address and port you
give; `255.255.255.255` broadcasts. Off by default; nothing is sent anywhere else.

## rigctl (Hamlib rigctld subset)

Settings: "rigctl server", default port 4532, `127.0.0.1` only unless "let other computers connect" (the protocol has no login). Commands: `f`/`F`
frequency, `m`/`M` mode (General receiver: FM WFM AM USB LSB CW), `t`/`T` (always receiving; `T 1` is refused with `RPRT -11`), `s`/`S` (split off), `l STRENGTH`,
`v`, `q`. Unknown: `RPRT -4`. Use it as a "Hamlib rigctld" radio in gpredict for Doppler tuning (`F`). 4 connections, 256 byte lines.

## Examples

`docs/examples/remote-api/` has curl scripts and a Python client. Quick check:

```
TOKEN=...   # Server > Data feeds > Remote control API > Copy token
curl -s -H "Authorization: Bearer $TOKEN" http://127.0.0.1:8765/api/v1/status
curl -s -H "Authorization: Bearer $TOKEN" -H 'Content-Type: application/json' -d '{"mhz":162.55}' http://127.0.0.1:8765/api/v1/frequency
echo "f" | nc 127.0.0.1 4532
```

## Live RDS (FM transmitter)
`GET` / `POST /api/v1/x/rds` change the station name, radio text, PI, PTY and flags while the FM transmitter is on the air. See [RDS-LIVE.md](RDS-LIVE.md).

## Station (transmitter)
The station behind the transmitter: a song list that plays as its sound, now playing, the station's name and text. FM sends the name as PS and the song as radio text, with RadioText+ title and artist tags. Start a transmission with `"sound": "songs"` in `POST /api/v1/tx/start` to play the list (`microphone`, `file`, `tone` and `silence` pick the other sounds). Songs are added by name from the music folder (Transmit window, Song list; by default the `Station` folder in OnAir's data folder); paths are refused.

| Endpoint | Body | Does |
|---|---|---|
| `GET /api/v1/tx/station` | | the state: `name`, `text`, `shuffle`, `repeat`, `playing`, `ended`, `current`, `now` (title, artist, album, seconds, elapsed, song, item, next), `songs`, `folder`, `folderSongs`, `event` |
| `POST /api/v1/tx/station/set` | `name` (max 64), `text` (max 256), `shuffle` (true/false), `repeat` (`list`, `one`, `once`) | changes any of them |
| `POST /api/v1/tx/nowplaying` | `title`, `artist`, `album`, `seconds`, `elapsed`, `next` (one per line) | now playing from another player; it wins over the song list; an empty `title` clears it |
| `POST /api/v1/tx/songs/add` | `file` (a name in the music folder) or `all: true`; `at` (the number it gets, 0 or absent: the end) | adds |
| `POST /api/v1/tx/songs/remove` | `song` (its number, 1 is the first) | removes; the song playing goes on to the next |
| `POST /api/v1/tx/songs/move` | `song`, `to` (a number, `up` or `down`) | moves |
| `POST /api/v1/tx/songs/play` | `song` | plays it now |
| `POST /api/v1/tx/songs/next`, `/previous`, `/clear` | | skips, or empties the list |
| `GET /api/v1/tx/station/events?since=N&wait=S` | | the events after `N` (omitted: from now), waiting up to `S` seconds (max 30) for one: `{"next": N, "events": [...]}`; types `song`, `skip`, `list`, `ended`, `error`, `nowplaying`, `station` |

```sh
curl -s localhost:8765/api/v1/tx/songs/add -H 'Content-Type: application/json' -d '{"all": true}'
curl -s localhost:8765/api/v1/tx/start -H 'Content-Type: application/json' -d '{"mode": "fm", "mhz": 99.5, "sound": "songs"}'
curl -s 'localhost:8765/api/v1/tx/station/events?since=0&wait=30'
```
