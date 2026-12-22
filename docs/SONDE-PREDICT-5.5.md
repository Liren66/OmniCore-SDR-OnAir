# Radiosonde landing prediction 5.5

Core: `core/include/dect2/sonde/` (`sonde_wx_models.h`, `sonde_wx_noaa.h`, `grib2.h`, `sonde_burst_prior.h`, `sonde_wind_bank.h`, `sonde_land_area.h`, `sonde_hearing.h`, `sonde_calib.h`, `sonde_prelaunch.h`, `sonde_extpred*.h`).
App: `app/sonde/sonde_predict_ui.cpp`.

5.5 builds on the 4.0 predictor ([SONDE-PREDICT-4.0.md](SONDE-PREDICT-4.0.md)). Everything in 4.0 still works the same way. 5.5 adds
better winds, better guesses while the sonde still climbs, and new views on the map.

## What goes into a prediction

1. **Three weather models.** One Open-Meteo request asks for GFS, ECMWF IFS and DWD ICON together. When two or more answer, their
   average is the forecast wind and the spread between them is the forecast's error, layer by layer (at least 1 m/s). A layer where
   the models disagree counts for less and widens the landing area. With one model, it is that model with the 4.0 error (2.5 m/s).
2. **Near-ground winds.** In the lowest 1.5 km above the ground, winds at 10, 80, 120 and 180 m and the lowest pressure levels
   from Open-Meteo's best-match model are used. It picks a fine regional model where there is one.
3. **NOAA GFS as a fallback.** If Open-Meteo does not answer, the app asks NOAA's NOMADS server for GFS winds and heights as a GRIB2
   file (latest run, then the run six hours before). If that fails too, the prediction runs without a forecast.
4. **Winds shared between sondes.** Every layer wind measured by a sonde this app decoded, on the way up or down, goes into a
   wind bank (kept 12 hours, up to 50 sondes, saved in the cache folder). Another sonde uses it for the layers it did not measure
   itself. Older and more distant winds count for less (1 m/s per hour, 2 m/s per 100 km). No network is involved.
5. **The burst timer and the launch site's history.** While a sonde climbs, the app needs a burst height and a fall rate. Best
   source first: the RS41 burst-kill timer; the median of past flights from the same launch site (at least 3 flights); your
   settings. The ensemble draws burst height and fall rate from the site's own spread.
6. **Calibration from your own flights.** Predictions made at 10, 5, 2, 1 km, 500 m and 200 m above the ground are kept for each
   sonde. When it is seen landed, they are scored. With 5 or more flights, the app widens or narrows the landing areas to match how
   far off your predictions really were (a factor between 0.5 and 3 per height). The last 100 flights are kept in a file.

## What you see

- **Shaded landing areas** for 50, 80 and 95 % of landings. Setting "landing area": shaded, circles or both (default both).
  The ensemble dots, the circles and the ellipse of 4.0 are still there.
- **The lost-signal view.** When the last frame is more than 20 s old and the sonde was falling above the ground, the app marks
  where it is probably now on its path and says "lands in m:ss" or "landed about HH:MM UTC (n min ago)".
- **Hearing help** (needs terrain and your position, from the chase GPS or else your home position): "you should hear it down to
  about X m above ground", and the best spot to listen, within 10 km of the landing point, as the straight-line distance from you.
  It does not plan roads.
- **Before-launch predictions.** For a launch site whose launch time is expected within 3 hours, a faint flight from the site
  labelled "next launch HH:MM UTC". It needs a wind forecast or the wind bank.
- **Your median error** from 5 km, after 5 flights: "your median error from 5 km: X m (n flights)".

## Options and defaults

In the sonde panel (landing prediction) and "me / prediction":

| Option | Default |
|---|---|
| landing prediction 4.0 (on / off) | on |
| landing area (shaded / circles / both) | both |
| hearing help | on |
| before launch | on |
| wind forecast (Open-Meteo, none) | Open-Meteo |
| Download terrain and wind forecasts | on |
| Your own Tawhiri server | empty (off) |
| Network prediction feed | off |
| ensemble members | 200 |
| final approach window | 60 s |
| drift reach below | 600 m |
| wind change since ascent | 1.0 m/s per hour |
| burst altitude / descent at sea level | 30 km / 5 m/s |

"forget shared winds" empties the wind bank.

## Network and privacy

Nothing is sent unless "Download terrain and wind forecasts for the landing prediction" is on and Offline mode is off. The app
never sends your own position, only sonde, landing and launch-site points rounded to 0.25 degrees.

- **Open-Meteo** (api.open-meteo.com): up to three points rounded to 0.25 degrees and the hour, at most every 2 minutes.
- **NOAA NOMADS** (nomads.ncep.noaa.gov): a small box around those points, only when Open-Meteo did not answer.
- **Terrain server:** the names of the 1 degree tiles, as in 4.0.
- **Your own Tawhiri server** (off by default): only if you enter its address. For the selected sonde, at most every 2 minutes, it
  receives the sonde's position (rounded to 0.25 degrees), height and time. Its path is used as one more wind model.
- **Network prediction feed** (off by default): one MQTT-over-WebSockets connection to the radiosonde network. It sends the serial
  numbers of the sondes you are receiving (up to 8) and nothing else. Its prediction is drawn as a separate thin line.

The app never contacts any public prediction service.

## Accuracy

These are **simulated flights**, run on GitHub (`ctest sonde_predict_harness55`, run 50819183334, Linux, all checks passed), built the same way as the 4.0
flights. Median error in metres, 4.0 to 5.5, at the height above the ground where the prediction was made; the number of flights
evaluated is in brackets. The groups are the ones where 5.5 has something new to use.

| Group (20 flights each) | 10 km | 5 km | 2 km | 1 km | 500 m |
|---|---|---|---|---|---|
| Three models, one biased by 3 m/s, ascent missed | 1774 to 1149 (13) | 1127 to 918 (20) | 461 to 367 (20) | 301 to 293 (15) | 270 to 226 (8) |
| Front in the lowest km, near-ground forecast | 1508 to 1380 (20) | 972 to 683 (20) | 471 to 366 (20) | 318 to 381 (13) | 202 to 220 (9) |
| Ascent missed, a flight 1 h earlier 20 to 30 km away | 1661 to 1306 (17) | 665 to 476 (19) | 343 to 244 (20) | 333 to 230 (17) | 198 to 149 (9) |

Climbing sondes, error of the landing point predicted at that height of the climb:

| Group | 4 km | 10 km | 20 km | 28 km |
|---|---|---|---|---|
| Burst timer (set 50 to 90 min after launch) | 29045 to 13622 | 32972 to 13292 | 18165 to 9082 | 14798 to 13413 (2 flights) |
| Site history of 5 flights | 17950 to 8485 | 19540 to 11156 | 18585 to 7250 | 10783 to 7225 |

How often the true landing was inside the circles (r50 / r95) and inside the drawn 50 % / 95 % areas:

| Group | r50 / r95 | 50 % / 95 % area |
|---|---|---|
| Three models | 78 % / 99 % | 74 % / 97 % |
| Front in the lowest km | 51 % / 93 % | 48 % / 89 % |
| Wind bank | 51 % / 96 % | 56 % / 96 % |
| Burst timer, climbing | 55 % / 96 % | 47 % / 90 % |
| Site history, climbing | 47 % / 88 % | 40 % / 77 % |

The test fails if the burst timer group leaves 42 to 58 % inside r50, 89 to 99 % inside r95, 40 to 60 % inside the 50 % area or
more than 85 % inside the 95 % area. On macOS the random draws differ; there the timer group gave 53 % / 95 % and 50 % / 91 %.

What the numbers say:

- Errors fall most with the models in the first group and with the wind bank, and while the sonde still climbs.
- With a burst timer the error is about half of 4.0's. The spread of a timer flight is widened (1.4 times, then r50 1.25 times and
  r95 0.95 times) so its circles hold about as many landings as they say; the predicted point itself is not moved.
- With a site history the 95 % area is still on the small side (77 to 88 %).
- In the front group, 1 km and below the result is about the same or a little worse than 4.0 (a few tens of metres, on 9 to 13
  flights).
- These flights are made up by a simulator, not real flights. The wind, the models' errors and the sonde's noise are invented, so they
  show that each part helps, not what you will see on a given day.

## Credits and data licences

Listed in `THIRD_PARTY.md` and the in-app Credits:

- **Weather data by Open-Meteo.com**, CC BY 4.0, with ECMWF IFS and DWD ICON data through Open-Meteo, also CC BY 4.0.
- **NOAA / NCEP GFS** through NOMADS: public domain.
- **Tawhiri** (Cambridge University Spaceflight, GPL-3.0): only its web API on your own server is called.
- **The radiosonde network's prediction feed:** the data service the feed comes from.
- Saved samples used by the tests, credited the same way: the Open-Meteo multi-model answer
  (`tests/data/sonde/predict/openmeteo_multi_sample.json`) and a NOMADS GRIB2 subset (`tests/data/sonde/predict/nomads_gfs_sample.grib2`).
- Terrain, EGM96 and the test flights: see [SONDE-PREDICT-4.0.md](SONDE-PREDICT-4.0.md).
