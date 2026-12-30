// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The SDRplay API calls of a single-tuner run (test_sdrplay.cpp), written down by tests/source/native_fakes.cpp
R"calls(GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs2000000 ppm0.00 bw200 if0 rf7100000 lna6 gr42 agc0 dec0/1 port0 notch000 bias0
Update tuner1 00020000 00000000
  fs2000000 ppm0.00 bw200 if0 rf14200000 lna6 gr42 agc0 dec0/1 port0 notch000 bias0
Update tuner1 c0008002 00000000
  fs2000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc0 dec0/1 port0 notch110 bias0
Update tuner1 01000000 00000000
  fs2000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Uninit
Init fs2000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc3 dec1/8 port0 notch110 bias0
Uninit
Init fs8000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs2000000 ppm1.50 bw600 if450 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs6000000 ppm1.50 bw1536 if1620 rf14200000 lna5 gr46 agc3 dec1/2 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs8000000 ppm1.50 bw5000 if2048 rf14200000 lna5 gr46 agc3 dec1/2 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs8000000 ppm1.50 bw8000 if0 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Update tuner1 00020000 00000000
  fs8000000 ppm1.50 bw8000 if0 rf21000000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner2 mode1 fs0
GetDeviceParams
Init fs2000000 ppm0.00 bw200 if0 rf7100000 lna6 gr42 agc0 dec0/1 port0 notch000 bias1
Update tuner2 00020000 00000000
  fs2000000 ppm0.00 bw200 if0 rf14200000 lna6 gr42 agc0 dec0/1 port0 notch000 bias1
Update tuner2 c0008002 00000000
  fs2000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc0 dec0/1 port0 notch110 bias1
Update tuner2 01000000 00000000
  fs2000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias1
Update tuner2 08000000 00000000
  fs2000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Uninit
Init fs2000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc3 dec1/8 port0 notch110 bias0
Uninit
Init fs8000000 ppm1.50 bw200 if0 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner2 mode1 fs0
GetDeviceParams
Init fs2000000 ppm1.50 bw600 if450 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner2 mode1 fs0
GetDeviceParams
Init fs6000000 ppm1.50 bw1536 if1620 rf14200000 lna5 gr46 agc3 dec1/2 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner2 mode1 fs0
GetDeviceParams
Init fs8000000 ppm1.50 bw5000 if2048 rf14200000 lna5 gr46 agc3 dec1/2 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner2 mode1 fs0
GetDeviceParams
Init fs8000000 ppm1.50 bw8000 if0 rf14200000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Update tuner2 00020000 00000000
  fs8000000 ppm1.50 bw8000 if0 rf21000000 lna5 gr46 agc3 dec0/1 port0 notch110 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs2000000 ppm0.00 bw200 if0 rf7100000 lna4 gr39 agc0 dec0/1 port1 notch000 bias0
Update tuner1 00020000 00000000
  fs2000000 ppm0.00 bw200 if0 rf14200000 lna4 gr39 agc0 dec0/1 port1 notch000 bias0
Update tuner1 a0008002 00000000
  fs2000000 ppm1.50 bw200 if0 rf14200000 lna2 gr49 agc0 dec0/1 port1 notch011 bias0
Update tuner1 01000000 00000000
  fs2000000 ppm1.50 bw200 if0 rf14200000 lna2 gr49 agc3 dec0/1 port1 notch011 bias0
Uninit
Init fs2000000 ppm1.50 bw200 if0 rf14200000 lna2 gr49 agc3 dec1/8 port1 notch011 bias0
Uninit
Init fs8000000 ppm1.50 bw200 if0 rf14200000 lna2 gr49 agc3 dec0/1 port1 notch011 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs2000000 ppm1.50 bw600 if450 rf14200000 lna2 gr49 agc3 dec0/1 port1 notch011 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs6000000 ppm1.50 bw1536 if1620 rf14200000 lna2 gr49 agc3 dec1/2 port1 notch011 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs8000000 ppm1.50 bw5000 if2048 rf14200000 lna2 gr49 agc3 dec1/2 port1 notch011 bias0
Uninit
ReleaseDevice
GetDevices
SelectDevice tuner1 mode1 fs0
GetDeviceParams
Init fs8000000 ppm1.50 bw8000 if0 rf14200000 lna2 gr49 agc3 dec0/1 port1 notch011 bias0
Update tuner1 00020000 00000000
  fs8000000 ppm1.50 bw8000 if0 rf21000000 lna2 gr49 agc3 dec0/1 port1 notch011 bias0
Uninit
ReleaseDevice
)calls"
