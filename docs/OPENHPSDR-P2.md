# ANAN / OpenHPSDR Protocol 2 radios

Radios that speak the openHPSDR "Ethernet Protocol V2": ANAN-7000DLE, ANAN-8000DLE, ANAN G2 (Saturn), ANAN-100/200 with Protocol 2 firmware.
Add one under Network radios, type "ANAN / OpenHPSDR (Protocol 2)": Search finds it on your networks, or type its address (UDP port 1024).

## What works
- Discovery (broadcast or by address), with the board name, MAC and firmware shown. A radio streaming to another program is reported as in use.
- One receiver (DDC0) at the tuned frequency, 48, 96, 192, 384, 768 or 1536 ksps, 24-bit samples, up to 61.44 MHz.
- The gain control is the step attenuator of ADC0 (0 to -31 dB; 0 is full sensitivity).
- The antenna and filter relays of the radio: antenna socket 1 to 3, and the band filter for the frequency (none when the view covers two bands).
- Lost network packets (sequence gaps) are counted and reported in plain words; ADC overload and a silent radio (3 s) are reported too, and the receiver reopens.

## Not done
- Transmit: nothing is sent to the radio's transmit side, PTT is only read.
- A second DDC, the RX2 input, the 10 MHz reference.

## Untested on real hardware
Written from the public specification and checked only against a fake radio (tests/net/test_hpsdr2.cpp). The packet byte positions (general
packet ports and the phase-word bit, DDC specific, high priority) are from the specification and open programs and have not met a real radio.
If the radio does not answer or no samples arrive, please send the diagnostic codes 481917 to 481966 from the log.

The first real ANAN-7000DLE (issue #939) was found but sent no samples: the client told the radio to use its own temporary ports and listened
on other sockets, while the radio sends everything back to the port the client's packets come from. Since 5.4 the General packet keeps the
radio's default ports, one socket sends and receives, and the packets are told apart by the radio port they come from (1035 samples, 1025
status), as open Protocol 2 programs do. The fake radio in the test now answers the same way.

With that, samples came in but held only the converter's own noise: the relays of the filter board were never switched, so the receiver was
connected to nothing. Since 5.9 byte 59 of the General packet turns the board on and bytes 1432 to 1435 of the high priority packet select the
antenna and the receive filter. The bits and the band edges are from Appendix D of the Ethernet Protocol document, version 4.4.

## Where the packet layouts come from

Checked against piHPSDR's Protocol 2 sources (new_protocol.c, new_discovery.c; facts only, no code taken): discovery request byte 4 = 2; reply status at byte 4, MAC 5-10, board at 11, protocol version at 12, firmware at 13; General packet byte 37 bit 3 = frequencies are phase words; DDC specific: ADC count at byte 4, DDC enable mask from byte 7, then per DDC six bytes from byte 17 + 6n (ADC, rate in kHz as 16 bits, two reserved, bits per sample at 22 + 6n); high priority: run bit at byte 4, DDC phase words at 9 + 4n, ADC0 step attenuator at byte 1443; I/Q packet: sequence 0-3, timestamp 4-11, bits per sample 12-13, samples per frame 14-15, samples from byte 16. Fixed ports: 1024 General, 1025 DDC specific, 1026 DUC specific, 1027 high priority from the PC, 1028 audio, 1029 DUC I/Q; to the PC 1025 status, 1026 mic, 1035+n DDC I/Q. On Windows discovery is also sent to each interface's directed broadcast address.
