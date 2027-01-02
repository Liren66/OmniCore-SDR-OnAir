# RFspace NetSDR, SDR-IP, CloudIQ

Receive only, over the network. It is written from the published "NetSDR Interface Specification" Rev. 1.05 and tested against a fake receiver on this
computer. It has not been tried on a real device. If it works for you, or does not, send us the log.

## Connect

Source list, **Add network radio…**, type **RFspace NetSDR / SDR-IP / CloudIQ**, the receiver's address. The control port is TCP 50000.

The samples come back over **UDP**. Allow OnAir SDR in the firewall. OnAir SDR listens on the same port number as the control port, or, if another program
has it, on any free one, which it tells the receiver. The receiver serves one program at a time.

## What it does

| Setting | Values |
|---|---|
| Sample rate | 32 ksps to 2 Msps (80 MHz / 4 / n). The menu lists some of them |
| Frequency | 10 kHz to 32 MHz, more with a down converter the receiver reports |
| Gain | the RF attenuator: 0, -10, -20 or -30 dB |
| Sample size | Auto: 24 bit up to 1.333 Msps, 16 bit above |
| Packet size | large, or small for links over the internet |
| A/D dither, A/D gain | on or off; 1.0 or 1.5 |

Lost UDP packets are counted and filled with silence. If the receiver goes quiet or the connection drops, it is opened again.
