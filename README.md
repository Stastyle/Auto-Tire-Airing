# Auto Tire Airing: main unit

Firmware for an automatic tire inflator/deflator for off-road driving. Set a target
pressure with a knob, flip a switch, and the unit opens an inlet or an outlet valve in
timed bursts until the tire reaches the target. It works on its own, or under the control
of the [Bluetooth remote](https://github.com/Stastyle/ATA-Auto-Tire-Airing-Remote).

Runs on an Arduino Pro Micro with a 128x64 OLED display.

## How it works

1. **Set the target.** While the switch is off, the knob sets the target pressure
   (0-50 PSI). The display shows `SET` and the measured `TIRE` pressure side by side.
2. **Flip the switch.** The target is locked and the unit starts correcting:
   - It averages 200 sensor readings to get the tire pressure.
   - If the tire is off target, it opens the inlet valve (pressure too low) or the outlet
     valve (pressure too high) for one second per PSI of difference.
   - It closes both valves and measures again. Pressure is only measured with the valves
     closed.
3. **Done.** Corrections stop once the tire is within 1 PSI of the target. When the
   reading equals the target the display shows `DONE!` and the buzzer sounds.

Flipping the switch back stops the cycle at any point.

The top line of the display shows the state: `Ready!`, `Working UP!`, `Working DOWN!`,
`Measuring...`. Readings of 65 PSI and above are flagged with `ER`.

### With the remote

When the HC-05 reports an active link on its STATE pin, the unit shows `BT`, ignores its
own knob and switch, and follows the remote instead. The protocol is one byte at a time
over the serial link (9600 baud):

| Direction | Byte | Meaning |
|---|---|---|
| Remote to main | `0`-`50` | Target pressure in PSI, airing off |
| Remote to main | `100`-`150` | Target pressure + 100, airing on |
| Main to remote | `a` | Acknowledges a received target |
| Main to remote | `0`-`99` | Current tire pressure in PSI |
| Main to remote | `101`-`105` | State + 100: 1 airing up, 2 airing down, 3 finished, 4 measuring, 5 ready |

The main unit sends pressure and state every 20 ms.

## Hardware

| Part | Notes |
|---|---|
| Arduino Pro Micro (ATmega32U4) | Built as the PlatformIO `leonardo` board |
| SSD1306 OLED, 128x64, I2C | Address `0x3C` |
| Pressure transducer, 0.5-4.5 V output | 0-174 PSI (1.2 MPa) range |
| 2 solenoid valves | One lets air in, one lets air out |
| Potentiometer | Target pressure |
| Toggle switch | Start / stop |
| Buzzer | |
| HC-05 Bluetooth module | Only needed for the remote |

The valve outputs are logic-level signals. They need a relay or MOSFET driver between the
Arduino and the solenoids.

### Pins

| Pin | Function |
|---|---|
| 16 | Inlet valve (add air) |
| 10 | Outlet valve (release air) |
| A0 | Pressure sensor signal |
| 4 | Pressure sensor supply (held HIGH) |
| A1 | Potentiometer wiper |
| 8, 6 | Potentiometer supply: HIGH and LOW |
| 7 | Airing switch (reads LOW when on) |
| 17 | Buzzer |
| 5 | HC-05 STATE |
| RX / TX (`Serial1`) | HC-05 data |
| SDA / SCL | OLED |

## Build and flash

The project uses [PlatformIO](https://platformio.org/). The Adafruit GFX and SSD1306
libraries are downloaded automatically.

```
pio run -t upload
```

The unit prints its readings to the USB serial port every 2 seconds (9600 baud), which
helps when calibrating the sensor.

## Bluetooth pairing

The link is a plain serial bridge between two HC-05 modules that were paired with each
other beforehand using AT commands (one master, one slave). This firmware does not
configure the modules. The addresses used in the original build are noted at the top of
each unit's source file.

## Related

- [ATA-Auto-Tire-Airing-Remote](https://github.com/Stastyle/ATA-Auto-Tire-Airing-Remote):
  the handheld remote.
