## ESP32-C3 Super Mini pins

Pins are silkscreened on the board. Left/right orientation varies between diagrams, so go by the labels.

| Pin | Notes |
|---|---|
| 5V, GND, 3V3 | Power (5V is USB VBUS or external 5V in) |
| GPIO0-3 | ADC-capable, free |
| GPIO4 | Fan PWM |
| GPIO5 | Fan tach |
| GPIO6 | Power button |
| GPIO7 | Speed button |
| GPIO8 | Onboard LED (active low), default I2C SDA, strapping pin |
| GPIO9 | BOOT button, default I2C SCL, strapping pin |
| GPIO10 | General use |
| GPIO20 / 21 | UART RX / TX |

GPIO2, 8 and 9 are strapping pins, so avoid them for the fan. GPIO18/19 (native USB) aren't broken out.

## Wiring

```
12V +  ---------- fan pin 2 (+12V)
12V -  ---------- fan pin 1 (GND) ---------- ESP32 GND
GPIO5  ---------- fan pin 3 (Tach) ---- 10k ---- 3V3
GPIO4  -- 330Ω-1k -- fan pin 4 (PWM)
GPIO6  ---------- power button ---------- GND
GPIO7  ---------- speed button ---------- GND
```

| Fan pin | Connects to |
|---|---|
| 1 GND | 12V supply GND **and** ESP32 GND (common ground) |
| 2 +12V | External 12V supply |
| 3 Tach | GPIO5, with a 10k pull-up to 3V3 |
| 4 PWM | GPIO4, through a ~330Ω-1k series resistor |

| Button | Connects to |
|---|---|
| Power | One side to GPIO6, the other side to GND |
| Speed | One pin from pair A to GPIO7, one pin from pair B to GND |

Both buttons are momentary and use the ESP32's internal pull-up, so no extra resistor is needed. A press reads low. The sketch debounces each one for 50 ms.

The speed button has 4 pins: two pairs that are always connected to each other. Pressing the button connects one pair to the other. Put GPIO7 on one pair and GND on the other pair. Two pins that already beep on a continuity check are the same pair, and wiring both of those to GPIO7 and GND holds the pin low all the time.

## Controls

The sketch is `fan_display/fan_display.ino`. It boots with the fan off, in mode 1.

| Control | Action |
|---|---|
| Power button | Toggles the fan on and off |
| Speed button | One step per press: 1, 2, 3, 4, 5, then 1 again. Hold and bounce do not skip ahead. |

| Mode | Duty |
|---|---|
| 1 | ~20% (51/255) |
| 2 | ~40% (102/255) |
| 3 | ~60% (153/255) |
| 4 | ~80% (204/255) |
| 5 | 100% (255/255) |

Mode 1 starts at about 20% so the fan can spin. Changing mode while the fan is off stores the new mode and applies it the next time the fan is turned on. The log prints the mode and duty on each press, and once a second prints mode, on/off, duty, and RPM.

## Parts needed

- **12V supply** (barrel jack or wall adapter). Don't power the fan from the ESP32's 5V pin, and never put 12V on any GPIO.
- **10k resistor** for the tach pull-up to **3.3V** (never 12V). The tach line is open-collector.
- **330Ω-1k resistor** in series on PWM (optional, just protection).
- **100nF capacitor** across fan +12V/GND (optional, cuts noise).
- **2 momentary buttons**, one for power and one for speed. Each connects its GPIO to GND.
- **12V to 5V buck module** (e.g. Mini-360) if you want one supply to power everything. Feed it into the 5V pin, and don't have USB and the 5V pin connected at the same time unless you add a Schottky diode.

The ESP32's 3.3V PWM drives the fan's PWM input directly, so no level shifter is needed.

## Serial monitor

The USB jack on the C3 Super Mini is the chip's USB-Serial/JTAG port. It is not connected to GPIO20/21. The ESP32C3 Dev Module board leaves **USB CDC On Boot** disabled, so `Serial` writes to GPIO21 and the Serial Monitor stays blank.

The sketch writes to the USB port itself, so logs show up after you upload this version. In the Arduino IDE:

1. Board: **ESP32C3 Dev Module**
2. **USB CDC On Boot: Enabled** (still worth setting; then `Serial` and the USB port are the same)
3. Serial Monitor baud: **115200**
4. After upload, open the monitor again. If the port disappeared, pick the new COM port.

You should see `fan_display ready` at boot, a line on every button press, and a status line once a second. Press reset with the monitor already open if you miss the boot line.

On core 2.x, use `ledcSetup()` and `ledcAttachPin()` instead of `ledcAttach()`.
