# RC Plane V-Tail Flight Controller using ESP32-C3 Super Mini & ELRS

A simple flight controller firmware for **V-tail** RC planes, built on the **ESP32-C3 Super Mini** and an **ExpressLRS (ELRS)** receiver using the **CRSF** protocol. The firmware reads channels from the receiver, mixes pitch and yaw into the two V-tail servos, drives the ailerons and ESC, and includes arming and failsafe logic.

> This firmware does **not** use a gyro or stabilization. All control surfaces follow the sticks directly (manual mode) with mixing, filtering, and safety features.

---

## Features

- **CRSF parser** on UART1 (420000 baud) with CRC8 check, compatible with ELRS receivers (e.g. RadioMaster RP2).
- **V-tail mixing**: pitch + yaw combined into the left and right V-tail servos.
- **Asymmetric pitch gain**: separate gains for climb (stick pulled back) and dive (stick pushed forward).
- **Two independent ailerons**, each with its own reverse setting.
- **Safe arming**:
  - The ARM switch must be seen OFF before arming is allowed.
  - Throttle must be low to arm.
  - The motor cannot spin while disarmed.
- **Failsafe**: if no valid packet arrives for 500 ms, the motor is cut and all control surfaces return to center. When the signal returns, the system goes to DISARMED and must be deliberately re-armed.
- **Anti-jitter**: stick deadband, low-pass filter, and hysteresis on servo outputs.
- **V-tail trim** and **per-servo reversing** via `#define`.

---

## Hardware

| Component | Notes |
|---|---|
| Microcontroller | ESP32-C3 Super Mini |
| Receiver | ELRS with CRSF output (e.g. RadioMaster RP2) |
| Servos | 2× aileron, 2× V-tail |
| ESC | Standard brushless ESC (PWM 1000–2000 µs) |
| Power | 5 V BEC from the ESC for servos, receiver, and ESP32-C3 |

### Wiring

| ESP32-C3 GPIO | Connects to |
|---|---|
| GPIO 20 (RX) | ELRS receiver TX |
| GPIO 21 (TX) | ELRS receiver RX (optional, telemetry not used yet) |
| GPIO 0 | ESC signal |
| GPIO 1 | Left aileron servo |
| GPIO 2 | Right V-tail servo |
| GPIO 3 | Left V-tail servo |
| GPIO 4 | Right aileron servo |
| 5V | 5V from BEC (also to receiver & servos) |
| GND | Common ground (ESC, servos, receiver) |

**Notes:**
- Make sure **all grounds are tied together**.
- Do not power the servos from the ESP32-C3's 3.3V pin. Use a strong BEC (≥ 3 A recommended for 4 servos).
- **GPIO 2 is a strapping pin** on the ESP32-C3. It is usually fine for a servo, but if the board fails to boot with the servo connected, try disconnecting the GPIO 2 servo signal at power-up or move it to another pin.

---

## Channel Mapping

Channel order is **AETR** (ELRS/EdgeTX default):

| Channel | Function |
|---|---|
| CH1 | Roll (Aileron) |
| CH2 | Pitch (Elevator) |
| CH3 | Throttle |
| CH4 | Yaw (Rudder) |
| CH5 (AUX1) | ARM switch (active when > 1700 µs) |
| CH6 (AUX2) | Mode (not used yet) |

Raw CRSF values (172–1811) are converted to 1000–2000 µs.

---

## How the Mixing Works

### Ailerons
```
roll offset   = roll - 1500 (with deadband)
left aileron  = 1500 ± offset   (direction set by AIL_L_REVERSE)
right aileron = 1500 ± offset   (direction set by AIL_R_REVERSE)
```

### V-Tail
```
pitch = (pitch - 1500) × gain     // climb gain if < 0, dive gain if > 0
yaw   = (yaw - 1500)

left V-tail  = pitch + yaw
right V-tail = pitch - yaw
```
The result is limited to ±500 µs, each servo is reversed if needed, then trim is added.

> With `PITCH_CLIMB_GAIN 1.25`, the V-tail servos reach full travel before the pitch stick is fully pulled back (at about 80% stick). This is intentional, to give more climb authority.

---

## Configuration

All settings are at the top of `VTailController.ino`.

### Servo direction
```cpp
#define AIL_L_REVERSE       true
#define AIL_R_REVERSE       true
#define VTAIL_L_REVERSE     true
#define VTAIL_R_REVERSE     false
#define VTAIL_PITCH_REVERSE false   // reverse pitch on both V-tail servos
#define VTAIL_YAW_REVERSE   false   // reverse yaw on both V-tail servos
```

### Pitch gain
```cpp
#define PITCH_CLIMB_GAIN 1.25f   // stick pulled back (climb)
#define PITCH_DIVE_GAIN  0.85f   // stick pushed forward (dive)
```

### V-tail trim (µs)
```cpp
#define VTAIL_L_TRIM 0
#define VTAIL_R_TRIM 0
```

### Anti-jitter
```cpp
#define STICK_DEADBAND     15     // deadband around stick center (µs)
#define OUTPUT_HYSTERESIS  4      // servo updates only when change ≥ this value
#define INPUT_FILTER_ALPHA 0.3f   // 0.1 = very smooth, 1.0 = no filter
```

### Safety
```cpp
#define FAILSAFE_TIMEOUT_MS   500
#define ARM_CHANNEL_THRESHOLD 1700
```

---

## Installation

1. Install the **Arduino IDE** and the **ESP32 board package** (Espressif).
2. Install the **ESP32Servo** library from the Library Manager.
3. Board settings:
   - Board: **ESP32C3 Dev Module**
   - USB CDC On Boot: **Enabled**
4. Open `VTailController.ino` and upload.

### ELRS receiver setup
- Make sure the receiver outputs the **CRSF** protocol (ELRS default).
- Receiver serial baud rate: **420000**.
- Bind the receiver to your radio as usual.

---

## Arming Procedure

1. Turn on the radio first, then the plane.
2. Make sure the **ARM switch (CH5) is OFF** at power-up.
3. Move the **throttle fully down** (≤ 1050 µs).
4. Flip the **ARM switch ON**. The motor is now active.
5. Flip the ARM switch OFF to disarm. The motor stops immediately.

If the ARM switch is already ON at power-up, the system **will not arm**. Turn the switch OFF, then ON again.

### State machine

```
BOOT ──(first packet)──► DISARMED ──(switch ON + throttle low)──► ARMING_CHECK ──► ARMED
                             ▲                                                      │
                             └─────────────────(switch OFF)─────────────────────────┘

Any state ──(no signal > 500 ms)──► FAILSAFE ──(signal returns)──► DISARMED
```

---

## Failsafe Behavior

When the signal is lost for more than 500 ms:
- ESC → 1000 µs (motor off)
- Ailerons → center (1500 µs)
- V-tail → center + trim

When the signal returns, the plane **stays disarmed**. The ARM switch must be turned OFF and back ON (with throttle low) to re-arm.

> It is also recommended to set the ELRS receiver failsafe to **"No Pulses"** so this firmware's failsafe takes effect.

---

## Pre-Flight Checklist

- [ ] Remove the propeller when bench testing.
- [ ] Check aileron direction: right stick → right aileron up, left aileron down.
- [ ] Check pitch: stick pulled back → both V-tail surfaces go up.
- [ ] Check yaw: right stick → both V-tail surfaces deflect right (left up, right down, viewed from behind).
- [ ] Check failsafe: turn off the radio, the motor must stop and surfaces must return to center.
- [ ] Check arming: the motor must not start unless the throttle is low.
- [ ] Calibrate the ESC per its instructions if needed.

If any direction is reversed, change the matching `*_REVERSE` setting.

---

## Notes

- Channel 6 (Mode) is mapped but not used yet.
- Telemetry back to the radio is not implemented (TX pin is optional).
- Only the first 8 channels are decoded.

---

## License

This project is released into the public domain under [CC0 1.0 Universal](LICENSE). You can copy, modify, distribute, and use it for any purpose, including commercial use, without asking permission or giving credit.

This software is provided "as is", without warranty of any kind. Use at your own risk, and always put safety first when flying RC aircraft.
