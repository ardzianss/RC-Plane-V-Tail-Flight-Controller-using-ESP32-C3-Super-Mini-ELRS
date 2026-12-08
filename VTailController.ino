#include <Arduino.h>
#include <ESP32Servo.h>

// ==========================================
// 1. CONFIGURATION & CONSTANTS
// ==========================================
#define CRSF_BAUD 420000
#define CRSF_RX_PIN 20  // Connected to RadioMaster RP2 TX
#define CRSF_TX_PIN 21  // Connected to RadioMaster RP2 RX (optional)

// PWM Output Pins
#define PIN_ESC       0
#define PIN_AIL_LEFT  1
#define PIN_VTAIL_R   2
#define PIN_VTAIL_L   3
#define PIN_AIL_RIGHT 4

// PWM Timings (Microseconds)
#define PWM_MIN 1000
#define PWM_MID 1500
#define PWM_MAX 2000

// Channel Mappings (1-Indexed)
#define CH_ROLL     1
#define CH_PITCH    2
#define CH_THROTTLE 3
#define CH_YAW      4
#define CH_ARM      5
#define CH_MODE     6

// Safety & Failsafe
#define FAILSAFE_TIMEOUT_MS 500
#define ARM_CHANNEL_THRESHOLD 1700

// Servo direction
#define AIL_L_REVERSE       true   // Reverse left aileron servo
#define AIL_R_REVERSE       true   // Reverse right aileron servo
#define VTAIL_L_REVERSE     true   // Reverse left V-tail servo
#define VTAIL_R_REVERSE     false  // Reverse right V-tail servo
#define VTAIL_PITCH_REVERSE false  // Reverse pitch direction on both servos
#define VTAIL_YAW_REVERSE   false  // Reverse yaw direction on both servos

// Pitch gain (depends on stick direction)
// Climb = stick pulled back   (channel value < 1500)
// Dive  = stick pushed forward (channel value > 1500)
#define PITCH_CLIMB_GAIN 1.25f
#define PITCH_DIVE_GAIN  0.85f

// V-tail neutral trim (us), positive or negative as needed
#define VTAIL_L_TRIM 0
#define VTAIL_R_TRIM 0

// Anti-jitter
#define STICK_DEADBAND     15     // Stick deadband around center (us)
#define OUTPUT_HYSTERESIS  4      // Servo is updated only if change >= this value (us)
#define INPUT_FILTER_ALPHA 0.3f   // Stick filter (0.1 = very smooth, 1.0 = no filter)

// CRSF Protocol Definitions
#define CRSF_SYNC_BYTE 0xC8
#define CRSF_FRAMETYPE_RC_CHANNELS_PACKED 0x16
#define CRSF_RC_FRAME_LENGTH 24  // type(1) + payload(22) + crc(1)

// ==========================================
// 2. SAFETY & STATE MACHINE CLASS
// ==========================================
enum SystemState {
    STATE_BOOT,
    STATE_DISARMED,
    STATE_ARMING_CHECK,
    STATE_ARMED,
    STATE_FAILSAFE
};

class SafetyState {
private:
    SystemState currentState;
    unsigned long lastValidPacketTime;
    bool armSwitchSeenLow;  // ARM switch must be seen OFF before arming is allowed

public:
    SafetyState() {
        currentState = STATE_BOOT;
        lastValidPacketTime = 0;
        armSwitchSeenLow = false;
    }

    void begin() {
        lastValidPacketTime = millis();
    }

    void update(bool packetReceived, bool armSwitchHigh, bool throttleLow) {
        unsigned long now = millis();

        if (packetReceived) {
            lastValidPacketTime = now;
            if (!armSwitchHigh) armSwitchSeenLow = true;
            if (currentState == STATE_FAILSAFE) {
                currentState = STATE_DISARMED; // Must be deliberately re-armed after failsafe
            }
        } else if (now - lastValidPacketTime > FAILSAFE_TIMEOUT_MS) {
            currentState = STATE_FAILSAFE;
            armSwitchSeenLow = false;
            return;
        }

        switch (currentState) {
            case STATE_BOOT:
                if (packetReceived) currentState = STATE_DISARMED;
                break;

            case STATE_DISARMED:
                if (armSwitchHigh && throttleLow && armSwitchSeenLow) {
                    currentState = STATE_ARMING_CHECK;
                }
                break;

            case STATE_ARMING_CHECK:
                if (armSwitchHigh && throttleLow) {
                    currentState = STATE_ARMED;
                    armSwitchSeenLow = false;
                } else {
                    currentState = STATE_DISARMED;
                }
                break;

            case STATE_ARMED:
                if (!armSwitchHigh) {
                    currentState = STATE_DISARMED;
                }
                break;

            case STATE_FAILSAFE:
                break;
        }
    }

    SystemState getState() const { return currentState; }
    bool isArmed() const { return currentState == STATE_ARMED; }
};

// ==========================================
// 3. CRSF PARSER CLASS
// ==========================================
class CRSFParser {
private:
    uint8_t buffer[64];
    uint8_t bufferIndex;
    uint16_t channels[16];
    bool freshData;

    uint8_t calcCRC8(const uint8_t *ptr, uint8_t len) {
        uint8_t crc = 0;
        while (len--) {
            crc ^= *ptr++;
            for (uint8_t i = 0; i < 8; i++) {
                crc = crc & 0x80 ? (crc << 1) ^ 0xD5 : (crc << 1);
            }
        }
        return crc;
    }

public:
    CRSFParser() {
        bufferIndex = 0;
        freshData = false;
        for (int i = 0; i < 16; i++) channels[i] = 1500;
    }

    void begin() {
        // UART1 mapped to GPIO 20 & 21 (avoids conflict with Serial/USB-CDC)
        Serial1.setRxBufferSize(256);
        Serial1.begin(CRSF_BAUD, SERIAL_8N1, CRSF_RX_PIN, CRSF_TX_PIN);
    }

    bool parse() {
        freshData = false;
        while (Serial1.available()) {
            uint8_t b = Serial1.read();

            if (bufferIndex == 0 && b != CRSF_SYNC_BYTE) continue;

            buffer[bufferIndex++] = b;

            if (bufferIndex >= 2) {
                uint8_t payloadLength = buffer[1];
                if (payloadLength > 60 || payloadLength < 4) {
                    bufferIndex = 0;
                    continue;
                }
                if (bufferIndex == payloadLength + 2) {
                    uint8_t receivedCrc = buffer[bufferIndex - 1];
                    uint8_t calculatedCrc = calcCRC8(&buffer[2], payloadLength - 1);

                    if (receivedCrc == calculatedCrc &&
                        buffer[2] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED &&
                        payloadLength == CRSF_RC_FRAME_LENGTH) {

                        uint8_t *p = &buffer[3];
                        channels[0]  = ((p[0] | (p[1] << 8)) & 0x07FF);
                        channels[1]  = (((p[1] >> 3) | (p[2] << 5)) & 0x07FF);
                        channels[2]  = (((p[2] >> 6) | (p[3] << 2) | (p[4] << 10)) & 0x07FF);
                        channels[3]  = (((p[4] >> 1) | (p[5] << 7)) & 0x07FF);
                        channels[4]  = (((p[5] >> 4) | (p[6] << 4)) & 0x07FF);
                        channels[5]  = (((p[6] >> 7) | (p[7] << 1) | (p[8] << 9)) & 0x07FF);
                        channels[6]  = (((p[8] >> 2) | (p[9] << 6)) & 0x07FF);
                        channels[7]  = (((p[9] >> 5) | (p[10] << 3)) & 0x07FF);

                        // Map ELRS raw (172-1811) to standard microseconds (1000-2000)
                        for (int i = 0; i < 8; i++) {
                            channels[i] = map(channels[i], 172, 1811, 1000, 2000);
                            channels[i] = constrain(channels[i], 1000, 2000);
                        }
                        freshData = true;
                    }
                    bufferIndex = 0;
                }
            }
        }
        return freshData;
    }

    uint16_t getChannel(uint8_t ch) {
        if (ch < 1 || ch > 16) return 1500;
        return channels[ch - 1];
    }
};

// ==========================================
// 4. CONTROL MIXER CLASS
// ==========================================
class ControlMixer {
private:
    // Ignore small movements around stick center
    int applyDeadband(int offset) {
        return (abs(offset) < STICK_DEADBAND) ? 0 : offset;
    }

public:
    void computeMix(int roll, int pitch, int throttle, int yaw,
                    int &outEsc, int &outAilL, int &outAilR, int &outVTailL, int &outVTailR, bool armed) {

        // Throttle safety cutoff
        if (!armed) {
            outEsc = PWM_MIN;
        } else {
            outEsc = constrain(throttle, PWM_MIN, PWM_MAX);
        }

        // Aileron Mixing (Roll)
        // Physical direction of each servo is set via AIL_L_REVERSE / AIL_R_REVERSE
        int rollOffset = applyDeadband(roll - PWM_MID);
        int ailL = AIL_L_REVERSE ? -rollOffset : rollOffset;
        int ailR = AIL_R_REVERSE ? -rollOffset : rollOffset;
        outAilL = constrain(PWM_MID + ailL, PWM_MIN, PWM_MAX);
        outAilR = constrain(PWM_MID + ailR, PWM_MIN, PWM_MAX);

        // V-Tail Mixing (Pitch & Yaw)
        int pitchOffset = applyDeadband(pitch - PWM_MID);
        int yawOffset = applyDeadband(yaw - PWM_MID);

        // Different pitch gain for climb (stick pulled) and dive (stick pushed)
        if (pitchOffset < 0) {
            pitchOffset = (int)(pitchOffset * PITCH_CLIMB_GAIN);
        } else {
            pitchOffset = (int)(pitchOffset * PITCH_DIVE_GAIN);
        }

        if (VTAIL_PITCH_REVERSE) pitchOffset = -pitchOffset;
        if (VTAIL_YAW_REVERSE)   yawOffset = -yawOffset;

        int vLeft  = pitchOffset + yawOffset;
        int vRight = pitchOffset - yawOffset;

        int maxLimit = 500;
        if (abs(vLeft) > maxLimit)   vLeft = (vLeft > 0) ? maxLimit : -maxLimit;
        if (abs(vRight) > maxLimit)  vRight = (vRight > 0) ? maxLimit : -maxLimit;

        if (VTAIL_L_REVERSE) vLeft = -vLeft;
        if (VTAIL_R_REVERSE) vRight = -vRight;

        outVTailL = constrain(PWM_MID + vLeft, PWM_MIN, PWM_MAX);
        outVTailR = constrain(PWM_MID + vRight, PWM_MIN, PWM_MAX);
    }
};

// ==========================================
// 5. GLOBAL INSTANCES & SETUP / LOOP
// ==========================================
CRSFParser crsf;
SafetyState safety;
ControlMixer mixer;

Servo escServo;
Servo ailLeftServo;
Servo ailRightServo;
Servo vtailLServo;
Servo vtailRServo;

int lastAilL = PWM_MID, lastAilR = PWM_MID, lastVTailL = PWM_MID, lastVTailR = PWM_MID;

// Stick values after filtering (low-pass)
float filtRoll = PWM_MID, filtPitch = PWM_MID, filtYaw = PWM_MID;

// Write to servo only if the change is large enough (anti-jitter),
// or when reaching center/endpoint so the final position stays precise
void writeServo(Servo &s, int &last, int val) {
    if (abs(val - last) >= OUTPUT_HYSTERESIS ||
        (val != last && (val == PWM_MID || val == PWM_MIN || val == PWM_MAX))) {
        s.writeMicroseconds(val);
        last = val;
    }
}

void setup() {
    // Initialize CRSF communication on UART1 (GPIO 20 & 21)
    crsf.begin();
    safety.begin();

    // Allocate PWM timers for ESP32Servo
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);

    // All outputs at 50 Hz
    escServo.setPeriodHertz(50);
    ailLeftServo.setPeriodHertz(50);
    ailRightServo.setPeriodHertz(50);
    vtailLServo.setPeriodHertz(50);
    vtailRServo.setPeriodHertz(50);

    // Attach actuator pins
    escServo.attach(PIN_ESC, 1000, 2000);
    ailLeftServo.attach(PIN_AIL_LEFT, 1000, 2000);
    ailRightServo.attach(PIN_AIL_RIGHT, 1000, 2000);
    vtailLServo.attach(PIN_VTAIL_L, 1000, 2000);
    vtailRServo.attach(PIN_VTAIL_R, 1000, 2000);

    // Set initial safe position (minimum throttle, neutral controls)
    escServo.writeMicroseconds(PWM_MIN);
    ailLeftServo.writeMicroseconds(PWM_MID);
    ailRightServo.writeMicroseconds(PWM_MID);
    vtailLServo.writeMicroseconds(PWM_MID + VTAIL_L_TRIM);
    vtailRServo.writeMicroseconds(PWM_MID + VTAIL_R_TRIM);
    lastVTailL = PWM_MID + VTAIL_L_TRIM;
    lastVTailR = PWM_MID + VTAIL_R_TRIM;
}

void loop() {
    bool packetValid = crsf.parse();

    int roll = crsf.getChannel(CH_ROLL);
    int pitch = crsf.getChannel(CH_PITCH);
    int throttle = crsf.getChannel(CH_THROTTLE);
    int yaw = crsf.getChannel(CH_YAW);
    int armVal = crsf.getChannel(CH_ARM);

    // Low-pass stick filter, updated only when a new packet arrives
    if (packetValid) {
        filtRoll  += (roll  - filtRoll)  * INPUT_FILTER_ALPHA;
        filtPitch += (pitch - filtPitch) * INPUT_FILTER_ALPHA;
        filtYaw   += (yaw   - filtYaw)   * INPUT_FILTER_ALPHA;
    }

    bool armSwitchHigh = (armVal > ARM_CHANNEL_THRESHOLD);
    bool throttleLow = (throttle <= (PWM_MIN + 50));

    // Update safety logic (Failsafe & Arming State Machine)
    safety.update(packetValid, armSwitchHigh, throttleLow);

    int outEsc, outAilL, outAilR, outVTailL, outVTailR;

    if (safety.getState() == STATE_FAILSAFE) {
        // Failsafe active: cut motor and center control surfaces
        outEsc = PWM_MIN;
        outAilL = PWM_MID;
        outAilR = PWM_MID;
        outVTailL = PWM_MID;
        outVTailR = PWM_MID;
    } else {
        // Compute normal control mixing (sticks use filtered values, throttle is direct)
        mixer.computeMix((int)(filtRoll + 0.5f), (int)(filtPitch + 0.5f), throttle, (int)(filtYaw + 0.5f),
                         outEsc, outAilL, outAilR, outVTailL, outVTailR, safety.isArmed());
    }

    // V-tail neutral trim (also applied during failsafe)
    outVTailL = constrain(outVTailL + VTAIL_L_TRIM, PWM_MIN, PWM_MAX);
    outVTailR = constrain(outVTailR + VTAIL_R_TRIM, PWM_MIN, PWM_MAX);

    // ESC is always written directly (no filter) for safety
    escServo.writeMicroseconds(outEsc);

    // Servos with anti-jitter filter
    writeServo(ailLeftServo, lastAilL, outAilL);
    writeServo(ailRightServo, lastAilR, outAilR);
    writeServo(vtailLServo, lastVTailL, outVTailL);
    writeServo(vtailRServo, lastVTailR, outVTailR);
}