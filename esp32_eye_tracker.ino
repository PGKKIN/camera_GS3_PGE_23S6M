/*
 * ESP32 Dual-Ring IR LED Controller
 * 
 * Hardware Connections:
 * - Pin 4  : Inner Ring IR LED (via MOSFET Driver)
 * - Pin 5  : Outer Ring IR LED (via MOSFET Driver)
 * - Pin 18 : Hardware Trigger Output (to GS3 Hirose Line 0 Input for future 100+ Hz mode)
 * 
 * Serial Commands (115200 baud):
 * - '1'   : Turn ON Inner Ring (Pin 4)
 * - '2'   : Turn ON Outer Ring (Pin 5)
 * - '0'   : Turn OFF all LEDs
 * - 'P:xxx' : Set PWM Brightness (0-255), e.g. P:128
 * - 'H:100' : Run Continuous 100Hz Hardware Trigger Sequence (Alternating Inner/Outer)
 * - 'S'   : Stop Hardware Trigger Sequence
 */

#define PIN_INNER_LED   4
#define PIN_OUTER_LED   5
#define PIN_CAM_TRIG    18

// PWM Setup (LEDC)
#define PWM_FREQ        50000  // 50 kHz high-frequency PWM to avoid camera exposure flicker
#define PWM_RES         8      // 8-bit resolution (0-255)
#define PWM_CH_INNER    0
#define PWM_CH_OUTER    1

uint8_t current_brightness = 128;
bool hardware_sequence_running = false;
uint32_t trigger_interval_us = 10000; // 10 ms for 100 Hz (10000 us)
uint32_t last_trigger_time = 0;
bool toggle_ring = false; // false = Inner, true = Outer

// Helper functions for PWM write compatible with ESP32 Core 2.x and 3.x
void writeInnerPWM(uint8_t val) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(PIN_INNER_LED, val);
#else
    ledcWrite(PWM_CH_INNER, val);
#endif
}

void writeOuterPWM(uint8_t val) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(PIN_OUTER_LED, val);
#else
    ledcWrite(PWM_CH_OUTER, val);
#endif
}

void setBrightness(uint8_t val) {
    current_brightness = val;
    Serial.printf("[ESP32] Brightness set to %d/255\n", current_brightness);
}

void turnInnerOn() {
    writeInnerPWM(current_brightness);
    writeOuterPWM(0);
}

void turnOuterOn() {
    writeInnerPWM(0);
    writeOuterPWM(current_brightness);
}

void turnAllOff() {
    writeInnerPWM(0);
    writeOuterPWM(0);
    digitalWrite(PIN_CAM_TRIG, LOW);
}

void sendTriggerPulse() {
    digitalWrite(PIN_CAM_TRIG, HIGH);
    delayMicroseconds(50); // 50 us pulse width
    digitalWrite(PIN_CAM_TRIG, LOW);
}

void setup() {
    Serial.begin(115200);
    Serial.println("\n--- ESP32 Eye Tracker Dual-Ring Controller Ready ---");

    pinMode(PIN_CAM_TRIG, OUTPUT);
    digitalWrite(PIN_CAM_TRIG, LOW);

    // Setup LEDC PWM Channels (Compatible with ESP32 Core v2.x and v3.x)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(PIN_INNER_LED, PWM_FREQ, PWM_RES);
    ledcAttach(PIN_OUTER_LED, PWM_FREQ, PWM_RES);
#else
    ledcSetup(PWM_CH_INNER, PWM_FREQ, PWM_RES);
    ledcSetup(PWM_CH_OUTER, PWM_FREQ, PWM_RES);
    ledcAttachPin(PIN_INNER_LED, PWM_CH_INNER);
    ledcAttachPin(PIN_OUTER_LED, PWM_CH_OUTER);
#endif

    turnAllOff();
}

void loop() {
    // 1. Process Serial Commands from PC
    if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        input.trim();

        if (input == "1") {
            hardware_sequence_running = false;
            turnInnerOn();
            Serial.println("[ESP32] Inner Ring ON");
        } 
        else if (input == "2") {
            hardware_sequence_running = false;
            turnOuterOn();
            Serial.println("[ESP32] Outer Ring ON");
        } 
        else if (input == "0" || input == "F") {
            hardware_sequence_running = false;
            turnAllOff();
            Serial.println("[ESP32] All LEDs OFF");
        } 
        else if (input.startsWith("P:")) {
            int val = input.substring(2).toInt();
            val = constrain(val, 0, 255);
            setBrightness(val);
        }
        else if (input.startsWith("H:")) {
            // Hardware sequence at specified Hz e.g. H:100
            int hz = input.substring(2).toInt();
            if (hz <= 0) hz = 100;
            trigger_interval_us = 1000000 / hz;
            hardware_sequence_running = true;
            toggle_ring = false;
            Serial.printf("[ESP32] Started Hardware Sequence at %d Hz (Interval %d us)\n", hz, trigger_interval_us);
        }
        else if (input == "S") {
            hardware_sequence_running = false;
            turnAllOff();
            Serial.println("[ESP32] Hardware Sequence Stopped");
        }
    }

    // 2. Continuous Hardware Trigger Loop (for 100+ Hz Mode)
    if (hardware_sequence_running) {
        uint32_t now = micros();
        if (now - last_trigger_time >= trigger_interval_us) {
            last_trigger_time = now;

            if (!toggle_ring) {
                // Inner Ring Frame
                turnInnerOn();
                sendTriggerPulse();
            } else {
                // Outer Ring Frame
                turnOuterOn();
                sendTriggerPulse();
            }
            toggle_ring = !toggle_ring;
        }
    }
}
