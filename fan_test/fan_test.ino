// ESP32-C3 Super Mini fan test (Arduino-ESP32 core 3.x)
// PWM: GPIO4 at 25 kHz, 8-bit. Tach: GPIO5, falling edge, 2 pulses/rev.
// Power button: GPIO6 to GND. Speed button: GPIO7 to GND. Both use the internal pull-up.
// Boot is off, mode 1. Each speed press steps 1,2,3,4,5, then back to 1.
// On core 2.x, use ledcSetup() and ledcAttachPin() instead of ledcAttach().

// The C3 Super Mini USB port is the USB-Serial/JTAG peripheral. With
// "USB CDC On Boot" left at its default (Disabled), Serial is UART0 on
// GPIO21 and nothing shows in the Serial Monitor. Use the USB port directly.
#if ARDUINO_USB_CDC_ON_BOOT
#define Monitor Serial
#else
HWCDC UsbLog;
#define Monitor UsbLog
#endif

const int PWM_PIN   = 4;
const int TACH_PIN  = 5;
const int POWER_PIN = 6;
const int SPEED_PIN = 7;

// Modes 1..5: about 20, 40, 60, 80, 100%. Floor is 20% so the fan can start.
const uint8_t SPEED_DUTY[] = {51, 102, 153, 204, 255};
const uint8_t SPEED_COUNT = 5;
const uint32_t DEBOUNCE_MS = 50;

volatile uint32_t pulses = 0;
bool fanOn = false;
uint8_t speedMode = 1;

struct Button {
  int pin;
  int raw;
  int stable;
  uint32_t changedAt;
};

Button powerButton = {POWER_PIN, HIGH, HIGH, 0};
Button speedButton = {SPEED_PIN, HIGH, HIGH, 0};

void IRAM_ATTR tachISR() { pulses++; }

uint8_t currentDuty() {
  if (speedMode < 1 || speedMode > SPEED_COUNT) {
    speedMode = 1;
  }
  return fanOn ? SPEED_DUTY[speedMode - 1] : 0;
}

void applySpeed() {
  ledcWrite(PWM_PIN, currentDuty());
}

// One step per press: 1 -> 2 -> 3 -> 4 -> 5 -> 1. Any out-of-range value
// falls back onto that same cycle instead of getting stuck.
void nextSpeed() {
  if (speedMode >= 1 && speedMode < SPEED_COUNT) {
    speedMode++;
  } else {
    speedMode = 1;
  }
}

// Counts a press only after the pin has stayed low for DEBOUNCE_MS.
// It cannot count again until the pin has stayed high for DEBOUNCE_MS.
bool buttonPressed(Button &button, uint32_t now) {
  int reading = digitalRead(button.pin);
  if (reading != button.raw) {
    button.raw = reading;
    button.changedAt = now;
  }
  if (reading == button.stable || (now - button.changedAt) < DEBOUNCE_MS) {
    return false;
  }
  button.stable = reading;
  return reading == LOW;
}

void setup() {
  Monitor.begin(115200);
  Monitor.setTxTimeoutMs(10);

  ledcAttach(PWM_PIN, 25000, 8);        // 25 kHz, 8-bit
  pinMode(TACH_PIN, INPUT_PULLUP);      // external 10k still recommended
  attachInterrupt(TACH_PIN, tachISR, FALLING);
  pinMode(POWER_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT_PULLUP);
  applySpeed();

  uint32_t started = millis();
  while (!Monitor && millis() - started < 2000) {
    delay(10);
  }
  Monitor.println("fan_test ready  off  mode 1/5");
}

void loop() {
  static uint32_t lastReport = 0;
  uint32_t now = millis();

  if (buttonPressed(powerButton, now)) {
    fanOn = !fanOn;
    applySpeed();
    Monitor.printf("%s  mode %u/5  duty %u\n",
                   fanOn ? "on" : "off", speedMode, currentDuty());
  }

  if (buttonPressed(speedButton, now)) {
    nextSpeed();
    applySpeed();
    Monitor.printf("mode %u/5  duty %u%s\n",
                   speedMode, currentDuty(), fanOn ? "" : "  (off)");
  }

  if (now - lastReport >= 1000) {
    lastReport = now;
    noInterrupts();
    uint32_t p = pulses;
    pulses = 0;
    interrupts();
    Monitor.printf("mode %u/5  %s  duty %u  RPM %u  power=%s  speed=%s\n",
                   speedMode,
                   fanOn ? "on" : "off",
                   currentDuty(),
                   p * 30,
                   digitalRead(POWER_PIN) == LOW ? "LOW" : "HIGH",
                   digitalRead(SPEED_PIN) == LOW ? "LOW" : "HIGH");
  }
}
