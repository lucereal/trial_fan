// ESP32-C3 Super Mini fan + SHT31 sensor + HT16K33 4-digit display
// (Arduino-ESP32 core 3.x). Based on fan_test.ino; the fan and buttons work the same.
// I2C: SDA GPIO8, SCL GPIO9. Display 0x70, SHT31 0x44 (or 0x45). No libraries needed.
// The fan still works if the sensor or display is missing or unplugged.
// PWM: GPIO4 at 25 kHz, 8-bit. Tach: GPIO5, falling edge, 2 pulses/rev.
// Power button: GPIO6 to GND. Speed button: GPIO7 to GND. Both use the internal pull-up.
// Boot is off, mode 1. Each speed press steps 1,2,3,4,5, then back to 1.
// On core 2.x, use ledcSetup() and ledcAttachPin() instead of ledcAttach().

// The C3 Super Mini USB port is the USB-Serial/JTAG peripheral. With
// "USB CDC On Boot" left at its default (Disabled), Serial is UART0 on
// GPIO21 and nothing shows in the Serial Monitor. Use the USB port directly.
#include <Wire.h>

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
const int SDA_PIN   = 8;
const int SCL_PIN   = 9;

const uint8_t DISPLAY_ADDR = 0x70;
const uint8_t BRIGHTNESS = 2;             // 0 (dim) to 15 (bright)
const bool SHOW_FAHRENHEIT = true;
const uint32_t PAGE_MS = 3000;            // time on each reading
const uint32_t PRESS_MS = 1500;           // time a button press stays on screen
const uint32_t SENSOR_MS = 2000;          // time between sensor readings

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

// ---------- Display ----------
// Segment bits: A B C D E F G1 G2 H J K L M N DP, from bit 0.
uint16_t glyph(char c) {
  static const uint16_t DIGITS[] = {0x003F, 0x0006, 0x00DB, 0x00CF, 0x00E6,
                                    0x00ED, 0x00FD, 0x0007, 0x00FF, 0x00EF};
  if (c >= '0' && c <= '9') return DIGITS[c - '0'];
  switch (c) {
    case '-': return 0x00C0;
    case 'C': return 0x0039;
    case 'D': return 0x120F;
    case 'F': return 0x0071;
    case 'H': return 0x00F6;
    case 'O': return 0x003F;
    case 'P': return 0x00F3;
    case 'S': return 0x00ED;
    default:  return 0;                   // space
  }
}

bool displayOk = false;

bool displayCommand(uint8_t command) {
  Wire.beginTransmission(DISPLAY_ADDR);
  Wire.write(command);
  return Wire.endTransmission() == 0;
}

bool displayWrite(const uint16_t segments[4]) {
  Wire.beginTransmission(DISPLAY_ADDR);
  Wire.write((uint8_t)0);
  for (int i = 0; i < 8; i++) {           // clear all 16 bytes of display memory
    uint16_t v = i < 4 ? segments[i] : 0;
    Wire.write((uint8_t)(v & 0xFF));
    Wire.write((uint8_t)(v >> 8));
  }
  return Wire.endTransmission() == 0;
}

// Oscillator on, set brightness, clear, then display on.
bool displayBegin() {
  const uint16_t blank[4] = {0, 0, 0, 0};
  return displayCommand(0x21) && displayCommand(0xE0 | (BRIGHTNESS & 0x0F)) &&
         displayWrite(blank) && displayCommand(0x81);
}

void showText(const char *text) {
  uint16_t segments[4] = {0, 0, 0, 0};
  for (int i = 0; i < 4 && text[i]; i++) segments[i] = glyph(text[i]);
  displayOk = displayWrite(segments);
}

// ---------- SHT31 ----------
uint8_t sensorAddr = 0;                   // 0 = not found
bool readingValid = false;
float tempC = 0;
float humidity = 0;

uint8_t crc8(const uint8_t *data) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < 2; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
  }
  return crc;
}

bool sensorStart(uint8_t addr) {          // one high-accuracy measurement
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)0x24);
  Wire.write((uint8_t)0x00);
  return Wire.endTransmission() == 0;
}

bool sensorRead() {
  uint8_t d[6];
  if (Wire.requestFrom(sensorAddr, (uint8_t)6) != 6) return false;
  for (int i = 0; i < 6; i++) d[i] = Wire.read();
  if (crc8(d) != d[2] || crc8(d + 3) != d[5]) return false;
  tempC = -45.0f + 175.0f * ((d[0] << 8) | d[1]) / 65535.0f;
  humidity = 100.0f * ((d[3] << 8) | d[4]) / 65535.0f;
  return true;
}

// Starts a measurement, then collects it 20 ms later without blocking.
void updateSensor(uint32_t now) {
  static uint32_t startedAt = 0;
  static bool waiting = false;
  if (waiting) {
    if (now - startedAt < 20) return;
    waiting = false;
    readingValid = sensorRead();
  } else if (startedAt == 0 || now - startedAt >= SENSOR_MS) {
    startedAt = now;
    sensorAddr = sensorStart(0x44) ? 0x44 : sensorStart(0x45) ? 0x45 : 0;
    waiting = sensorAddr != 0;
    if (!waiting) readingValid = false;
  }
}

// ---------- What to show ----------
uint32_t pressedAt = 0;
bool showingPress = false;

void notePress(uint32_t now) {
  pressedAt = now;
  showingPress = true;
}

void updateDisplay(uint32_t now) {
  static uint32_t lastDraw = 0;
  static uint32_t lastInit = 0;
  static uint32_t pageAt = 0;
  static uint8_t page = 0;
  static bool wasPress = false;

  if (showingPress && now - pressedAt >= PRESS_MS) {
    showingPress = false;
    page = 0;
    pageAt = now;
  }
  if (now - pageAt >= PAGE_MS) {
    pageAt = now;
    page = (page + 1) % (fanOn ? 3 : 2);  // skip the speed page when off
  }
  bool newPress = showingPress && (!wasPress || pressedAt == now);
  wasPress = showingPress;
  if (!newPress && now - lastDraw < 200) return;
  lastDraw = now;

  if (!displayOk) {                       // retry a missing display every 2 s
    if (lastInit != 0 && now - lastInit < 2000) return;
    lastInit = now;
    displayOk = displayBegin();
    if (!displayOk) return;
  }

  char text[12];
  if (showingPress && !fanOn) {
    snprintf(text, sizeof(text), "OFF");
  } else if (showingPress || (page == 2 && fanOn)) {
    snprintf(text, sizeof(text), "SPD%u", speedMode);
  } else if (page == 1) {
    int h = lroundf(humidity);
    if (!readingValid) snprintf(text, sizeof(text), "-- H");
    else snprintf(text, sizeof(text), h < 100 ? "%2d H" : "%3dH", h);
  } else {
    char unit = SHOW_FAHRENHEIT ? 'F' : 'C';
    int t = lroundf(SHOW_FAHRENHEIT ? tempC * 1.8f + 32.0f : tempC);
    if (!readingValid) snprintf(text, sizeof(text), "-- %c", unit);
    else snprintf(text, sizeof(text), t >= -9 && t < 100 ? "%2d %c" : "%3d%c", t, unit);
  }
  showText(text);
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

  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(20);                    // a wiring fault can't stall the buttons for long

  uint32_t started = millis();
  while (!Monitor && millis() - started < 2000) {
    delay(10);
  }
  Monitor.println("fan_display ready  off  mode 1/5");
}

void loop() {
  static uint32_t lastReport = 0;
  uint32_t now = millis();

  if (buttonPressed(powerButton, now)) {
    fanOn = !fanOn;
    applySpeed();
    notePress(now);
    Monitor.printf("%s  mode %u/5  duty %u\n",
                   fanOn ? "on" : "off", speedMode, currentDuty());
  }

  if (buttonPressed(speedButton, now)) {
    nextSpeed();
    applySpeed();
    notePress(now);
    Monitor.printf("mode %u/5  duty %u%s\n",
                   speedMode, currentDuty(), fanOn ? "" : "  (off)");
  }

  updateSensor(now);
  updateDisplay(now);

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
    if (readingValid) {
      Monitor.printf("SHT31 0x%02X  %.1f C  %.1f F  %.1f %%RH", sensorAddr,
                     tempC, tempC * 1.8f + 32.0f, humidity);
    } else {
      Monitor.printf("SHT31 %s", sensorAddr ? "read failed" : "not found");
    }
    Monitor.printf("  display %s\n", displayOk ? "ok" : "not found");
  }
}
