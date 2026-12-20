/*
  Dinosawr firmware 2.1 for the Seeed XIAO nRF52840 (and XIAO nRF52840 Sense)

  Board package: "Seeed nRF52 Boards" (the non-mbed one, it includes the Bluefruit library).
    Arduino IDE > Settings > Additional boards manager URLs:
      https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
    Tools > Board > Seeed nRF52 Boards > Seeed XIAO nRF52840 (or ... Sense)

  Matches the Dinosawr web app:
    Service  19b10000-e8f2-537e-4f6c-d104768a1214
    Level    19b10001-...  write / write without response
             1 byte  [level 0-255]                         (old apps)
             3 bytes [level, ms since that phone's last touch / 100, flags]
                     flags bit0 = running, bit1 = stop everyone
    Config   19b10002-...  write 1 byte: how phones are combined 0 = latest, 1 = strongest, 2 = average
    Status   19b10003-...  read / notify, sent to each phone separately:
             [phones connected, 1 if this phone is in control, stop counter, signal RSSI (int8, averaged over ~2 s),
              battery % (255 = no battery / USB only), flags (bit0 charging), battery mV low byte, high byte]

  Safety:
    - Motor stops when every phone disconnects.
    - A phone that goes quiet for 4 seconds is ignored until it writes again.
    - Any phone can stop everyone. Other phones see the stop counter change and pause.
    - Hardware watchdog restarts the board if the code ever hangs (motor pin goes low on reset).
    - Motor is cut below 3.35 V on battery to protect the cell.

  Wiring for a DRV8833 driver (change the pins below if yours differ):
    XIAO MOTOR_IN1 -> DRV8833 AIN1        DRV8833 AOUT1/AOUT2 -> motor
    XIAO MOTOR_IN2 -> DRV8833 AIN2        DRV8833 VM  -> battery + (2.7-10.8 V)
    XIAO GND       -> DRV8833 GND         DRV8833 nSLEEP -> VM through 10k, or to MOTOR_SLEEP below
  The DRV8833 has its own flyback protection, so no extra diode is needed.
  Using channel B instead? Wire BIN1/BIN2 to the same XIAO pins. Using both channels in parallel for
  more current? Join AIN1+BIN1, AIN2+BIN2 and AOUT1+BOUT1, AOUT2+BOUT2.
*/
#include <bluefruit.h>

// ---------------------------------------------------------------- settings you may change
#define TOY_NAME        "Dinosawr"   // shows in the app; give a second toy another name, e.g. "Dinosawr Sam"
#define MOTOR_IN1       D0           // to DRV8833 AIN1
#define MOTOR_IN2       D1           // to DRV8833 AIN2
#define MOTOR_SLEEP     -1           // pin to DRV8833 nSLEEP, or -1 if nSLEEP is tied high
#define MOTOR_REVERSE   0            // 1 spins the motor the other way
#define SLOW_DECAY      1            // 1 = brake between PWM pulses: smoother and stronger at low speed
                                     // 0 = coast between pulses: quieter, softer low end
#define MAX_PHONES      4            // phones that can connect at once
#define QUIET_MS        4000         // ignore a phone that stopped sending for this long
#define SLEW_PER_MS     0.004f       // max change of motor output per ms (0.004 = 0 to full in 250 ms)
#define LOW_BATT_MV     3350         // cut the motor below this battery voltage (0 = off)
#define USE_LED         1            // blink the onboard LED: blue = waiting, green = connected

// ---------------------------------------------------------------- BLE
BLEService        svc("19b10000-e8f2-537e-4f6c-d104768a1214");
BLECharacteristic chrLevel("19b10001-e8f2-537e-4f6c-d104768a1214");
BLECharacteristic chrConfig("19b10002-e8f2-537e-4f6c-d104768a1214");
BLECharacteristic chrStatus("19b10003-e8f2-537e-4f6c-d104768a1214");

struct Phone {
  bool     used;
  uint16_t conn;
  uint8_t  level;       // 0-255
  bool     running;
  uint32_t touchAt;     // millis() of that person's last touch
  uint32_t heardAt;     // millis() of the last write
  float    rssi;        // smoothed signal in dBm (0 = no reading yet)
};
Phone phones[MAX_PHONES];

volatile uint8_t shareMode = 0;      // 0 latest, 1 strongest, 2 average
volatile uint8_t haltCount = 0;
volatile bool    statusDirty = true;
int16_t  driverConn = -1;            // connection currently in control (-1 none)
float    motorOut = 0;               // 0..1 after slew limiting
uint8_t  battPct = 255;              // 255 = unknown
uint16_t battMv = 0;                 // smoothed battery voltage
bool     charging = false;
#define PIN_CHG 23                   // XIAO nRF52840: P0.17, low while the battery is charging

Phone* findPhone(uint16_t conn) {
  for (auto &p : phones) if (p.used && p.conn == conn) return &p;
  return nullptr;
}

// ---------------------------------------------------------------- callbacks
void onConnect(uint16_t conn) {
  for (auto &p : phones) if (!p.used) {
    p = {true, conn, 0, false, millis(), millis(), 0};
    break;
  }
  BLEConnection* c = Bluefruit.Connection(conn);
  if (c) { c->monitorRssi(); c->requestConnectionParameter(12); }   // 15 ms interval for snappy control
  statusDirty = true;
  if (Bluefruit.connected() < MAX_PHONES) Bluefruit.Advertising.start(0);  // let another phone join
}

void onDisconnect(uint16_t conn, uint8_t reason) {
  (void)reason;
  Phone* p = findPhone(conn);
  if (p) p->used = false;
  if (driverConn == (int16_t)conn) driverConn = -1;
  statusDirty = true;
}

void onLevelWrite(uint16_t conn, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)chr;
  Phone* p = findPhone(conn);
  if (!p || len < 1) return;
  uint32_t now = millis();
  p->heardAt = now;
  p->level = data[0];
  if (len >= 3) {
    uint8_t flags = data[2];
    if (flags & 0x02) {                       // stop everyone
      haltCount++;
      for (auto &q : phones) { q.running = false; q.level = 0; }
      statusDirty = true;
      return;
    }
    p->running = flags & 0x01;
    uint32_t age = (uint32_t)data[1] * 100;
    p->touchAt = now - (age < now ? age : now);
  } else {                                    // old 1-byte app: level only
    p->running = data[0] > 0;
    p->touchAt = now;
  }
}

void onConfigWrite(uint16_t conn, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)conn; (void)chr;
  if (len >= 1 && data[0] <= 2) shareMode = data[0];
}

// ---------------------------------------------------------------- battery (XIAO nRF52840: divider on P0.31, enabled by P0.14 low)
// A LiPo's voltage isn't linear with charge, so map it through a typical discharge curve.
// The motor pulls the voltage down while it runs, so readings taken under load are only trusted if they're lower for a while.
static const uint16_t LIPO_MV[]  = {4200,4150,4110,4080,4020,3980,3950,3910,3870,3850,3840,3820,3800,3790,3770,3750,3730,3710,3690,3610,3300};
static const uint8_t  LIPO_PCT[] = { 100,  95,  90,  85,  80,  75,  70,  65,  60,  55,  50,  45,  40,  35,  30,  25,  20,  15,  10,   5,   0};
uint8_t lipoPct(uint16_t mv) {
  if (mv >= LIPO_MV[0]) return 100;
  for (uint8_t i = 1; i < sizeof(LIPO_MV) / 2; i++)
    if (mv >= LIPO_MV[i]) return LIPO_PCT[i] + (uint32_t)(LIPO_PCT[i-1] - LIPO_PCT[i]) * (mv - LIPO_MV[i]) / (LIPO_MV[i-1] - LIPO_MV[i]);
  return 0;
}
void readBattery() {
#if defined(PIN_VBAT) && defined(VBAT_ENABLE)
  static uint32_t last = 0;
  static float smooth = 0;
  if (last && millis() - last < 2000) return;
  last = millis();
  bool chg = digitalRead(PIN_CHG) == LOW;
  if (chg != charging) { charging = chg; statusDirty = true; }
  digitalWrite(VBAT_ENABLE, LOW);
  analogReference(AR_INTERNAL_2_4);
  analogReadResolution(12);
  delayMicroseconds(100);
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_VBAT);
  analogReference(AR_DEFAULT);
  float mv = (sum / 16.0f) / 4095.0f * 2400.0f * (1510.0f / 510.0f);   // 1M / 510k divider
  if (mv < 2500 || mv > 4400) {               // nothing on the battery pads: running from USB
    smooth = 0; battMv = (uint16_t)mv;
    if (battPct != 255) { battPct = 255; statusDirty = true; }
    return;
  }
  if (motorOut > 0.05f) mv += 120 * motorOut;  // rough allowance for the sag while the motor runs
  smooth = smooth == 0 ? mv : smooth * 0.8f + mv * 0.2f;
  battMv = (uint16_t)smooth;
  uint8_t pct = lipoPct(battMv);
  if (battPct != 255 && battPct <= 100 && !charging && pct > battPct && pct - battPct < 5) pct = battPct;  // don't creep up while discharging
  if (pct != battPct) { battPct = pct; statusDirty = true; }
#endif
}

// ---------------------------------------------------------------- combine everyone into one level
float targetLevel() {
  uint32_t now = millis();
  int n = 0, sum = 0, best = -1, newest = -1;
  for (int i = 0; i < MAX_PHONES; i++) {
    Phone &p = phones[i];
    if (!p.used || !p.running || now - p.heardAt > QUIET_MS) continue;
    n++; sum += p.level;
    if (best < 0 || p.level > phones[best].level) best = i;
    if (newest < 0 || (int32_t)(p.touchAt - phones[newest].touchAt) > 0) newest = i;
  }
  int16_t drv = -1;
  float lvl = 0;
  if (n) {
    if (shareMode == 1)      { lvl = phones[best].level;   drv = phones[best].conn; }
    else if (shareMode == 2) { lvl = (float)sum / n;       drv = -2; }            // everyone blends
    else                     { lvl = phones[newest].level; drv = phones[newest].conn; }
  }
  if (drv != driverConn) { driverConn = drv; statusDirty = true; }
  return lvl / 255.0f;
}

/* DRV8833 one direction:
   coast mode (fast decay): IN1 = PWM,         IN2 = low
   brake mode (slow decay): IN1 = high,        IN2 = inverted PWM   (motor runs while IN2 is low)
   off: both low, so the motor coasts to a stop and the chip draws almost nothing. */
void writeMotor(float x) {
  uint8_t v = (uint8_t)(constrain(x, 0.0f, 1.0f) * 255.0f + 0.5f);
  const uint8_t a = MOTOR_REVERSE ? MOTOR_IN2 : MOTOR_IN1;
  const uint8_t b = MOTOR_REVERSE ? MOTOR_IN1 : MOTOR_IN2;
#if MOTOR_SLEEP >= 0
  digitalWrite(MOTOR_SLEEP, v ? HIGH : LOW);       // sleep the driver when idle to save battery
#endif
  if (v == 0) { analogWrite(a, 0); analogWrite(b, 0); return; }
#if SLOW_DECAY
  analogWrite(a, 255);
  analogWrite(b, 255 - v);
#else
  analogWrite(a, v);
  analogWrite(b, 0);
#endif
}

// one RSSI reading is noisy (±10 dB), so average ~20 readings per phone
void sampleRssi() {
  static uint32_t last = 0;
  if (millis() - last < 100) return;
  last = millis();
  for (auto &p : phones) {
    if (!p.used) continue;
    BLEConnection* c = Bluefruit.Connection(p.conn);
    int8_t r = c ? c->getRssi() : 0;
    if (r >= 0 || r < -110) continue;
    p.rssi = p.rssi == 0 ? r : p.rssi * 0.9f + r * 0.1f;
  }
}

void sendStatus(bool force) {
  static uint32_t last = 0;
  if (!force && millis() - last < 2000) return;   // refresh signal strength every 2 s
  last = millis();
  statusDirty = false;
  uint8_t count = Bluefruit.connected();
  for (auto &p : phones) {
    if (!p.used) continue;
    int8_t rssi = (int8_t)(p.rssi - 0.5f);   // rounds the negative dBm value
    bool driving = driverConn == -2 ? p.running : driverConn == (int16_t)p.conn || driverConn == -1;
    uint8_t buf[8] = {count, (uint8_t)(driving ? 1 : 0), haltCount, (uint8_t)rssi, battPct,
                      (uint8_t)(charging ? 1 : 0), (uint8_t)(battMv & 0xff), (uint8_t)(battMv >> 8)};
    if (chrStatus.notifyEnabled(p.conn)) chrStatus.notify(p.conn, buf, sizeof(buf));
  }
  uint8_t def[8] = {count, 1, haltCount, 0, battPct, (uint8_t)(charging ? 1 : 0), (uint8_t)(battMv & 0xff), (uint8_t)(battMv >> 8)};
  chrStatus.write(def, sizeof(def));              // value returned to plain reads
}

void led() {
#if USE_LED
  static uint32_t t = 0;
  uint32_t now = millis();
  bool on = Bluefruit.connected() ? true : (now / 500) % 2;   // blink while waiting
  bool conn = Bluefruit.connected();
  if (now - t < 50) return;
  t = now;
  digitalWrite(LED_BLUE,  (!conn && on) ? LOW : HIGH);   // LEDs are active-low
  digitalWrite(LED_GREEN, conn ? LOW : HIGH);
  digitalWrite(LED_RED,   (LOW_BATT_MV && battMv && battMv < LOW_BATT_MV) ? LOW : HIGH);
#endif
}

void watchdogStart() {
  NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) | (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
  NRF_WDT->CRV = 3 * 32768;          // 3 seconds
  NRF_WDT->RREN = WDT_RREN_RR0_Msk;
  NRF_WDT->TASKS_START = 1;
}
void watchdogFeed() { NRF_WDT->RR[0] = WDT_RR_RR_Reload; }

// ---------------------------------------------------------------- setup / loop
void setup() {
  pinMode(MOTOR_IN1, OUTPUT); pinMode(MOTOR_IN2, OUTPUT);
  digitalWrite(MOTOR_IN1, LOW); digitalWrite(MOTOR_IN2, LOW);
#if MOTOR_SLEEP >= 0
  pinMode(MOTOR_SLEEP, OUTPUT);
#endif
  writeMotor(0);
#if USE_LED
  pinMode(LED_RED, OUTPUT); pinMode(LED_GREEN, OUTPUT); pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_RED, HIGH); digitalWrite(LED_GREEN, HIGH); digitalWrite(LED_BLUE, HIGH);
#endif
  pinMode(PIN_CHG, INPUT_PULLUP);
#if defined(VBAT_ENABLE)
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);    // keep low: protects P0.31 from full battery voltage
#endif

  Bluefruit.begin(MAX_PHONES, 0);
  Bluefruit.setName(TOY_NAME);
  Bluefruit.setTxPower(8);                    // +8 dBm, the most the nRF52840 radio can send
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);

  svc.begin();
  chrLevel.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  chrLevel.setPermission(SECMODE_NO_ACCESS, SECMODE_OPEN);
  chrLevel.setMaxLen(3);
  chrLevel.setWriteCallback(onLevelWrite);
  chrLevel.begin();

  chrConfig.setProperties(CHR_PROPS_WRITE | CHR_PROPS_READ);
  chrConfig.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  chrConfig.setFixedLen(1);
  chrConfig.setWriteCallback(onConfigWrite);
  chrConfig.begin();
  chrConfig.write8(0);

  chrStatus.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  chrStatus.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  chrStatus.setMaxLen(8);
  chrStatus.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(svc);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);     // fast for 30 s, then slower to save power
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  readBattery();
  sendStatus(true);
  watchdogStart();
}

void loop() {
  static uint32_t lastMs = millis();
  uint32_t now = millis();
  uint32_t dt = now - lastMs;
  if (dt < 5) { delay(1); watchdogFeed(); return; }
  lastMs = now;

  readBattery();
  sampleRssi();
  float target = Bluefruit.connected() ? targetLevel() : 0;
  if (LOW_BATT_MV && battMv >= 2500 && battMv < LOW_BATT_MV) target = 0;

  float step = SLEW_PER_MS * dt;
  if (target > motorOut) motorOut = min(target, motorOut + step);
  else                   motorOut = max(target, motorOut - step * 2);   // stop faster than start
  if (target == 0 && motorOut < 0.02f) motorOut = 0;
  writeMotor(motorOut);

  sendStatus(statusDirty);
  led();
  watchdogFeed();
}
