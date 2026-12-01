// Object finder: phased array = ANGLE, HC-SR04 (its own transmitter + receiver) = DISTANCE
// Arduino Uno / Nano (ATmega328P, 16 MHz). Viewer: scanner_view.html
//
// Wiring
//   HC-SR04 : VCC -> 5V, GND -> GND, Trig -> D2, Echo -> D3. Leave BOTH its
//             transducers connected, the module works normally here.
//   Array   : 5 transmit channels on D9..D13 (list below), each transducer between
//             its pin and GND. ch0 = D9 ... ch4 = D13, in physical order.
//   Put the HC-SR04 right beside the array (5-10 cm), both facing forward at the
//   same height. A strip of foam between them helps.
//
// HOW IT WORKS
//   1. DISTANCE. The HC-SR04 is used the normal way: Trig pulse, then Echo is high
//      for the round-trip time t of its own echo. Distance d = v * t / 2
//      (v = speed of sound, /2 because the sound travels there and back).
//      Five shots, median taken. This gives the range of the nearest object.
//   2. ANGLE. The array has no receiver of its own, so the HC-SR04's receiver is
//      used as a detector for the array's beam. The array fires a steered burst
//      slightly BEFORE the module is triggered, timed (from the distance found in
//      step 1) so the array's echo reaches the receiver at about 40% of the
//      module's own echo time. If the beam points at the object, the strong echo
//      of the array ends the Echo pulse early. If the beam points elsewhere,
//      Echo ends at its normal time (the module's own echo). Early end = "hit".
//      This is done for every steering angle, with shorter and shorter bursts, so
//      the angle where even the shortest burst hits is the strongest direction.
//      The scan is done twice and the scores are added up, and the burst length
//      adapts to the distance: far objects get long bursts (up to 1.2 ms) because
//      a weak echo needs a long burst to charge the receiver above the module's
//      detection threshold.
//      The angle of the object is the centre of gravity of the hits, and the
//      spread of the hits is sent as a measure of how sure the angle is.
//   3. A text line with distance, angle and angle spread is sent after every scan.
//
// LIMITS (be aware)
//   * The object must be about 30 cm or farther, otherwise the array's burst has
//     no time to finish before the module starts listening. Closer than 25 cm the
//     angle is reported as unknown (the distance is still given).
//   * It finds ONE object, the one the HC-SR04 measures (the nearest in its beam).
//   * The array beam is wide (5 elements), so the angle is only good to a few degrees.
//   * The array is a weak sound source (5 V logic, 5 channels). The farther the
//     object, the weaker its echo and the fewer angles are heard, so the angle gets
//     less sure with range (the spread value shows it). A driver chip (e.g. MAX232
//     for +-10 V), more channels (up to 8) and a big flat target all help a lot.
//   * The module only says "echo / no echo". If hits look random, run the checks in
//     the Serial Monitor (the lines starting with # show every raw shot).
//   * A scan takes about 2-3 seconds.
//
// SERIAL (115200 baud). Output lines:
//     SCAN <dist mm> <angle in tenths of a degree, -999 = unknown> <echo us>
//          <angle spread in tenths of a degree> <scores per steering angle>
//     MSG <text>      status / warnings
//     # ...           debug details, ignored by the viewer
//   Input: send  c300  (distance in mm) with a flat object at that known distance to
//   correct a constant distance offset.
//          send  mb / ma / md  for mode both / angle only / distance only.
//          send  set <name> <value>  to change a setting while running (the viewer
//          does this from its sliders): passes 1-6, levels 2-6, group 1-30,
//          maxburst 8-48 (periods), aim 20-70 (%), hitmin 2-40 (%), hitmax 50-95 (%),
//          offset -1500..1500 (us). Settings are lost when the Arduino restarts.
//   Distance only skips the angle scan, so it updates much faster (about 0.5 s).

#include <avr/io.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define DEBUG 1                                  // 1 = print '#' debug lines

const long baud = 115200;

// ---- pins ----
const uint8_t TRIG_BIT = 1 << 2;                 // D2 = PORTD bit 2
const uint8_t ECHO_BIT = 1 << 3;                 // D3 = PIND  bit 3

// ---- transmit array ----
const uint8_t chPins[] = {9, 10, 11, 12, 13};    // pins 4..13, in physical order (max 8)
const int pinCount = sizeof(chPins);
const float pitchMm = 10.0f;                     // element spacing (for the angle)
const float wavelengthMm = 344.0f / 40.0f;       // 8.6 mm at 40 kHz

// ---- drive ----
const int SLOTS = 16;                            // time slots per 40 kHz period
// Cycles to wait after each slot's port writes. One slot must take 25 cycles
// (1.5625 us) -> 40 kHz. Both ports are written, roughly 20 cycles; check on a
// scope / frequency counter and adjust.
#define SLOT_PAD_CYCLES 5

// burst lengths in periods, longest first (25 us per period). They are set from the
// distance in computeTiming(): far objects allow long bursts.
const int MAX_LEV = 6;
uint8_t levels = 4;                              // number of burst lengths tried per angle (2..6)
uint8_t ladder[MAX_LEV] = {12, 8, 5, 3, 2, 2};
uint8_t maxPeriods = 48;                         // 1.2 ms, the longest burst (8..48)
const int MIN_PERIODS = 8;                       // shorter than this the scan is not worth it
uint8_t passes = 2;                              // whole scans added up (more = surer, slower)
uint8_t minGroup = 3;                            // best 3 neighbouring steps must add up to this

// ---- scan ----
const int width = 16;                            // steering steps
const int MAX_WIDTH = 16;

// ---- measurement ----
const float speedMs = 343.0f;                    // speed of sound, m/s (about 331.3 + 0.606 * degC)
const unsigned int MAX_ECHO_US = 12000;          // longest echo accepted (about 2 m)
const int DIST_TRIALS = 5;                       // plain HC-SR04 shots for the distance
const int CONTROL_TRIALS = 3;                    // silent shots with the angle-scan timing
float hitFrac = 0.40f;                           // aim: array echo arrives at 40 % of the module's echo time
float hitMin = 0.10f;                            // a hit ends Echo between 10 % ...
float hitMax = 0.80f;                            // ... and 80 % of the module's own echo time
const unsigned int DIRECT_MIN_US = 100;          // Echo ending sooner than this = direct sound
float offsetUs = 0.0f;                           // fine tuning of the aim in us, normally 0
const int MIN_ANGLE_RANGE_MM = 250;              // closer than this the angle scan cannot work
const unsigned long CYCLE_MS = 60;               // minimum time between HC-SR04 triggers

// ---- state ----
uint8_t  patD[SLOTS], patB[SLOTS];
uint8_t  maskD = 0, maskB = 0;
uint8_t  bitD[8], bitB[8];

uint8_t  score[MAX_WIDTH];                       // per steering angle 0..levels*passes
float    w0 = 0;                                 // module's own echo time (us)
float    rise0 = 0;                              // trigger end -> Echo rises (us)
float    rawMm = 0, distMm = 0;
float    offsetMm = 0;
float    calTargetMm = 0;
uint8_t  scanMode = 0;                           // 0 both, 1 angle only, 2 distance only
float    lastShotUs = -1;                        // Echo time of the last angle shot, -1 = none
unsigned int deltaUs = 0;                        // array burst start -> end of trigger pulse
unsigned int windowTicks = 0;                    // listening time in Timer1 ticks (0.5 us)

const int8_t R_OK = 0, R_NO_ECHO = 1, R_NO_MODULE = -1;                  // plain shot
const int8_t S_MISS = 0, S_HIT = 1, S_DIRECT = 2, S_NO_MODULE = -1;      // angle shot

// ---------------------------------------------------------------- messages
void msg(const __FlashStringHelper *text)
{
  Serial.print(F("MSG "));
  Serial.println(text);
}

// ---------------------------------------------------------------- wave
float stepShift(int step)
{
  return (float)(width / 2 - 1 - step) / (float)width;
}

// Estimated steering angle of a step in degrees (positive = toward the last channel).
float stepAngleDeg(int step)
{
  float s = stepShift(step) * wavelengthMm / pitchMm;
  if (s > 1) s = 1;
  if (s < -1) s = -1;
  return asin(s) * 180.0f / PI;
}

// Same steering math as the original sketch, for pinCount channels.
void buildPattern(int step)
{
  int off[8];
  float shift = stepShift(step);
  for (int j = 0; j < pinCount; j++)
  {
    float phase = j * shift;
    phase -= floor(phase);
    off[j] = ((int)(phase * SLOTS + 0.5f)) & (SLOTS - 1);
  }
  for (int s = 0; s < SLOTS; s++)
  {
    uint8_t d = 0, b = 0;
    for (int j = 0; j < pinCount; j++)
      if ((((s + off[j]) & (SLOTS - 1))) >= SLOTS / 2)
      {
        d |= bitD[j];
        b |= bitB[j];
      }
    patD[s] = d;
    patB[s] = b;
  }
}

inline void fireBurst(uint8_t periods)           // call with interrupts off
{
  const uint8_t mD = maskD, mB = maskB;
  for (uint8_t p = 0; p < periods; p++)
  {
    for (uint8_t s = 0; s < SLOTS; s++)
    {
      PORTD = (PORTD & ~mD) | patD[s];
      PORTB = (PORTB & ~mB) | patB[s];
      __builtin_avr_delay_cycles(SLOT_PAD_CYCLES);
    }
  }
  PORTD &= ~mD;
  PORTB &= ~mB;
}

// ---------------------------------------------------------------- distance
// Distance formula d = v * t / 2, t in microseconds, result in mm.
float usToMm(float t)
{
  return t * speedMs * 0.0005f;                  // m/s * 1e-6 s/us * 1000 mm/m / 2
}

void handleSerial();                             // defined further down

void finishCycle(unsigned long tTrig)
{
  unsigned long t = millis();
  while ((PIND & ECHO_BIT) && millis() - t < 150) { handleSerial(); }   // Echo times out after ~38 ms
  while (millis() - tTrig < CYCLE_MS) { handleSerial(); }              // also reads the viewer's settings
}

// One normal HC-SR04 measurement (array silent).
// widthUs = length of the Echo pulse, riseUs = trigger end -> Echo rises.
int8_t moduleShot(unsigned int &widthUs, unsigned int &riseUs)
{
  unsigned long tTrig = millis();
  noInterrupts();
  PORTD |= TRIG_BIT;
  delayMicroseconds(10);
  PORTD &= ~TRIG_BIT;
  unsigned int t0 = TCNT1;                       // Timer1: 0.5 us per tick
  while (!(PIND & ECHO_BIT))
    if ((unsigned int)(TCNT1 - t0) > 6000) { interrupts(); return R_NO_MODULE; }
  unsigned int t1 = TCNT1;
  riseUs = (unsigned int)(t1 - t0) / 2;
  bool fell = false;
  unsigned int dt;
  while (true)
  {
    dt = TCNT1 - t1;
    if (!(PIND & ECHO_BIT)) { fell = true; break; }
    if (dt >= (unsigned int)MAX_ECHO_US * 2) break;
  }
  interrupts();
  widthUs = dt / 2;
  finishCycle(tTrig);
  return fell ? R_OK : R_NO_ECHO;
}

void sortUint(unsigned int *a, int n)
{
  for (int i = 1; i < n; i++)
  {
    unsigned int x = a[i];
    int j = i - 1;
    while (j >= 0 && a[j] > x) { a[j + 1] = a[j]; j--; }
    a[j + 1] = x;
  }
}

// Step 1: distance of the nearest object from the HC-SR04 alone.
bool measureDistance()
{
  unsigned int w[DIST_TRIALS], r[DIST_TRIALS];
  int n = 0;
  for (int i = 0; i < DIST_TRIALS; i++)
  {
    unsigned int ww, rr;
    int8_t res = moduleShot(ww, rr);
    if (res == R_NO_MODULE) { msg(F("HC-SR04 not responding: check 5V, GND, Trig D2, Echo D3")); return false; }
    if (res == R_OK) { w[n] = ww; r[n] = rr; n++; }
  }
  if (n < 3) { msg(F("No object in front of the HC-SR04 (nothing within 2 m)")); return false; }
  sortUint(w, n);
  sortUint(r, n);
  w0 = w[n / 2];
  rise0 = r[n / 2];
  if ((float)(w[n - 1] - w[0]) > 0.10f * w0 + 100.0f)
  {
    msg(F("Distance unstable: object moving, or noise. Hold the object still."));
    return false;
  }
  rawMm = usToMm(w0);
  if (calTargetMm > 0)                           // serial command c<mm>
  {
    offsetMm = calTargetMm - rawMm;
    calTargetMm = 0;
    msg(F("calibrated"));
  }
  distMm = rawMm + offsetMm;
#if DEBUG
  Serial.print(F("# echo "));
  Serial.print(w0, 0);
  Serial.print(F(" us, Echo rises "));
  Serial.print(rise0, 0);
  Serial.print(F(" us after the trigger, distance "));
  Serial.print(distMm, 0);
  Serial.println(F(" mm"));
#endif
  return true;
}

// ---------------------------------------------------------------- angle
// Aim the array so its echo reaches the module at about hitFrac of the module's echo time.
// deltaUs = array burst start -> end of the trigger pulse.
bool computeTiming()
{
  float d = (1.0f - hitFrac) * w0 + offsetUs - rise0;    // burst start -> trigger end
  float armed = d + rise0;                                       // burst start -> module listens
  float maxBurst = armed - 550.0f;                               // direct sound (travel + ring-down) must be over
  if (maxBurst > d - 60.0f) maxBurst = d - 60.0f;                // the trigger comes after the burst
  if (maxBurst > maxPeriods * 25.0f) maxBurst = maxPeriods * 25.0f;
  int maxP = (int)(maxBurst / 25.0f);
  if (maxP < MIN_PERIODS || distMm < MIN_ANGLE_RANGE_MM) return false;

  for (int l = 0; l < levels; l++)                               // longest first, each level 35 % shorter
  {
    float v = maxP;
    for (int k = 0; k < l; k++) v *= 0.65f;
    ladder[l] = v < 2 ? 2 : (uint8_t)v;
  }

  deltaUs = (unsigned int)d;
  windowTicks = (unsigned int)(2.0f * (1.25f * w0 + 300.0f));
  return true;
}

// One shot for the angle scan: array burst, then (deltaUs later) trigger the module
// and time when Echo ends. transmit == false is the silent control.
int8_t angleShot(uint8_t periods, bool transmit)
{
  unsigned long tTrig = millis();
  unsigned int burstUs = periods * 25;
  unsigned int waitUs = deltaUs - 10 - burstUs;
  noInterrupts();
  if (transmit) { fireBurst(periods); delayMicroseconds(waitUs); }
  else            delayMicroseconds(waitUs + burstUs);
  PORTD |= TRIG_BIT;
  delayMicroseconds(10);
  PORTD &= ~TRIG_BIT;
  unsigned int t0 = TCNT1;
  while (!(PIND & ECHO_BIT))
    if ((unsigned int)(TCNT1 - t0) > 6000) { interrupts(); return S_NO_MODULE; }
  unsigned int t1 = TCNT1;
  bool fell = false;
  unsigned int dt;
  while (true)
  {
    dt = TCNT1 - t1;
    if (!(PIND & ECHO_BIT)) { fell = true; break; }
    if (dt >= windowTicks) break;
  }
  interrupts();
  finishCycle(tTrig);

  lastShotUs = fell ? dt * 0.5f : -1.0f;
  if (!fell) return S_MISS;
  float us = dt * 0.5f;
  if (us < DIRECT_MIN_US) return S_DIRECT;
  if (us >= hitMin * w0 && us <= hitMax * w0) return S_HIT;
  return S_MISS;                                 // ended at the module's own echo time
}

// Control: array silent, with the same timing. Echo must end at the module's own echo.
bool controlOk()
{
  for (int i = 0; i < CONTROL_TRIALS; i++)
  {
    int8_t r = angleShot(0, false);
    if (r == S_NO_MODULE) { msg(F("HC-SR04 stopped responding")); return false; }
    if (r != S_MISS)
    {
      msg(F("Control failed: Echo ends early even with the array silent. Hold still, reduce noise."));
      return false;
    }
  }
  return true;
}

// Step 2: scan all steering angles 'passes' times and add up the scores.
// Returns false if the module stopped responding.
bool scanAngles(int &directCount)
{
  directCount = 0;
  for (int j = 0; j < width; j++) score[j] = 0;
  for (int pass = 0; pass < passes; pass++)
  {
    for (int j = 0; j < width; j++)
    {
      buildPattern(j);
      uint8_t sc = 0;
      for (int l = 0; l < levels; l++)
      {
        int8_t r = angleShot(ladder[l], true);
#if DEBUG
        if (l == 0 && pass == 0)                 // raw result of the longest burst at each angle
        {
          Serial.print(F("# "));
          Serial.print(stepAngleDeg(j), 1);
          Serial.print(F(" deg  "));
          if (lastShotUs < 0) Serial.print(F("no echo end"));
          else { Serial.print(lastShotUs, 0); Serial.print(F(" us")); }
          Serial.println(r == S_HIT ? F("  HIT") : (r == S_DIRECT ? F("  direct") : F("")));
        }
#endif
        if (r == S_NO_MODULE) { msg(F("HC-SR04 stopped responding")); return false; }
        if (r == S_DIRECT) { directCount++; break; }
        if (r != S_HIT) break;                   // longest burst first: stop at the first miss
        sc++;
      }
      score[j] += sc;
    }
  }
  return true;
}

// Angle = centre of gravity of the hits around the best group of 3 neighbouring steps.
// spreadDeg = spread (standard deviation) of the hits around it: small = sure.
bool estimateAngle(float &angleDeg, float &spreadDeg)
{
  int bestSum = 0, bestC = -1;
  for (int c = 0; c < width; c++)
  {
    int sum = score[c];
    if (c > 0) sum += score[c - 1];
    if (c < width - 1) sum += score[c + 1];
    if (sum > bestSum) { bestSum = sum; bestC = c; }
  }
  if (bestSum < minGroup) return false;   // a few weak hits are not an object
  float num = 0, den = 0;
  for (int c = bestC - 3; c <= bestC + 3; c++)
  {
    if (c < 0 || c >= width) continue;
    float wgt = (float)score[c] * score[c];
    num += wgt * stepAngleDeg(c);
    den += wgt;
  }
  if (den <= 0) return false;
  angleDeg = num / den;
  float var = 0;
  for (int c = bestC - 3; c <= bestC + 3; c++)
  {
    if (c < 0 || c >= width) continue;
    float wgt = (float)score[c] * score[c];
    float dd = stepAngleDeg(c) - angleDeg;
    var += wgt * dd * dd;
  }
  spreadDeg = sqrt(var / den);
  return true;
}

// ---------------------------------------------------------------- output
void sendScan(bool haveAngle, float angleDeg, float spreadDeg)
{
  Serial.print(F("SCAN "));
  Serial.print((int)(distMm + 0.5f));
  Serial.print(' ');
  Serial.print(haveAngle ? (int)floor(angleDeg * 10.0f + 0.5f) : -999);
  Serial.print(' ');
  Serial.print((int)w0);
  Serial.print(' ');
  Serial.print(haveAngle ? (int)(spreadDeg * 10.0f + 0.5f) : 0);
  Serial.print(' ');
  for (int j = 0; j < width; j++)
  {
    Serial.print((int)score[j]);
    if (j < width - 1) Serial.print(',');
  }
  Serial.println();
}

float clampf(float v, float lo, float hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

// "set <name> <value>": change a setting while running (the viewer sends these).
void applySetting(char *key, float v)
{
  if      (!strcmp(key, "passes"))   passes     = (uint8_t)clampf(v, 1, 6);
  else if (!strcmp(key, "levels"))   levels     = (uint8_t)clampf(v, 2, MAX_LEV);
  else if (!strcmp(key, "group"))    minGroup   = (uint8_t)clampf(v, 1, 30);
  else if (!strcmp(key, "maxburst")) maxPeriods = (uint8_t)clampf(v, MIN_PERIODS, 48);
  else if (!strcmp(key, "aim"))      hitFrac    = clampf(v, 20, 70) / 100.0f;      // percent
  else if (!strcmp(key, "hitmin"))   hitMin     = clampf(v, 2, 40) / 100.0f;       // percent
  else if (!strcmp(key, "hitmax"))   hitMax     = clampf(v, 50, 95) / 100.0f;      // percent
  else if (!strcmp(key, "offset"))   offsetUs   = clampf(v, -1500, 1500);          // us
  else return;
#if DEBUG
  Serial.print(F("# set "));
  Serial.print(key);
  Serial.print(' ');
  Serial.println(v, 0);
#endif
}

void handleSerial()
{
  static char buf[28];
  static uint8_t n = 0;
  while (Serial.available() > 0)
  {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r')
    {
      buf[n] = 0;
      if (!strncmp(buf, "set ", 4))                      // set passes 3
      {
        char *key = buf + 4;
        char *sp = strchr(key, ' ');
        if (sp) { *sp = 0; applySetting(key, atof(sp + 1)); }
      }
      else if (buf[0] == 'c' || buf[0] == 'C')
      {
        float mm = atof(buf + 1);
        if (mm >= 100 && mm <= 2000) calTargetMm = mm;
      }
      else if (buf[0] == 'm' || buf[0] == 'M')           // mb / ma / md
      {
        if (buf[1] == 'b' || buf[1] == 'B') scanMode = 0;
        if (buf[1] == 'a' || buf[1] == 'A') scanMode = 1;
        if (buf[1] == 'd' || buf[1] == 'D') scanMode = 2;
      }
      n = 0;
    }
    else if (n < sizeof(buf) - 1)
      buf[n++] = ch;
  }
}

// ---------------------------------------------------------------- main
void setup()
{
  Serial.begin(baud);
  for (int j = 0; j < pinCount; j++)
  {
    uint8_t p = chPins[j];
    if (p < 8) { bitD[j] = 1 << p;       bitB[j] = 0;             maskD |= bitD[j]; }
    else       { bitD[j] = 0;            bitB[j] = 1 << (p - 8);  maskB |= bitB[j]; }
  }
  DDRD  |= maskD | TRIG_BIT;                     // transmit pins + Trig outputs
  DDRD  &= ~ECHO_BIT;                            // Echo input
  DDRB  |= maskB;
  PORTD &= ~(maskD | TRIG_BIT);
  PORTB &= ~maskB;
  TCCR1A = 0;
  TCCR1B = (1 << CS11);                          // Timer1: 16 MHz / 8 = 0.5 us per tick
  Serial.println(F("MSG Starting"));
}

void loop()
{
  handleSerial();

  // 1. distance from the HC-SR04
  if (!measureDistance()) { delay(1500); return; }

  // distance only: no angle scan needed, much faster
  if (scanMode == 2)
  {
    for (int j = 0; j < width; j++) score[j] = 0;
    sendScan(false, 0, 0);
    return;
  }

  // 2. angle from the array
  if (!computeTiming())
  {
    for (int j = 0; j < width; j++) score[j] = 0;
    msg(F("Object too close for the angle scan (needs about 30 cm). Distance only."));
    sendScan(false, 0, 0);
    delay(500);
    return;
  }
  if (!controlOk()) { delay(1500); return; }

  int directCount = 0;
  if (!scanAngles(directCount)) { delay(1500); return; }
  handleSerial();

#if DEBUG
  Serial.print(F("# burst lengths (periods):"));
  for (int l = 0; l < levels; l++)
  {
    Serial.print(' ');
    Serial.print((int)ladder[l]);
  }
  Serial.println();
  Serial.print(F("# scores:"));
  for (int j = 0; j < width; j++)
  {
    Serial.print(' ');
    Serial.print((int)score[j]);
  }
  Serial.println();
#endif

  if (directCount >= width / 2)
    msg(F("Receiver hears the array directly: put foam between the array and the HC-SR04, or move the object farther."));

  float angleDeg = 0, spreadDeg = 0;
  bool haveAngle = estimateAngle(angleDeg, spreadDeg);
  if (!haveAngle && directCount < width / 2)
    msg(F("Distance found, but the array beam was not heard at any angle (echo too weak at this range)."));
  sendScan(haveAngle, angleDeg, spreadDeg);
}
