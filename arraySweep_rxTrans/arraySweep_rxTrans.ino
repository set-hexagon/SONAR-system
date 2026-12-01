// Phased array sweep with a bare RECEIVER TRANSDUCER (no amplifier)
// Arduino Uno / Nano (ATmega328P, 16 MHz) - frames for bitluni's sweep.html
//
// Transmit array : 5 channels on D9..D13 (list below, any pins 2..13, up to 8 channels)
// Receiver       : bare 40 kHz receiver transducer on A0
//
// WIRING OF THE RECEIVER (no gain, but it MUST be biased)
//   A0 ---- receiver transducer ---- GND
//   A0 ---- 2.2 Mohm ---- 5V
//   A0 ---- 220 kohm ---- GND          (sets the DC level at about 0.45 V)
//   Do NOT put a capacitor from A0 to GND (it would swallow the signal), keep the
//   wires short, and keep the receiver a few cm from the array, e.g. beside the
//   middle element and facing forward.
//
// HOW IT WORKS WITHOUT AN AMPLIFIER
//   A bare receiver gives millivolts at best, an echo may be only a few ADC counts.
//   To pull it out of the noise the sketch:
//     1. uses the internal 1.1 V ADC reference and all 10 bits (1.07 mV / count),
//     2. repeats every shot AVERAGES times and averages the raw samples
//        (coherent averaging: the echo is identical every shot, the noise is not,
//        so noise drops by sqrt(AVERAGES)). Interrupts are off during a shot so
//        the sample timing is the same every time,
//     3. only then takes the envelope (largest |deviation| in groups of 4 samples,
//        which removes the beating between the 40 kHz carrier and the ~77 kHz ADC).
//   Cost: one steering angle takes SEGMENTS * AVERAGES shots, so a whole frame takes
//   about 7 seconds. Lower AVERAGES for speed, raise it (max 64) for sensitivity.
//
// RANGE: samples cover about 270 mm .. 850 mm (the viewer hides the nearest part
// anyway, which also hides the transmitter's direct signal and ringing).
//
// VIEWER = 1 : send frames for sweep.html (115200 baud). Nothing else is printed.
// VIEWER = 0 : receiver check on the Serial Monitor (115200 baud), use this first!
//              It prints the DC level, the averaged noise and the averaged signal
//              with the array firing. If "signal" is not clearly above "noise",
//              nothing will show up in the image either.

#include <avr/io.h>
#include <math.h>
#include <string.h>

#define VIEWER 1

const long baud = 115200;

// ---- transmit array ----
const uint8_t chPins[] = {9, 10, 11, 12, 13};    // ch0 .. chN-1, in physical order, no pin 0/1
const int pinCount = sizeof(chPins);             // max 8

// ---- drive ----
const int SLOTS = 16;                            // time slots per 40 kHz period
const int PERIODS = 16;                          // 16 periods = 400 us burst
const float BURST_US = PERIODS * 25.0f;
// Cycles to wait after each slot's port writes. One slot must take 25 cycles
// (1.5625 us) -> 40 kHz. Both ports are written, roughly 20 cycles; check on a
// scope / frequency counter and adjust.
#define SLOT_PAD_CYCLES 5

// ---- scan geometry ----
const int width = 16;                            // steering steps
const int MAX_WIDTH = 16;
const int REAL_BINS = 64;                        // measured radial bins per column
const int HIDDEN = 30;                           // bins the viewer never draws (zeros sent)
const int SEG_SAMPLES = 64;                      // samples recorded per shot
const int SEGMENTS = 4;                          // 4 * 64 = 256 samples per column
const int BLOCK = (SEG_SAMPLES * SEGMENTS) / REAL_BINS;   // 4 samples per bin
const int BINS_PER_SEG = SEG_SAMPLES / BLOCK;
const uint8_t AVERAGES = 16;                     // shots averaged per segment, max 64
const unsigned int SETTLE_MS = 3;                // quiet time between shots
const long DISPLAY_GAIN = 24;                    // raise if the image is too dark

const float MM_PER_US = 0.172f;                  // one-way range per microsecond (c/2)

// ---- buffers ----
uint8_t  rec[MAX_WIDTH][REAL_BINS];              // 1 KB
uint16_t acc[SEG_SAMPLES];                       // sum of AVERAGES raw 10 bit samples
uint8_t  patD[SLOTS], patB[SLOTS];
uint8_t  maskD = 0, maskB = 0;
uint8_t  bitD[8], bitB[8];

float sampleUs = 13.0f;                          // measured ADC sample interval
float mmPerSample, binMm, startMm;

// ---------------------------------------------------------------- ADC
void adcSetup()
{
  ADMUX  = (1 << REFS1) | (1 << REFS0);          // internal 1.1 V reference, A0, 10 bit
  ADCSRA = (1 << ADEN) | (1 << ADPS2);           // prescaler 16 -> ~77 kHz
}

inline uint16_t adcRead10()
{
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) {}
  return ADC;
}

void calibrateSampleTime()
{
  for (int i = 0; i < 20; i++) adcRead10();      // let the reference settle
  unsigned long t0 = micros();
  for (int i = 0; i < 400; i++) adcRead10();
  unsigned long t1 = micros();
  sampleUs = (t1 - t0) / 400.0f;
  mmPerSample = sampleUs * MM_PER_US;
  binMm = BLOCK * mmPerSample;
  startMm = HIDDEN * binMm;                      // first real bin sits at viewer bin 30
}

// ---------------------------------------------------------------- wave
float stepShift(int step)
{
  return (float)(width / 2 - 1 - step) / (float)width;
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

inline void fireBurst()                          // call with interrupts off
{
  const uint8_t mD = maskD, mB = maskB;
  for (uint8_t p = 0; p < PERIODS; p++)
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

// One shot: burst, wait delayUs after its end, then add SEG_SAMPLES samples to acc.
// Interrupts stay off for the whole shot so the timing is identical every time.
void shot(unsigned int delayUs, bool transmit)
{
  noInterrupts();
  if (transmit) fireBurst();
  delayMicroseconds(delayUs);
  for (uint8_t i = 0; i < SEG_SAMPLES; i++) acc[i] += adcRead10();
  interrupts();
}

void settle()
{
  for (unsigned int k = 0; k < SETTLE_MS; k++) delayMicroseconds(1000);
}

// Delay after the end of the burst so the first sample of segment 'seg' sees the
// echo of range startMm + seg * (SEG_SAMPLES * mmPerSample). The echo of a burst
// is centred half a burst later, hence the BURST_US / 2.
unsigned int segDelayUs(int seg)
{
  float r = startMm + seg * SEG_SAMPLES * mmPerSample;
  float t = r / MM_PER_US - BURST_US / 2.0f;
  return t > 0 ? (unsigned int)t : 0;
}

// ---------------------------------------------------------------- capture
// Mean of the averaged samples (in sum units) and its largest deviation.
long accMean()
{
  unsigned long total = 0;
  for (int i = 0; i < SEG_SAMPLES; i++) total += acc[i];
  return total / SEG_SAMPLES;
}

void captureAngle(int step)
{
  buildPattern(step);
  for (int seg = 0; seg < SEGMENTS; seg++)
  {
    memset(acc, 0, sizeof(acc));
    unsigned int dly = segDelayUs(seg);
    for (uint8_t n = 0; n < AVERAGES; n++)
    {
      shot(dly, true);
      settle();
    }
    long mean = accMean();
    for (int b = 0; b < BINS_PER_SEG; b++)
    {
      long env = 0;
      for (int k = 0; k < BLOCK; k++)
      {
        long y = (long)acc[b * BLOCK + k] - mean;
        if (y < 0) y = -y;
        if (y > env) env = y;
      }
      int bin = seg * BINS_PER_SEG + b;
      // counts * gain, with a gentle boost for far (weaker) echoes
      long v = env * DISPLAY_GAIN * (bin + 16) / ((long)AVERAGES * 32);
      rec[step][bin] = v > 255 ? 255 : (uint8_t)v;
    }
  }
}

// ---------------------------------------------------------------- viewer frame
void print4(unsigned long v)
{
  const char *hex = "0123456789abcdef";
  Serial.write(hex[v & 15]);
}

void print16(unsigned long v)
{
  print4(v >> 12);
  print4(v >> 8);
  print4(v >> 4);
  print4(v);
}

// Frame: width, depth, start, distance (4 hex digits each), then width*depth
// hex digits, column after column. The viewer never draws the first 30 bins,
// so 30 zero bins are sent first and the real data follows.
void sendFrame()
{
  const int D = HIDDEN + REAL_BINS;
  print16(width);
  print16(D);
  print16(0);                                    // start (mm)
  print16((unsigned long)(2.0f * D * binMm));    // distance (mm, round trip)
  for (int j = 0; j < width; j++)
    for (int i = 0; i < D; i++)
      print4(i < HIDDEN ? 0 : (rec[j][i - HIDDEN] >> 4));
  Serial.println();
}

// ---------------------------------------------------------------- receiver check
// Averaged peak deviation in ADC counts (1 count = 1.07 mV) and DC level.
void analyse(float &dcCounts, float &peakCounts)
{
  long mean = accMean();
  long peak = 0;
  for (int i = 0; i < SEG_SAMPLES; i++)
  {
    long y = (long)acc[i] - mean;
    if (y < 0) y = -y;
    if (y > peak) peak = y;
  }
  dcCounts = (float)mean / AVERAGES;
  peakCounts = (float)peak / AVERAGES;
}

void checkReceiver()
{
  float dc, noise, sig;

  memset(acc, 0, sizeof(acc));                   // 1. nothing transmitting
  for (uint8_t n = 0; n < AVERAGES; n++) { shot(0, false); settle(); }
  analyse(dc, noise);

  buildPattern(width / 2 - 1);                   // 2. array firing straight ahead,
  memset(acc, 0, sizeof(acc));                   //    listening right after the burst
  for (uint8_t n = 0; n < AVERAGES; n++) { shot(100, true); settle(); }
  float dc2;
  analyse(dc2, sig);

  Serial.print(F("DC level "));
  Serial.print(dc, 0);
  Serial.print(F(" counts"));
  if (dc < 100 || dc > 800) Serial.print(F("  <- check the bias resistors (expect about 400)"));
  Serial.print(F(" | noise "));
  Serial.print(noise, 1);
  Serial.print(F(" | signal "));
  Serial.print(sig, 1);
  Serial.print(F(" counts peak"));
  Serial.println(sig > 2 * noise + 1 ? F("  OK, receiver hears the array") :
                                       F("  weak: move receiver closer / check wiring"));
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
  DDRD  |= maskD;                                // transmit pins outputs, low
  DDRB  |= maskB;
  PORTD &= ~maskD;
  PORTB &= ~maskB;
  adcSetup();
  delay(20);
  calibrateSampleTime();
#if !VIEWER
  Serial.println(F("Receiver check: A0 = bare receiver transducer"));
  Serial.print(F("ADC sample interval "));
  Serial.print(sampleUs, 2);
  Serial.println(F(" us"));
#endif
}

void loop()
{
  while (Serial.available()) Serial.read();      // viewer commands are not used here
#if VIEWER
  for (int step = 0; step < width; step++) captureAngle(step);
  sendFrame();
#else
  checkReceiver();
  delay(500);
#endif
}
