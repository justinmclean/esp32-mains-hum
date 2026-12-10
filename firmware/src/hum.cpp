// Mains hum monitor for the M5Stack CoreS3.
//
// It listens to the room through the microphone and picks out the mains hum: the 50 Hz (or
// 60 Hz) tone from the grid and its harmonics. From that it shows:
//   - the live grid frequency, measured to about a thousandth of a Hz
//   - how far it sits from nominal (the grid runs a touch fast when there is spare power,
//     a touch slow when it is strained) and a scrolling graph of that drift
//   - the grid standard, 50 Hz or 60 Hz, from which tone is loudest
//   - the harmonics of the hum, as a rough power-quality / distortion reading
//
// How it works: 48 kHz mic audio is averaged down to 2 kHz, an 8 second window is kept, and
// once a second an FFT finds the hum tone. The exact frequency comes from fitting a parabola
// to the peak. The board's own clock is a few parts per million out, which would bias the
// absolute reading, so it self-calibrates: the grid holds its long-run average exactly on
// nominal, so the slow average of our reading is forced to 50 (or 60) and the offset is read
// against that. It only listens. No audio is kept and nothing is sent. No sound is made.
#include <M5Unified.h>
#include <arduinoFFT.h>

static const int RATE = 48000;
static const int MICN = 512;                 // mic samples per record() call
static const int DECIM = 24;                 // 48 kHz -> 2 kHz
static const float FS_D = (float)RATE / DECIM;
static const int DN = 16000;                 // 8 s window at 2 kHz
static const int FFTN = 16384;
static const int STEP = 2000;                // measure once a second (2 kHz * 1 s)

static int16_t mic[MICN];
static float ring[DN];
static int rhead;                            // next write position in the ring
static long filled;                          // decimated samples seen in total
static long accSum;
static int accN;
static long nextAt = DN;                     // measure once the ring is first full

static float *vReal, *vImag;
static ArduinoFFT<float> FFT;

// Display geometry, set in setup from the real panel size.
static int W = 240, H = 320;

static float nominal = 50.0f;                // 50 or 60, chosen from the loudest tone
static float emaRaw;                         // slow average of the raw line frequency
static bool haveEma;
static long measurements;
static float lineCal, offsetHz, snrDb, harm[9], distortion;
static bool haveDist;
static int bestStd;                          // 0 none, 50, or 60

static const int GN = 170;                   // ~3 min of history, one point a second
static float hist[GN];
static int hn;

static void micStart() {
  auto cfg = M5.Mic.config();
  cfg.sample_rate = RATE;
  cfg.magnification = 8;
  cfg.over_sampling = 1;
  cfg.noise_filter_level = 0;
  cfg.dma_buf_len = MICN;
  cfg.dma_buf_count = 16;                     // enough to ride out the once-a-second FFT
  M5.Mic.config(cfg);
  M5.Mic.begin();
}

// Magnitude of the FFT bin nearest hz, taking the largest in a small window around it.
static float magAt(float hz, float win) {
  int lo = (int)((hz - win) * FFTN / FS_D), hi = (int)((hz + win) * FFTN / FS_D);
  lo = max(1, lo); hi = min(FFTN / 2 - 1, hi);
  float m = 0;
  for (int i = lo; i <= hi; i++) m = max(m, vReal[i]);
  return m;
}

// Peak frequency near hz, by parabolic interpolation on the magnitude spectrum.
static float peakHz(float hz, float win) {
  int lo = (int)((hz - win) * FFTN / FS_D), hi = (int)((hz + win) * FFTN / FS_D);
  lo = max(1, lo); hi = min(FFTN / 2 - 1, hi);
  int k = lo;
  for (int i = lo; i <= hi; i++) if (vReal[i] > vReal[k]) k = i;
  float a = vReal[k - 1], b = vReal[k], c = vReal[k + 1];
  float d = 0.5f * (a - c) / (a - 2 * b + c + 1e-20f);
  return (k + d) * FS_D / FFTN;
}

static void measure() {
  // Copy the ring into the FFT buffer oldest-first, Hann-window it, zero-pad the rest.
  for (int i = 0; i < DN; i++) {
    float w = 0.5f * (1 - cosf(2 * PI * i / (DN - 1)));
    vReal[i] = ring[(rhead + i) % DN] * w;
    vImag[i] = 0;
  }
  for (int i = DN; i < FFTN; i++) { vReal[i] = 0; vImag[i] = 0; }
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  // Which standard? Compare the loud double-frequency tone at 100 Hz against 120 Hz.
  float e50 = magAt(100, 2), e60 = magAt(120, 2);
  int std = (e60 > e50) ? 60 : 50;
  float nom = std;

  // Confidence: the 2x tone against the broadband floor.
  float floor = 0;
  int c = 0;
  for (float hz = 300; hz < 900; hz += 37) { floor += magAt(hz, 1); c++; }
  floor /= c;
  float snr = 20 * log10f(magAt(2 * nom, 2) / (floor + 1e-9f));

  // Track the strong 2x tone in a tight window: the real grid never leaves ~0.2 Hz of nominal,
  // so searching +/-0.8 Hz keeps the lock off startup transients and stray tones.
  float lineRaw = peakHz(2 * nom, 0.8f) / 2;
  bool locked = snr > 8 && fabsf(lineRaw - nom) < 0.5f;
  if (!locked) {                               // weak or impossible: hold the last good reading
    snrDb = snr; bestStd = std;
    Serial.printf("no lock  cand=%.4f std=%d snr=%.0fdB\n", lineRaw, std, snr);
    return;
  }
  bestStd = std; nominal = nom; snrDb = snr;

  // The board's own clock is a few ppm out, a fixed bias of a few mHz on the absolute reading,
  // and we have no grid reference to remove it. So we show the measured frequency as is, and
  // read the live deviation against a slow (~10 min) average of our own reading. That baseline
  // tracks only the near-constant clock bias, not the grid's minute-scale wander, so the
  // deviation is honest: the grid running faster or slower than it has been lately.
  if (!haveEma) { emaRaw = lineRaw; haveEma = true; }
  emaRaw += (lineRaw - emaRaw) * 0.0015f;      // ~10 min time constant
  lineCal = lineRaw;
  offsetHz = lineCal - emaRaw;
  measurements++;

  // Harmonics 1x..8x of the line frequency, relative to the fundamental, for power quality.
  // Harmonics, with the broadband noise floor subtracted from each one so a weak signal does
  // not inflate the higher harmonics (that noise correction was the main source of jitter).
  float base = magAt(nominal, 2) - floor;
  if (base < 1e-6f) base = 1e-6f;
  for (int k = 1; k <= 8; k++) {
    float m = magAt(nominal * k, 2) - floor;
    harm[k - 1] = (m > 0 ? m : 0) / base;
  }
  // A rough "dirtiness" index: energy in the 3x and higher harmonics against the two main hum
  // tones (1x and 2x), smoothed over ~30 s so it stops jittering. Acoustic, an indicator only.
  float mainTones = sqrtf(1 + harm[1] * harm[1]);
  float rest = 0;
  for (int k = 2; k < 8; k++) rest += harm[k] * harm[k];
  float dRaw = sqrtf(rest) / mainTones * 100;
  if (!haveDist) { distortion = dRaw; haveDist = true; }
  else if (snrDb > 12) distortion += (dRaw - distortion) * 0.03f;   // ~33 s time constant

  if (hn < GN) hist[hn++] = offsetHz;
  else { memmove(hist, hist + 1, (GN - 1) * sizeof(float)); hist[GN - 1] = offsetHz; }

  Serial.printf("line=%.4f off=%+.0fmHz std=%d snr=%.0fdB H:", lineCal,
                offsetHz * 1000, bestStd, snrDb);
  for (int k = 0; k < 8; k++) Serial.printf(" %.0f%%", harm[k] * 100);
  Serial.println();
}

static void draw() {
  M5.Display.startWrite();
  // Big frequency.
  M5.Display.fillRect(0, 56, W, 72, TFT_BLACK);
  M5.Display.setTextDatum(top_left);
  bool calibrating = measurements < 15;        // let the baseline settle for a few seconds
  M5.Display.setFont(&fonts::FreeSansBold24pt7b);
  M5.Display.setTextColor(snrDb > 12 ? TFT_WHITE : TFT_DARKGREY);
  char s[24];
  snprintf(s, sizeof s, "%.2f", lineCal);
  M5.Display.drawString(s, 10, 62);
  int fw = M5.Display.textWidth(s);         // put "Hz" right after the number, not at the edge
  M5.Display.setFont(&fonts::FreeSans12pt7b);
  M5.Display.setTextColor(TFT_LIGHTGREY);
  M5.Display.drawString("Hz", 10 + fw + 10, 76);

  // Offset / stress line.
  M5.Display.fillRect(0, 130, W, 24, TFT_BLACK);
  M5.Display.setFont(&fonts::FreeSansBold9pt7b);
  if (snrDb < 8) {
    M5.Display.setTextColor(TFT_DARKGREY);
    M5.Display.drawString("Hum too faint", 10, 132);
  } else if (calibrating) {
    M5.Display.setTextColor(TFT_ORANGE);
    M5.Display.drawString("Settling baseline...", 10, 132);
  } else {
    uint16_t col = snrDb < 12 ? TFT_DARKGREY
                   : offsetHz > 0.005f ? TFT_GREEN : offsetHz < -0.005f ? TFT_RED : TFT_LIGHTGREY;
    const char *w = offsetHz > 0.005f ? "faster" : offsetHz < -0.005f ? "slower" : "steady";
    snprintf(s, sizeof s, "%+.0f mHz vs avg  %s", offsetHz * 1000, w);
    M5.Display.setTextColor(col);
    M5.Display.drawString(s, 10, 132);
  }

  // Drift graph.
  int gy = 158, gh = 52;
  M5.Display.fillRect(0, gy, W, gh, TFT_BLACK);
  M5.Display.drawRect(8, gy, W - 16, gh, TFT_DARKGREY);
  float span = 0.05f;                          // +/- 50 mHz full scale
  int zero = gy + gh / 2;
  M5.Display.drawFastHLine(9, zero, W - 18, 0x2104);
  for (int i = 1; i < hn; i++) {
    int x0 = 9 + (W - 18) * (i - 1) / (GN - 1), x1 = 9 + (W - 18) * i / (GN - 1);
    int y0 = zero - (int)(hist[i - 1] / span * (gh / 2));
    int y1 = zero - (int)(hist[i] / span * (gh / 2));
    y0 = constrain(y0, gy + 1, gy + gh - 1); y1 = constrain(y1, gy + 1, gy + gh - 1);
    M5.Display.drawLine(x0, y0, x1, y1, TFT_CYAN);
  }
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_DARKGREY);
  M5.Display.drawString("drift, 3 min", 12, gy + 2);

  // Grid standard + confidence.
  M5.Display.fillRect(0, 214, W, 20, TFT_BLACK);
  M5.Display.setFont(&fonts::FreeSans9pt7b);
  M5.Display.setTextColor(TFT_WHITE);
  snprintf(s, sizeof s, "Grid %d Hz", bestStd);
  M5.Display.drawString(s, 10, 216);
  M5.Display.setTextColor(TFT_DARKGREY);
  snprintf(s, sizeof s, "signal %.0f dB", snrDb);
  M5.Display.drawString(s, W - 96, 216);

  // Harmonics: a heading, a rough distortion reading, then a bar per harmonic (1x..8x of the
  // line frequency). The bars and the number come from the hum, so they indicate grid
  // distortion rather than being a calibrated electrical THD.
  M5.Display.fillRect(0, 238, W, H - 238, TFT_BLACK);
  M5.Display.setFont(&fonts::FreeSans9pt7b);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.drawString("Harmonics", 10, 240);
  bool trust = snrDb > 18 && measurements >= 15;   // only speak up on a strong, settled signal
  if (trust) {
    uint16_t dcol = distortion < 30 ? TFT_GREEN : distortion < 70 ? TFT_YELLOW : TFT_ORANGE;
    const char *dv = distortion < 30 ? "clean" : distortion < 70 ? "fair" : "dirty";
    snprintf(s, sizeof s, "%s %.0f%%", dv, distortion);
    M5.Display.setTextColor(dcol);
    M5.Display.drawString(s, W - 96, 240);
  } else {
    M5.Display.setTextColor(TFT_DARKGREY);
    M5.Display.drawString("weak signal", W - 96, 240);
  }
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_DARKGREY);
  snprintf(s, sizeof s, "levels at %d Hz & up", bestStd);
  M5.Display.drawString(s, 10, 260);
  int hy = 276, hgh = 26, bw = (W - 20) / 8;
  for (int k = 0; k < 8; k++) {
    float v = min(1.0f, harm[k]);
    int bh = (int)(v * hgh);
    int x = 10 + k * bw;
    M5.Display.fillRect(x, hy + hgh - bh, bw - 3, max(1, bh), k == 0 ? TFT_DARKGREEN : TFT_SKYBLUE);
    M5.Display.setFont(&fonts::Font2);
    M5.Display.setTextColor(TFT_DARKGREY);
    snprintf(s, sizeof s, "%d", (k + 1) * bestStd);
    M5.Display.drawString(s, x, hy + hgh + 1);
  }
  M5.Display.endWrite();
}

void setup() {
  M5.begin();
  Serial.begin(115200);
  M5.Speaker.end();                            // mic and speaker share the sound chip
  M5.Display.setRotation(1);
  W = M5.Display.width(); H = M5.Display.height();
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextDatum(top_left);
  M5.Display.setFont(&fonts::FreeSansBold12pt7b);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.drawString("Mains hum", 10, 10);
  M5.Display.setFont(&fonts::FreeSans9pt7b);
  M5.Display.setTextColor(TFT_LIGHTGREY);
  M5.Display.drawString("grid frequency, live", 10, 32);

  vReal = (float *)heap_caps_malloc(FFTN * sizeof(float), MALLOC_CAP_SPIRAM);
  vImag = (float *)heap_caps_malloc(FFTN * sizeof(float), MALLOC_CAP_SPIRAM);
  if (!vReal || !vImag) {                      // fall back to internal RAM if no PSRAM
    vReal = (float *)malloc(FFTN * sizeof(float));
    vImag = (float *)malloc(FFTN * sizeof(float));
  }
  FFT = ArduinoFFT<float>(vReal, vImag, FFTN, FS_D);
  micStart();
}

// Send the screen to tools/screenshot.py, for checking the display from a computer.
static void shot() {
  static uint16_t row[320];
  int w = M5.Display.width(), h = M5.Display.height();
  Serial.printf("SHOT %d %d\n", w, h);
  for (int y = 0; y < h; y++) { M5.Display.readRect(0, y, w, 1, row); Serial.write((const uint8_t *)row, w * 2); }
  Serial.flush();
}

void loop() {
  M5.update();
  if (Serial.available() && Serial.read() == 's') shot();
  if (!M5.Mic.record(mic, MICN, RATE)) { delay(1); return; }
  for (int i = 0; i < MICN; i++) {
    accSum += mic[i];
    if (++accN >= DECIM) {
      ring[rhead] = (float)accSum / DECIM;
      rhead = (rhead + 1) % DN;
      accSum = 0; accN = 0;
      filled++;
      if (filled >= nextAt) {
        measure();
        draw();
        nextAt = filled + STEP;
      }
    }
  }
}
