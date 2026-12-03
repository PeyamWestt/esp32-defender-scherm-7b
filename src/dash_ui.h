// dash_ui.h - Defender 110 dashboard drawing code for a 1024 x 600 panel.
// No hardware in here: it only draws into `gfx` and reads the state variables below,
// so the same file can be compiled on a PC to preview the layout.
//
// The design was made on a 1280 x 800 canvas. Positions are converted with
//   px() = x * 0.8   py() = y * 0.75   ps() = sizes * 0.75
// so every dial stays a perfect circle on the 1024 x 600 screen.
#pragma once
#include <Arduino_GFX.h>
#include <math.h>
#include "defender_fonts.h"

extern Arduino_GFX *gfx;            // the off-screen canvas (defined in the .ino)

constexpr int16_t LCD_W = 1024;
constexpr int16_t LCD_H = 600;

#define DEG_SIGN "\xC2\xB0"
#define DEG_C    "\xC2\xB0" "C"
#define MID_DOT  "\xC2\xB7"
#define HALF_CH  "1/2"

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
constexpr uint16_t C_BG      = rgb(19, 18, 17);
constexpr uint16_t C_FRAME   = rgb(52, 50, 46);
constexpr uint16_t C_FRAME2  = rgb(34, 33, 31);
constexpr uint16_t C_FACE    = rgb(11, 11, 11);
constexpr uint16_t C_BLACK   = rgb(0, 0, 0);
constexpr uint16_t C_WHITE   = rgb(240, 240, 240);
constexpr uint16_t C_CREAM   = rgb(238, 236, 228);   // warm white numerals
constexpr uint16_t C_ORANGE  = rgb(255, 96, 18);
constexpr uint16_t C_ORANGE_D= rgb(105, 46, 14);
constexpr uint16_t C_TEAL    = rgb(38, 200, 168);
constexpr uint16_t C_AMBER   = rgb(242, 172, 40);
constexpr uint16_t C_RED     = rgb(208, 44, 38);
constexpr uint16_t C_BLUE    = rgb(58, 120, 222);
constexpr uint16_t C_GREEN   = rgb(70, 210, 95);
constexpr uint16_t C_YELLOW  = rgb(255, 210, 40);
constexpr uint16_t C_GREY    = rgb(150, 146, 136);
constexpr uint16_t C_DIM     = rgb(86, 83, 76);
constexpr uint16_t C_TRACK   = rgb(54, 54, 49);
constexpr uint16_t C_BOXF    = rgb(26, 25, 23);
constexpr uint16_t C_BOXB    = rgb(104, 99, 84);
constexpr uint16_t C_HUB     = rgb(112, 115, 122);

// Header text (edit to taste)
#define DASH_TITLE    "BMW E34"
#define DASH_SUBTITLE "5 SERIES  " "\xC2\xB7" "  1988-1995"

// ---------------------------------------------------------------------------------
// STATE (written by the CAN decoder / demo mode, read by the drawing code)
// ---------------------------------------------------------------------------------
// frame 0x700
char    gear = '-', gmode = '-', gsel = 0;
int8_t  driveModeRaw = -1, gboxMode = -1;
uint8_t toil = 0, eoil = 0, vss = 0;
// frame 0x701
float coolantC = 0, oilBar = 0, fuelBar = 0;
// frame 0x702
uint16_t rpmValue = 0;
uint8_t  lpgPct = 0, petPct = 0;
float    battV = 0;
uint8_t  statusFlags = 0;
// frame 0x703
uint8_t  lpgL = 0, petL = 0;
float    lpgL100 = 0, petL100 = 0;
uint16_t lpgRange = 0, petRange = 0;
// frame 0x704
int8_t   pitchDeg = 0, rollDeg = 0;
float    gLat = 0, gLong = 0;
uint16_t headingDeg = 0;
int8_t   ambientC = 0;
uint16_t altitudeM = 0;

constexpr uint8_t FLAG_LPG_ON = 0x01, FLAG_LOCKUP = 0x02, FLAG_DIFF = 0x04, FLAG_LOW = 0x08,
                  FLAG_OIL = 0x10, FLAG_BATT = 0x20, FLAG_ABS = 0x40;

constexpr int8_t MODE_PARK = 0, MODE_REVERSE = 1, MODE_NEUTRAL = 2, MODE_DRIVE = 4, MODE_MANUAL = 5;

struct UiLive { bool main, extra, eng, fuel, motion; };
UiLive uiLive = {};
struct UiTime { bool ok; uint8_t h, m, s, wday, mday, mon; };
UiTime uiTime = {};

// UI / system state shared with the sketch
uint8_t  currentPage = 0;
constexpr uint8_t PAGE_COUNT = 4;
bool     brightnessMenu = false;
uint8_t  brightnessValue = 200;
bool     touchOk = true;
volatile bool setupMode = false;
bool     cfgHasSsid = false;
volatile bool wifiUp = false;
float    wfHold = 0, clHold = 0;          // 0..1 hold progress of the WF / CL buttons
uint16_t canRxErr = 0;

constexpr uint8_t OBD_IDLE = 0, OBD_WAIT = 1, OBD_DONE = 2, OBD_NOREPLY = 3, OBD_CLEARED = 4, OBD_REFUSED = 5;
constexpr uint8_t DTC_MAX = 16;
uint8_t obdState = OBD_IDLE;
char    dtcList[DTC_MAX][6];
uint8_t dtcCount = 0;

// framebuffer access for the static-background cache
uint16_t *uiFb = nullptr;       // canvas framebuffer
uint16_t *uiBg = nullptr;       // copy of the finished static page 1 background
bool      uiBgValid = false;

// ---------------------------------------------------------------------------------
// LAYOUT HELPERS
// ---------------------------------------------------------------------------------
static inline int16_t px(float v) { return (int16_t)(v * 0.8f + 0.5f); }
static inline int16_t py(float v) { return (int16_t)(v * 0.75f + 0.5f); }
static inline int16_t ps(float v) { return (int16_t)(v * 0.75f + 0.5f); }
static inline float   rad(float d) { return d * 0.017453292f; }
static inline int16_t polX(int16_t cx, float r, float a) { return cx + (int16_t)lroundf(r * sinf(rad(a))); }
static inline int16_t polY(int16_t cy, float r, float a) { return cy - (int16_t)lroundf(r * cosf(rad(a))); }
static inline float   clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Touch zones (screen pixels)
constexpr int16_t BRIGHT_ZONE_W = 150, BRIGHT_ZONE_H = 70;   // tap the clock corner
constexpr int16_t TX_BTN_X = 940, TX_BTN_Y = 56, TX_BTN_R = 24;          // page 2 only
constexpr int16_t LEFT_BTN_X = 90,  LEFT_BTN_Y = 510, BTN_R = 28;        // WF (clock) / SC (codes)
constexpr int16_t RIGHT_BTN_X = 934, RIGHT_BTN_Y = 510;                  // CL (codes)
constexpr int16_t SLIDER_X1 = 262, SLIDER_X2 = 762, SLIDER_Y = 330, SLIDER_HIT = 50;

// ---------------------------------------------------------------------------------
// PRIMITIVES
// ---------------------------------------------------------------------------------
// ---------------------------------------------------------------------------------
// ANTI-ALIASED PRIMITIVES. They blend straight into the canvas framebuffer (uiFb) using
// pixel coverage, which removes the stair-stepped edges of the normal GFX shapes.
// ---------------------------------------------------------------------------------
static inline uint8_t cv(float c) { return c <= 0 ? 0 : (c >= 1 ? 255 : (uint8_t)(c * 255.0f + 0.5f)); }
static inline float   cl01(float c) { return c < 0 ? 0 : (c > 1 ? 1 : c); }

static inline void blendPx(int x, int y, uint16_t c, uint8_t a) {
  if ((unsigned)x >= (unsigned)LCD_W || (unsigned)y >= (unsigned)LCD_H || a == 0) return;
  uint16_t *p = &uiFb[y * LCD_W + x];
  if (a == 255) { *p = c; return; }
  const uint32_t s = (c | ((uint32_t)c << 16)) & 0x07E0F81F;
  const uint32_t d = (*p | ((uint32_t)*p << 16)) & 0x07E0F81F;
  const uint32_t al = (a + 4) >> 3;                       // 0..32
  uint32_t r = (((s - d) * al) >> 5) + d;
  r &= 0x07E0F81F;
  *p = (uint16_t)(r | (r >> 16));
}

void aaDisc(float cx, float cy, float r, uint16_t col) {
  if (!uiFb || r <= 0) return;
  const float ri = r - 1.0f, ri2 = ri > 0 ? ri * ri : -1.0f;
  const int y0 = (int)floorf(cy - r - 1), y1 = (int)ceilf(cy + r + 1);
  for (int y = y0; y <= y1; ++y) {
    if (y < 0 || y >= LCD_H) continue;
    const float dy = y - cy;
    const float ro2 = (r + 1) * (r + 1) - dy * dy;
    if (ro2 < 0) continue;
    const int hw = (int)ceilf(sqrtf(ro2));
    const int xa = (int)floorf(cx) - hw - 1, xb = (int)ceilf(cx) + hw + 1;
    for (int x = xa; x <= xb; ++x) {
      if (x < 0 || x >= LCD_W) continue;
      const float dx = x - cx, d2 = dx * dx + dy * dy;
      if (d2 <= ri2) { uiFb[y * LCD_W + x] = col; continue; }
      const float c = r - sqrtf(d2) + 0.5f;
      if (c > 0) blendPx(x, y, col, cv(c));
    }
  }
}

// ring between radius r1 and r2 (full circle)
void aaRing(float cx, float cy, float r1, float r2, uint16_t col) {
  if (!uiFb) return;
  const int y0 = (int)floorf(cy - r2 - 1), y1 = (int)ceilf(cy + r2 + 1);
  const int x0 = (int)floorf(cx - r2 - 1), x1 = (int)ceilf(cx + r2 + 1);
  const float lo = r1 - 1 > 0 ? (r1 - 1) * (r1 - 1) : -1, hi = (r2 + 1) * (r2 + 1);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float dx = x - cx, dy = y - cy, d2 = dx * dx + dy * dy;
      if (d2 < lo || d2 > hi) continue;
      const float d = sqrtf(d2);
      const float c = fminf(cl01(d - r1 + 0.5f), cl01(r2 - d + 0.5f));
      if (c > 0) blendPx(x, y, col, cv(c));
    }
}
void aaCircle(float cx, float cy, float r, uint16_t col, float w = 1.3f) { aaRing(cx, cy, r - w * 0.5f, r + w * 0.5f, col); }

// Thick arc (angles in degrees, clockwise from 12 o'clock)
void arcBand(float cx, float cy, float r1, float r2, float a0, float a1, uint16_t col) {
  if (!uiFb || a1 <= a0) return;
  const float span = a1 - a0;
  if (span >= 359.5f) { aaRing(cx, cy, r1, r2, col); return; }
  const int y0 = (int)floorf(cy - r2 - 1), y1 = (int)ceilf(cy + r2 + 1);
  const int x0 = (int)floorf(cx - r2 - 1), x1 = (int)ceilf(cx + r2 + 1);
  const float lo = r1 - 1 > 0 ? (r1 - 1) * (r1 - 1) : -1, hi = (r2 + 1) * (r2 + 1);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float dx = x - cx, dy = y - cy, d2 = dx * dx + dy * dy;
      if (d2 < lo || d2 > hi) continue;
      const float d = sqrtf(d2);
      const float cr = fminf(cl01(d - r1 + 0.5f), cl01(r2 - d + 0.5f));
      if (cr <= 0) continue;
      float th = atan2f(dx, -dy) * 57.2957795f - a0;          // degrees from the start edge
      while (th < 0.0f) th += 360.0f;
      while (th >= 360.0f) th -= 360.0f;
      const float md = th <= span ? fminf(th, span - th) : -fminf(th - span, 360.0f - th);   // + inside, - outside
      const float m = md * 0.0174533f * (d > 1 ? d : 1);   // edge distance in px
      const float c = cr * cl01(m + 0.5f);
      if (c > 0) blendPx(x, y, col, cv(c));
    }
}
void ringSegAA(int16_t cx, int16_t cy, float r1, float r2, float a0, float a1, uint16_t c) { arcBand(cx, cy, r1, r2, a0, a1, c); }

// convex polygon (any winding)
void aaPoly(const float *p, int n, uint16_t col) {
  if (!uiFb || n < 3) return;
  float minx = p[0], maxx = p[0], miny = p[1], maxy = p[1], area = 0;
  for (int i = 0; i < n; ++i) {
    const int j = (i + 1) % n;
    minx = fminf(minx, p[2 * i]); maxx = fmaxf(maxx, p[2 * i]);
    miny = fminf(miny, p[2 * i + 1]); maxy = fmaxf(maxy, p[2 * i + 1]);
    area += p[2 * i] * p[2 * j + 1] - p[2 * j] * p[2 * i + 1];
  }
  const float sg = area >= 0 ? 1.0f : -1.0f;
  for (int y = (int)floorf(miny) - 1; y <= (int)ceilf(maxy) + 1; ++y) {
    if (y < 0 || y >= LCD_H) continue;
    for (int x = (int)floorf(minx) - 1; x <= (int)ceilf(maxx) + 1; ++x) {
      if (x < 0 || x >= LCD_W) continue;
      float m = 1e9f;
      for (int i = 0; i < n; ++i) {
        const int j = (i + 1) % n;
        const float ex = p[2 * j] - p[2 * i], ey = p[2 * j + 1] - p[2 * i + 1];
        const float L = sqrtf(ex * ex + ey * ey);
        if (L < 0.01f) continue;
        const float dd = sg * (ex * (y - p[2 * i + 1]) - ey * (x - p[2 * i])) / L;
        if (dd < m) m = dd;
        if (m < -1.0f) break;
      }
      const float c = m + 0.5f;
      if (c > 0) blendPx(x, y, col, cv(c));
    }
  }
}
void aaTri(float x0, float y0, float x1, float y1, float x2, float y2, uint16_t c) {
  const float p[6] = { x0, y0, x1, y1, x2, y2 };
  aaPoly(p, 3, c);
}

void aaLine(float x0, float y0, float x1, float y1, float w, uint16_t col) {
  if (!uiFb) return;
  const float dx = x1 - x0, dy = y1 - y0, L = sqrtf(dx * dx + dy * dy);
  if (L < 0.5f) return;
  const float ux = dx / L, uy = dy / L, hw = w * 0.5f;
  const int xa = (int)floorf(fminf(x0, x1) - hw - 1), xb = (int)ceilf(fmaxf(x0, x1) + hw + 1);
  const int ya = (int)floorf(fminf(y0, y1) - hw - 1), yb = (int)ceilf(fmaxf(y0, y1) + hw + 1);
  for (int y = ya; y <= yb; ++y)
    for (int x = xa; x <= xb; ++x) {
      const float vx = x - x0, vy = y - y0;
      const float t = vx * ux + vy * uy, pr = fabsf(-vx * uy + vy * ux);
      const float c = cl01(hw - pr + 0.5f) * cl01(fminf(t, L - t) + 0.5f);
      if (c > 0) blendPx(x, y, col, cv(c));
    }
}
void thickLine(float x0, float y0, float x1, float y1, float w, uint16_t c) { aaLine(x0, y0, x1, y1, w, c); }

void tickAt(int16_t cx, int16_t cy, float r1, float r2, float a, float w, uint16_t c) {
  aaLine(cx + r1 * sinf(rad(a)), cy - r1 * cosf(rad(a)), cx + r2 * sinf(rad(a)), cy - r2 * cosf(rad(a)), w, c);
}

static float sdRR(float px_, float py_, float hx, float hy, float r) {
  const float qx = fabsf(px_) - (hx - r), qy = fabsf(py_) - (hy - r);
  const float ox = qx > 0 ? qx : 0, oy = qy > 0 ? qy : 0;
  float m = qx > qy ? qx : qy; if (m > 0) m = 0;
  return sqrtf(ox * ox + oy * oy) + m - r;
}
// rounded rectangle with a border (bw = border width); border==fill gives a plain fill
void aaRoundRect(float cx, float cy, float w, float h, float r, uint16_t border, uint16_t fill, float bw = 1.3f) {
  if (!uiFb) return;
  const float hx = w * 0.5f, hy = h * 0.5f;
  if (r > hy) r = hy;
  for (int y = (int)floorf(cy - hy - 1); y <= (int)ceilf(cy + hy + 1); ++y)
    for (int x = (int)floorf(cx - hx - 1); x <= (int)ceilf(cx + hx + 1); ++x) {
      if (x < 0 || y < 0 || x >= LCD_W || y >= LCD_H) continue;
      const float sd = sdRR(x - cx, y - cy, hx, hy, r);
      const float co = cl01(0.5f - sd);
      if (co <= 0) continue;
      const float ci = cl01(0.5f - (sd + bw));
      if (ci >= 1.0f) { uiFb[y * LCD_W + x] = fill; continue; }
      blendPx(x, y, border, cv(co));
      if (ci > 0) blendPx(x, y, fill, cv(ci));
    }
}

static uint16_t mix565(uint16_t a, uint16_t b, float t) {   // t=0 -> a, t=1 -> b
  const int ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
  const int br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
  return (uint16_t)(((int)(ar + (br - ar) * t) << 11) | ((int)(ag + (bg - ag) * t) << 5) | (int)(ab + (bb - ab) * t));
}

// Dark graphite bezel with a soft highlight (E34 clusters have black surrounds)
void chromeRing(int16_t cx, int16_t cy, float rOut, float rIn) {
  aaDisc(cx, cy, rOut + 1, rgb(16, 16, 18));
  const int y0 = (int)floorf(cy - rOut - 1), y1 = (int)ceilf(cy + rOut + 1);
  const int x0 = (int)floorf(cx - rOut - 1), x1 = (int)ceilf(cx + rOut + 1);
  const float lo = (rIn - 1) * (rIn - 1), hi = (rOut + 1) * (rOut + 1);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float dx = x - cx, dy = y - cy, d2 = dx * dx + dy * dy;
      if (d2 < lo || d2 > hi) continue;
      const float d = sqrtf(d2);
      const float c = fminf(cl01(d - rIn + 0.5f), cl01(rOut - d + 0.5f));
      if (c <= 0) continue;
      const float ang = atan2f(dx, -dy);                          // radians, clockwise from up
      float b = 0.5f + 0.5f * cosf(2.0f * (ang + 0.7853982f));   // bright top-left / bottom-right
      b = b * b * 0.9f + 0.1f;
      blendPx(x, y, mix565(rgb(30, 30, 33), rgb(122, 122, 130), b), cv(c));
    }
  aaCircle(cx, cy, rIn, rgb(18, 18, 20), 1.2f);
}

// --- text (anti-aliased bitmap fonts) ----------------------------------------------
static inline const AAGlyph *glyphFor(const AAFont *f, uint8_t c) {
  if (c < f->first || c > f->last) return nullptr;
  return &f->glyph[c - f->first];
}
// next character of a UTF-8 string (only the Latin-1 range is in the fonts)
static inline uint8_t nextChar(const char *&s) {
  uint8_t c = (uint8_t)*s++;
  if (c == 0xC2 && *s) c = (uint8_t)*s++;
  return c;
}
// x1 = left edge of the ink relative to the origin, w = ink width
static void txtBounds(const AAFont *f, const char *s, int &x1, int &w) {
  int x = 0, mn = 100000, mx = -100000;
  while (*s) {
    const AAGlyph *g = glyphFor(f, nextChar(s));
    if (!g) continue;
    if (g->w) { mn = min(mn, x + g->xo); mx = max(mx, x + g->xo + g->w); }
    x += g->adv;
  }
  if (mn > mx) { mn = 0; mx = x; }
  x1 = mn; w = mx - mn;
}
static void aaText(const AAFont *f, const char *s, int x, int base, uint16_t col) {
  if (!uiFb) return;
  while (*s) {
    const AAGlyph *g = glyphFor(f, nextChar(s));
    if (!g) continue;
    for (int j = 0; j < g->h; ++j) {
      const int yy = base + g->yo + j;
      if (yy < 0 || yy >= LCD_H) continue;
      uint32_t k = g->off + (uint32_t)j * g->w;
      for (int i = 0; i < g->w; ++i, ++k) {
        const uint8_t n = (f->bits[k >> 1] >> ((k & 1) ? 0 : 4)) & 0x0F;
        if (n) blendPx(x + g->xo + i, yy, col, n == 15 ? 255 : n * 17);
      }
    }
    x += g->adv;
  }
}
// Vertical position uses the height of a digit so changing numbers never jump.
static int refBase(const AAFont *f, int cy) {
  const AAGlyph *g = glyphFor(f, '8');
  return cy - g->yo - g->h / 2;
}
void txtL(const AAFont *f, const char *s, int16_t x, int16_t cy, uint16_t c) {   // left aligned (origin), centred on cy
  aaText(f, s, x, refBase(f, cy), c);
}
void txtC(const AAFont *f, const char *s, int16_t cx, int16_t cy, uint16_t c) {  // centred both ways
  int x1, w; txtBounds(f, s, x1, w);
  aaText(f, s, cx - w / 2 - x1, refBase(f, cy), c);
}
void txtR(const AAFont *f, const char *s, int16_t xr, int16_t cy, uint16_t c) {  // right aligned
  int x1, w; txtBounds(f, s, x1, w);
  aaText(f, s, xr - w - x1, refBase(f, cy), c);
}

void pill(int16_t cx, int16_t cy, int16_t w, int16_t h, uint16_t border, uint16_t fill) {
  aaRoundRect(cx, cy, w, h, 4, border, fill, 1.3f);
}

// ---------------------------------------------------------------------------------
// STATIC PART OF PAGE 1 (drawn once, then cached)
// ---------------------------------------------------------------------------------
// --- big tachometer ---
constexpr float TACH_A0 = -135.0f, TACH_PER_K = 45.0f;       // 0 rpm at -135 deg, 45 deg per 1000 rpm
static inline float tachAngle(float k) { return TACH_A0 + k * TACH_PER_K; }

static int16_t TCX() { return px(640); }
static int16_t TCY() { return py(350); }
static inline int16_t tx(float dx) { return TCX() + ps(dx); }   // offsets from the tach centre
static inline int16_t ty(float dy) { return TCY() + ps(dy); }

void drawTachStatic() {
  const int16_t cx = TCX(), cy = TCY();
  chromeRing(cx, cy, ps(267), ps(251));
  aaDisc(cx, cy, ps(251), C_FACE);

  // red zone 5.2 - 6.0 on the outer edge
  arcBand(cx, cy, ps(224), ps(246), tachAngle(5.2f), tachAngle(6.0f), rgb(198, 40, 34));
  for (float k = 5.4f; k < 5.9f; k += 0.2f) tickAt(cx, cy, ps(224), ps(246), tachAngle(k), 1.5f, rgb(235, 235, 235));

  // ticks every 200 rpm, long ones every 1000
  for (int i = 0; i <= 30; ++i) {
    const float a = tachAngle(i * 0.2f);
    if (i % 5 == 0) tickAt(cx, cy, ps(208), ps(242), a, 3.2f, C_CREAM);
    else            tickAt(cx, cy, ps(226), ps(242), a, 1.8f, C_CREAM);
  }
  // numerals
  char b[4];
  for (int k = 0; k <= 6; ++k) {
    snprintf(b, sizeof b, "%d", k);
    const float a = tachAngle((float)k);
    txtC(&F_NUM_XL, b, polX(cx, ps(165), a), polY(cy, ps(165), a), C_CREAM);
  }
  txtC(&F_COND_24, "RPM x 1000", cx, ty(-82), rgb(122, 119, 110));

  // gear box + selector strip + speed box (frames only, text is dynamic)
  pill(cx, ty(98), ps(115), ps(65), C_BOXB, C_BOXF);
  pill(cx, ty(190), ps(148), ps(39), C_BOXB, C_BOXF);
  static const char sel[6] = { 'P', 'R', 'N', 'D', 'S', 'M' };
  for (int i = 0; i < 6; ++i) {
    char s[2] = { sel[i], 0 };
    txtC(&F_COND_14, s, tx(-63 + i * 25.5f), ty(147), C_DIM);
  }
}

// --- LPG / PETROL double fuel gauge (left) ---
static int16_t FCX() { return px(205); }
static int16_t FCY() { return py(270); }
constexpr float FUEL_E = 138.0f, FUEL_F = 40.0f;           // arc ends (degrees), mirrored for the left side
static inline float fuelAngle(int side, float pct) {      // side -1 = LPG (left), +1 = petrol (right)
  const float a = FUEL_E - (FUEL_E - FUEL_F) * clampf(pct, 0, 100) / 100.0f;
  return side * a;
}

void drawFuelStatic() {
  const int16_t cx = FCX(), cy = FCY();
  chromeRing(cx, cy, ps(160), ps(147));
  aaDisc(cx, cy, ps(147), C_FACE);
  // empty tracks
  arcBand(cx, cy, ps(121), ps(136), -FUEL_E, -FUEL_F, C_TRACK);
  arcBand(cx, cy, ps(121), ps(136), FUEL_F, FUEL_E, C_TRACK);
  // F / 1/2 / E
  txtC(&F_NUM_S, "F", cx + ps(-55), cy + ps(-68), C_CREAM);
  txtC(&F_NUM_S, "F", cx + ps(55),  cy + ps(-68), C_CREAM);
  txtC(&F_NUM_S, HALF_CH, cx + ps(-96), cy + ps(-2), C_CREAM);
  txtC(&F_NUM_S, HALF_CH, cx + ps(94),  cy + ps(-2), C_CREAM);
  txtC(&F_NUM_S, "E", cx + ps(-55), cy + ps(63), C_CREAM);
  txtC(&F_NUM_S, "E", cx + ps(55),  cy + ps(63), C_CREAM);
  txtC(&F_COND_14, "FUEL", cx, cy + ps(-72), C_DIM);
  txtC(&F_COND_14, "LPG", cx + ps(-53), cy + ps(-7), C_TEAL);
  txtC(&F_COND_14, "PETROL", cx + ps(52), cy + ps(-7), C_AMBER);
}

// --- four small gauges on the right ---
struct SmallGauge {
  float cx, cy;                 // design coordinates
  const char *name, *unit;
  float vmin, vmax;
  uint8_t nLab; float lab[4];
  float blueA, blueB, redA, redB;   // zones in value units (blueB<=blueA means none)
};
static const SmallGauge GAUGES[4] = {
  { 985, 205, "WATER",     DEG_C, 40, 130, 4, { 40, 70, 100, 130 },  40, 60, 105, 130 },
  { 1163, 205, "OIL",      DEG_C, 50, 150, 3, { 50, 100, 150, 0 },    0,  0, 130, 150 },
  { 985, 445, "OIL PRESS", "bar", 0, 6,    4, { 0, 2, 4, 6 },         0,  1, 5.5f, 6 },
  { 1163, 445, "ATF",      DEG_C, 20, 140, 3, { 20, 80, 140, 0 },     0,  0, 120, 140 },
};
static inline float gaugeAngle(const SmallGauge &g, float v) {
  return -135.0f + 270.0f * clampf((v - g.vmin) / (g.vmax - g.vmin), 0, 1);
}
static inline int16_t GX(const SmallGauge &g) { return px(g.cx); }
static inline int16_t GY(const SmallGauge &g) { return py(g.cy); }

void drawSmallGaugeStatic(const SmallGauge &g) {
  const int16_t cx = GX(g), cy = GY(g);
  chromeRing(cx, cy, ps(86), ps(78));
  aaDisc(cx, cy, ps(78), C_FACE);
  if (g.blueB > g.blueA) arcBand(cx, cy, ps(67), ps(73), gaugeAngle(g, g.blueA), gaugeAngle(g, g.blueB), C_BLUE);
  if (g.redB > g.redA)   arcBand(cx, cy, ps(67), ps(73), gaugeAngle(g, g.redA),  gaugeAngle(g, g.redB),  C_RED);
  for (int i = 0; i <= 18; ++i) {                       // minor ticks every 15 degrees
    const float a = -135.0f + 15.0f * i;
    tickAt(cx, cy, ps(68), ps(74), a, 1.0f, rgb(120, 116, 106));
  }
  char b[8];
  for (uint8_t i = 0; i < g.nLab; ++i) {
    const float a = gaugeAngle(g, g.lab[i]);
    tickAt(cx, cy, ps(63), ps(75), a, 2.0f, C_CREAM);
    if (g.vmax - g.vmin <= 7) snprintf(b, sizeof b, "%d", (int)g.lab[i]);
    else snprintf(b, sizeof b, "%d", (int)g.lab[i]);
    txtC(&F_NUM_S, b, polX(cx, ps(52), a), polY(cy, ps(52), a), C_CREAM);
  }
  txtC(&F_COND_14, g.name, cx, cy + ps(-27), C_DIM);
  txtC(&F_COND_14, g.unit, cx, cy + ps(8), C_DIM);
  pill(cx, cy + ps(45), ps(50), ps(17), C_BOXB, C_BOXF);
}

// --- pitch / roll / g-force / compass / lamps (bottom row) ---
constexpr float PITCH_CX = 150, ROLL_CX = 360, GF_CX = 690, BOT_CY = 710;
void drawBottomStatic() {
  gfx->drawFastHLine(px(40), py(620), px(1240) - px(40), rgb(46, 44, 40));

  // pitch + roll dials
  const float cxs[2] = { PITCH_CX, ROLL_CX };
  for (int d = 0; d < 2; ++d) {
    const int16_t cx = px(cxs[d]), cy = py(BOT_CY);
    chromeRing(cx, cy, ps(75), ps(68));
    aaDisc(cx, cy, ps(68), C_FACE);
    // brown "ground" at the bottom of the dial
    const int16_t gy0 = cy + ps(14), R = ps(68);
    for (int16_t y = gy0; y <= cy + R; ++y) {
      const int16_t dy = y - cy;
      const int16_t hw = (int16_t)sqrtf((float)(R * R - dy * dy));
      gfx->drawFastHLine(cx - hw, y, 2 * hw + 1, rgb(48, 34, 22));
    }
    for (int s = -1; s <= 1; s += 2)
      for (int k = -4; k <= 4; ++k) {
        const float a = (s > 0 ? 90.0f : 270.0f) + k * 10.0f;
        tickAt(cx, cy, ps(57), ps(66), a, 1.5f, (k <= -3 || k >= 3) ? C_RED : C_CREAM);
      }
  }
  txtC(&F_COND_14, "PITCH", px(PITCH_CX), py(624), C_DIM);
  txtC(&F_COND_14, "ROLL",  px(ROLL_CX),  py(624), C_DIM);

  // g-force radar
  {
    const int16_t cx = px(GF_CX), cy = py(BOT_CY);
    chromeRing(cx, cy, ps(75), ps(68));
    aaDisc(cx, cy, ps(68), C_FACE);
    aaCircle(cx, cy, ps(22), rgb(55, 55, 52));
    aaCircle(cx, cy, ps(45), rgb(55, 55, 52));
    aaCircle(cx, cy, ps(66), rgb(55, 55, 52));
    gfx->drawFastHLine(cx - ps(66), cy, 2 * ps(66), rgb(55, 55, 52));
    gfx->drawFastVLine(cx, cy - ps(66), 2 * ps(66), rgb(55, 55, 52));
    txtC(&F_COND_14, "G-FORCE", px(795), py(719), C_DIM);
  }

  // compass frame
  pill((px(880) + px(1120)) / 2, py(708), px(1120) - px(880), py(748) - py(668), C_BOXB, C_BG);

  // lamp labels
  txtC(&F_COND_14, "DIFF", px(1150), py(711), C_GREY);
  txtC(&F_COND_14, "LOW",  px(1194), py(711), C_GREY);
  txtC(&F_COND_14, "OIL",  px(1238), py(711), C_GREY);
  txtC(&F_COND_14, "BATT", px(1150), py(768), C_GREY);
  txtC(&F_COND_14, "ABS",  px(1194), py(768), C_GREY);
}

void drawPageFrame() {
  gfx->fillScreen(C_BG);
  aaRoundRect(LCD_W / 2, LCD_H / 2, LCD_W - 10, LCD_H - 10, 14, C_FRAME, C_BG, 1.3f);
  for (int x = 18; x < LCD_W - 18; x += 8) {
    gfx->drawFastHLine(x, 11, 4, C_FRAME2);
    gfx->drawFastHLine(x, LCD_H - 12, 4, C_FRAME2);
  }
  for (int y = 18; y < LCD_H - 18; y += 8) {
    gfx->drawFastVLine(11, y, 4, C_FRAME2);
    gfx->drawFastVLine(LCD_W - 12, y, 4, C_FRAME2);
  }
}

// BMW-style roundel: black ring, blue/white quadrants
void drawRoundel(int16_t cx, int16_t cy, int16_t r) {
  aaDisc(cx, cy, r + 2, rgb(150, 150, 156));
  aaDisc(cx, cy, r + 1, C_BLACK);
  const int16_t ri = r - 2;
  aaDisc(cx, cy, ri, C_WHITE);
  arcBand(cx, cy, 0, ri, 270, 360, rgb(30, 110, 205));
  arcBand(cx, cy, 0, ri, 90, 180, rgb(30, 110, 205));
}

void drawDashStatic() {
  drawPageFrame();
  drawRoundel(px(640) - ps(92), py(34), ps(15));
  txtC(&F_NUM_L, DASH_TITLE, px(640) + ps(6), py(34), C_CREAM);
  txtC(&F_COND_14, DASH_SUBTITLE, px(640), py(62), C_DIM);
  drawFuelStatic();
  drawTachStatic();
  for (int i = 0; i < 4; ++i) drawSmallGaugeStatic(GAUGES[i]);

  // left info table frames and captions
  txtC(&F_COND_14, "LPG",    px(150), py(447), C_TEAL);
  txtC(&F_COND_14, "PETROL", px(270), py(447), C_AMBER);
  static const char *rows[3] = { "TANK", "L/100", "RANGE" };
  for (int r = 0; r < 3; ++r) {
    const int16_t cy = py(480 + r * 44);
    txtL(&F_COND_14, rows[r], px(40), cy, C_DIM);
    pill(px(150), cy, ps(104), ps(34), C_BOXB, C_BOXF);
    pill(px(270), cy, ps(104), ps(34), C_BOXB, C_BOXF);
  }
  // right-hand lamps/status frames
  pill(px(1181), py(568), ps(102), ps(24), C_DIM, C_BG);
  drawBottomStatic();
}

void uiCacheBackground() {
  if (uiFb && uiBg) { memcpy(uiBg, uiFb, (size_t)LCD_W * LCD_H * 2); uiBgValid = true; }
}

// ---------------------------------------------------------------------------------
// DYNAMIC PART OF PAGE 1
// ---------------------------------------------------------------------------------
static void needle(int16_t cx, int16_t cy, float a, float rTip, float rTail, float halfW, uint16_t col, uint16_t glow) {
  const float s = sinf(rad(a)), c = cosf(rad(a));
  auto X = [&](float r, float w) { return cx + r * s + w * c; };
  auto Y = [&](float r, float w) { return cy - r * c + w * s; };
  aaTri(X(rTip, 0), Y(rTip, 0), X(0, halfW * 1.8f), Y(0, halfW * 1.8f), X(0, -halfW * 1.8f), Y(0, -halfW * 1.8f), glow);   // soft glow
  aaTri(X(rTip, 0), Y(rTip, 0), X(0, halfW), Y(0, halfW), X(0, -halfW), Y(0, -halfW), col);
  aaTri(X(0, halfW), Y(0, halfW), X(0, -halfW), Y(0, -halfW), X(rTail, 0), Y(rTail, 0), col);
}

static void fmtInt(char *b, size_t n, bool ok, int v, const char *suffix = "") {
  if (ok) snprintf(b, n, "%d%s", v, suffix); else snprintf(b, n, "--");
}

// Generic rotated shapes for the pitch (side view) and roll (rear view) dials.
struct Rot {
  int16_t cx, cy; float ca, sa;
  void to(float x, float y, int16_t &ox_, int16_t &oy_) const {
    const float X = x * ca - y * sa, Y = x * sa + y * ca;
    ox_ = cx + (int16_t)lroundf(ps(X)); oy_ = cy + (int16_t)lroundf(ps(Y));
  }
  void quad(float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3, uint16_t c) const {
    int16_t ax, ay, bx, by, cx2, cy2, dx, dy;
    to(x0, y0, ax, ay); to(x1, y1, bx, by); to(x2, y2, cx2, cy2); to(x3, y3, dx, dy);
    const float p[8] = { (float)ax, (float)ay, (float)bx, (float)by, (float)cx2, (float)cy2, (float)dx, (float)dy };
    aaPoly(p, 4, c);
  }
  void rect(float x0, float y0, float x1, float y1, uint16_t c) const { quad(x0, y0, x1, y0, x1, y1, x0, y1, c); }
  void wheel(float x, float y, float r, uint16_t tyre, uint16_t rim) const {
    int16_t wx, wy; to(x, y, wx, wy);
    aaDisc(wx, wy, ps(r), tyre);
    aaDisc(wx, wy, ps(r * 0.58f), rim);
    aaDisc(wx, wy, ps(r * 0.25f), tyre);
  }
};

// BMW E34 sedan, side view (front to the right)
static void drawSilhouettePitch(int16_t cx, int16_t cy, float angDeg) {
  const float a = rad(-angDeg);
  const Rot R = { cx, cy, cosf(a), sinf(a) };
  R.quad(-66, -16, 66, -16, 68, 2, -66, 2, C_CREAM);                       // lower body
  R.quad(-60, -16, -50, -17, 46, -17, 62, -16, C_CREAM);                    // shoulder line
  R.quad(-34, -17, -22, -33, 20, -33, 42, -17, C_CREAM);                    // cabin
  R.quad(-29, -19, -21, -30, -3, -30, -3, -19, C_FACE);                     // rear window
  R.quad(1, -19, 1, -30, 18, -30, 34, -19, C_FACE);                         // front window
  R.rect(-66, 2, 68, 8, rgb(150, 148, 140));                                // sill / bumpers
  R.wheel(-42, 8, 14, C_FACE, C_CREAM);
  R.wheel(44, 8, 14, C_FACE, C_CREAM);
}

// BMW E34 sedan, rear view
static void drawSilhouetteRoll(int16_t cx, int16_t cy, float angDeg) {
  const float a = rad(angDeg);
  const Rot R = { cx, cy, cosf(a), sinf(a) };
  R.quad(-40, -6, 40, -6, 42, 12, -42, 12, C_CREAM);                        // trunk + body
  R.quad(-32, -6, -25, -26, 25, -26, 32, -6, C_CREAM);                      // cabin
  R.quad(-27, -9, -21, -23, 21, -23, 27, -9, C_FACE);                       // rear window
  R.rect(-39, -3, -24, 3, rgb(210, 40, 36));                                // tail lights
  R.rect(24, -3, 39, 3, rgb(210, 40, 36));
  R.rect(-12, 4, 12, 8, C_FACE);                                            // number plate
  R.rect(-44, 12, 44, 17, rgb(150, 148, 140));                              // bumper
  R.rect(-47, 5, -34, 25, C_FACE); R.rect(34, 5, 47, 25, C_FACE);           // tyres
}

void drawFuelDynamic() {
  const int16_t cx = FCX(), cy = FCY();
  const bool ok = uiLive.eng;
  for (int side = -1; side <= 1; side += 2) {
    const float pct = ok ? (side < 0 ? lpgPct : petPct) : 0;
    const uint16_t col = side < 0 ? C_TEAL : C_AMBER;
    const float a = fuelAngle(side, pct);
    if (pct > 0) {
      if (side < 0) arcBand(cx, cy, ps(121), ps(136), -FUEL_E, a, col);
      else          arcBand(cx, cy, ps(121), ps(136), a, FUEL_E, col);
    }
    // level marker (small triangle on the outer edge)
    const int16_t mx1 = polX(cx, ps(139), a - 3), my1 = polY(cy, ps(139), a - 3);
    const int16_t mx2 = polX(cx, ps(139), a + 3), my2 = polY(cy, ps(139), a + 3);
    const int16_t mx3 = polX(cx, ps(128), a),     my3 = polY(cy, ps(128), a);
    aaTri(mx1, my1, mx2, my2, mx3, my3, ok ? C_ORANGE : C_DIM);
  }
  char b[8];
  snprintf(b, sizeof b, ok ? "%u%%" : "--", (unsigned)lpgPct);
  txtC(&F_COND_20, b, cx + ps(-53), cy + ps(15), ok ? C_WHITE : C_DIM);
  snprintf(b, sizeof b, ok ? "%u%%" : "--", (unsigned)petPct);
  txtC(&F_COND_20, b, cx + ps(52), cy + ps(15), ok ? C_WHITE : C_DIM);
  const bool lpgOn = ok && (statusFlags & FLAG_LPG_ON);
  pill(cx, cy + ps(62), ps(92), ps(24), lpgOn ? C_TEAL : C_DIM, lpgOn ? rgb(10, 50, 44) : C_BG);
  txtC(&F_COND_14, "LPG ON", cx, cy + ps(62), lpgOn ? C_TEAL : C_DIM);
}

void drawTachDynamic() {
  const int16_t cx = TCX(), cy = TCY();
  const bool ok = uiLive.eng;
  // gear box text: D4 / M3 / P / R / N
  char b[8];
  if (!uiLive.main) strcpy(b, "--");
  else if (gboxMode == MODE_DRIVE || gboxMode == MODE_MANUAL) snprintf(b, sizeof b, "%c%c", gsel ? gsel : 'D', gear);
  else snprintf(b, sizeof b, "%c", gear);
  txtC(&F_COND_44, b, cx, ty(98), uiLive.main ? C_ORANGE : C_DIM);

  static const int8_t selMode[6] = { MODE_PARK, MODE_REVERSE, MODE_NEUTRAL, MODE_DRIVE, -99, MODE_MANUAL };
  static const char   selCh[6]   = { 'P', 'R', 'N', 'D', 'S', 'M' };
  for (int i = 0; i < 6; ++i) {
    if (uiLive.main && selMode[i] == gboxMode) {
      char s[2] = { selCh[i], 0 };
      txtC(&F_COND_14, s, tx(-63 + i * 25.5f), ty(147), C_ORANGE);
    }
  }
  snprintf(b, sizeof b, uiLive.main ? "%03u" : "---", (unsigned)vss);
  char sp[16]; snprintf(sp, sizeof sp, "%s km/h", b);
  txtC(&F_COND_20, sp, cx, ty(190), uiLive.main ? C_WHITE : C_DIM);
  const char *mode = uiLive.main ? (driveModeRaw == 1 ? "STREET" : driveModeRaw == 3 ? "SPORT" : driveModeRaw == 5 ? "TRACK" : driveModeRaw == 10 ? "DRAG" : "--") : "--";
  txtC(&F_COND_14, mode, cx, ty(224), uiLive.main ? C_ORANGE : C_DIM);

  // needle + hub
  const float k = ok ? clampf(rpmValue / 1000.0f, 0, 6.15f) : 0;
  needle(cx, cy, tachAngle(k), ps(232), -ps(42), ps(4.2f), C_ORANGE, C_ORANGE_D);
  aaDisc(cx, cy, ps(21), rgb(30, 31, 34));
  aaDisc(cx, cy, ps(19), C_HUB);
  aaDisc(cx, cy, ps(14), rgb(70, 72, 78));
  aaCircle(cx, cy, ps(19), rgb(190, 192, 200));
}

void drawSmallGaugeDynamic(int idx, float value, bool ok, int decimals) {
  const SmallGauge &g = GAUGES[idx];
  const int16_t cx = GX(g), cy = GY(g);
  const float a = gaugeAngle(g, ok ? value : g.vmin);
  needle(cx, cy, a, ps(70), -ps(12), ps(2.2f), C_ORANGE, C_ORANGE_D);
  aaDisc(cx, cy, ps(8), rgb(30, 31, 34));
  aaDisc(cx, cy, ps(6.5f), C_HUB);
  char b[12];
  if (!ok) strcpy(b, "--");
  else if (decimals) snprintf(b, sizeof b, "%.1f", value);
  else if (idx == 0) snprintf(b, sizeof b, "%d" DEG_SIGN, (int)(value + 0.5f));
  else snprintf(b, sizeof b, "%d", (int)(value + 0.5f));
  txtC(&F_COND_14, b, cx, cy + ps(45), ok ? C_WHITE : C_DIM);
}

static void drawPitchDyn() {
  char b[20];
  const int16_t cx = px(PITCH_CX), cy = py(BOT_CY);
  drawSilhouettePitch(cx, cy + ps(-8), uiLive.motion ? pitchDeg : 0);
  snprintf(b, sizeof b, uiLive.motion ? "%+d" DEG_SIGN : "--", (int)pitchDeg);
  txtC(&F_COND_20, b, cx, py(748), uiLive.motion ? C_ORANGE : C_DIM);
}
static void drawRollDyn() {
  char b[20];
  const int16_t cx = px(ROLL_CX), cy = py(BOT_CY);
  drawSilhouetteRoll(cx, cy + ps(-8), uiLive.motion ? rollDeg : 0);
  snprintf(b, sizeof b, uiLive.motion ? "%+d" DEG_SIGN : "--", (int)rollDeg);
  txtC(&F_COND_20, b, cx, py(748), uiLive.motion ? C_ORANGE : C_DIM);
}
static void drawGforceDyn() {
  char b[20];
  const int16_t cx = px(GF_CX), cy = py(BOT_CY);
  const float gx = uiLive.motion ? gLat : 0, gy = uiLive.motion ? gLong : 0;
  const float mag = sqrtf(gx * gx + gy * gy);
  float rx = gx * ps(60), ry = -gy * ps(60);
  const float lim = ps(58), len = sqrtf(rx * rx + ry * ry);
  if (len > lim) { rx *= lim / len; ry *= lim / len; }
  aaDisc(cx + (int16_t)rx, cy + (int16_t)ry, ps(11), rgb(80, 36, 10));
  aaDisc(cx + (int16_t)rx, cy + (int16_t)ry, ps(8), C_ORANGE);
  snprintf(b, sizeof b, uiLive.motion ? "%.2f g" : "-- g", mag);
  txtC(&F_COND_20, b, px(795), py(693), uiLive.motion ? C_WHITE : C_DIM);
}
static void drawCompassDyn() {
  char b[20];
  const int16_t bl = px(880), br = px(1120), bt = py(668), bb = py(748);
  const int16_t mid = (bl + br) / 2, cyL = py(702);
  static const char *dirs[8] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
  const float pxPerDeg = 0.78f;
  const float hd = uiLive.motion ? (float)headingDeg : 0;
  const int nearest = ((int)((hd + 22.5f) / 45.0f)) & 7;
  for (int i = -1; i < 9; ++i) {
    for (int half = 0; half < 2; ++half) {
      float d = i * 45.0f + half * 22.5f - hd;
      while (d > 180) d -= 360;
      while (d < -180) d += 360;
      const int16_t x = mid + (int16_t)(d * pxPerDeg);
      if (x < bl + 22 || x > br - 22) continue;
      if (half == 0) {
        const int idx = ((i % 8) + 8) % 8;
        txtC(&F_COND_14, dirs[idx], x, cyL, (idx == nearest && uiLive.motion) ? C_ORANGE : C_CREAM);
      } else {
        gfx->drawFastVLine(x, cyL - ps(5), ps(10), C_DIM);
      }
    }
  }
  gfx->drawFastVLine(mid, bt + 3, bb - bt - 6, rgb(220, 50, 40));
  snprintf(b, sizeof b, uiLive.motion ? "%03u" DEG_SIGN : "---", (unsigned)headingDeg);
  txtC(&F_COND_14, b, mid, py(729), uiLive.motion ? C_WHITE : C_DIM);
}
struct Lamp { float x, y; uint8_t bit; };
static const Lamp LAMPS[5] = { { 1150, 683, FLAG_DIFF }, { 1194, 683, FLAG_LOW }, { 1238, 683, FLAG_OIL },
                               { 1150, 740, FLAG_BATT }, { 1194, 740, FLAG_ABS } };
static void drawLampsDyn() {
  for (int i = 0; i < 5; ++i) {
    const int16_t lx = px(LAMPS[i].x), ly = py(LAMPS[i].y);
    const bool on = uiLive.eng && (statusFlags & LAMPS[i].bit);
    const bool red = (LAMPS[i].bit == FLAG_OIL || LAMPS[i].bit == FLAG_BATT || LAMPS[i].bit == FLAG_ABS);
    if (on) {
      aaDisc(lx, ly, ps(15), red ? rgb(90, 20, 16) : C_ORANGE_D);
      aaDisc(lx, ly, ps(12), red ? rgb(255, 60, 45) : C_ORANGE);
      aaDisc(lx - 2, ly - 2, ps(4), rgb(255, 200, 150));
    } else {
      aaDisc(lx, ly, ps(12), rgb(46, 46, 44));
      aaCircle(lx, ly, ps(12), rgb(78, 76, 70));
    }
  }
}

void drawHeaderDynamic() {
  char b[24];
  if (uiTime.ok) snprintf(b, sizeof b, "%02u:%02u", uiTime.h, uiTime.m); else strcpy(b, "--:--");
  txtL(&F_COND_24, b, px(30), py(40), uiTime.ok ? C_CREAM : C_DIM);
  if (uiLive.motion) snprintf(b, sizeof b, "%d" DEG_C " " MID_DOT " %u m", (int)ambientC, (unsigned)altitudeM);
  else strcpy(b, "--" DEG_C " " MID_DOT " -- m");
  txtL(&F_COND_14, b, px(108), py(42), C_DIM);
  if (!uiLive.main) txtL(&F_COND_14, "NO CAN", px(108), py(64), C_RED);
}

void drawPageDots() {
  for (uint8_t i = 0; i < PAGE_COUNT; ++i) {
    const int16_t x = LCD_W - 70 + (int16_t)i * 14;
    if (i == currentPage) aaDisc(x, 28, 4, C_WHITE);
    else                  aaCircle(x, 28, 4, C_DIM);
  }
}

static void drawTableDyn() {
  char b[16];
  const bool f = uiLive.fuel;
  const int16_t cxs[2] = { px(150), px(270) };
  for (int r = 0; r < 3; ++r) {
    const int16_t cy = py(480 + r * 44);
    for (int c = 0; c < 2; ++c) {
      if (!f) strcpy(b, "--");
      else if (r == 0) snprintf(b, sizeof b, "%u L", (unsigned)(c ? petL : lpgL));
      else if (r == 1) snprintf(b, sizeof b, "%.1f", c ? petL100 : lpgL100);
      else             snprintf(b, sizeof b, "%u km", (unsigned)(c ? petRange : lpgRange));
      txtC(&F_COND_20, b, cxs[c], cy, f ? C_WHITE : C_DIM);
    }
  }
}
static void drawBattLockDyn() {
  char b[16];
  if (uiLive.eng) snprintf(b, sizeof b, "BATT %.1f V", battV); else strcpy(b, "BATT -- V");
  txtC(&F_COND_14, b, px(1000), py(567), (uiLive.eng && battV < 12.0f) ? C_RED : C_GREY);
  const bool lock = uiLive.eng && (statusFlags & FLAG_LOCKUP);
  pill(px(1181), py(568), ps(102), ps(24), lock ? C_GREEN : C_DIM, lock ? rgb(14, 48, 22) : C_BG);
  txtC(&F_COND_14, "LOCK-UP", px(1181), py(568), lock ? C_GREEN : C_DIM);
}

// ---------------------------------------------------------------------------------
// PAGE 1 REGION UPDATES
// Only the regions whose inputs changed are restored from the cached background,
// redrawn and pushed to the screen. That keeps the PSRAM traffic low (the RGB panel
// and the CPU share the same PSRAM bandwidth on this board).
// ---------------------------------------------------------------------------------
struct Rc { int x, y, w, h; };
void (*uiPushRectFn)(int16_t x, int16_t y, int16_t w, int16_t h) = nullptr;   // set by the sketch

static void uiRestore(const Rc &r) {
  if (!uiFb || !uiBg) return;
  for (int y = r.y; y < r.y + r.h; ++y)
    memcpy(uiFb + (size_t)y * LCD_W + r.x, uiBg + (size_t)y * LCD_W + r.x, (size_t)r.w * 2);
}
static void uiPush(const Rc &r) { if (uiPushRectFn) uiPushRectFn((int16_t)r.x, (int16_t)r.y, (int16_t)r.w, (int16_t)r.h); }

static inline uint32_t H(uint32_t h, uint32_t v) { return (h * 16777619u) ^ (v + 0x9E3779B9u); }
constexpr int N_REG = 16;
static uint32_t regSig[N_REG];
bool uiForceFull = true;                       // next page-1 draw repaints everything
void uiInvalidate() { uiForceFull = true; for (int i = 0; i < N_REG; ++i) regSig[i] = 0xFFFFFFFFu; }

static bool regionChanged(int i, uint32_t s) {
  if (regSig[i] == s) return false;
  regSig[i] = s;
  return true;
}

static Rc rcCircle(int cx, int cy, int r) { return Rc{ cx - r, cy - r, 2 * r, 2 * r }; }

// draws everything that is dynamic, without regions (used after the static redraw)
void drawDashDynamicAll() {
  drawHeaderDynamic();
  drawFuelDynamic();
  drawTachDynamic();
  drawSmallGaugeDynamic(0, coolantC, uiLive.extra, 0);
  drawSmallGaugeDynamic(1, eoil,     uiLive.main,  0);
  drawSmallGaugeDynamic(2, oilBar,   uiLive.extra, 1);
  drawSmallGaugeDynamic(3, toil,     uiLive.main,  0);
  drawTableDyn();
  drawBattLockDyn();
  drawPitchDyn(); drawRollDyn(); drawGforceDyn(); drawCompassDyn(); drawLampsDyn();
}

// Region pass. Returns true if anything was pushed.
bool drawDashRegions(bool syncOnly = false) {
  bool any = false;
  const uint32_t lv = (uiLive.main ? 1u : 0) | (uiLive.extra ? 2u : 0) | (uiLive.eng ? 4u : 0) | (uiLive.fuel ? 8u : 0) | (uiLive.motion ? 16u : 0);
  auto q10 = [](float v) { return (uint32_t)(int32_t)(v * 10.0f + 0.5f); };
  auto run = [&](int idx, uint32_t sig, const Rc &rc, void (*fn)()) {
    if (!regionChanged(idx, sig)) return;
    if (syncOnly) return;
    uiRestore(rc); fn(); uiPush(rc); any = true;
  };
  uint32_t s;
  s = H(H(H(H(H(uiTime.ok, uiTime.h), uiTime.m), (uint32_t)ambientC), altitudeM), lv & 17u);
  run(0, s, Rc{ 14, 12, 300, 56 }, drawHeaderDynamic);
  s = H(H(H(lpgPct, petPct), statusFlags & FLAG_LPG_ON), lv & 4u);
  run(1, s, rcCircle(FCX(), FCY(), ps(120)), drawFuelDynamic);
  s = H(H(H(H(H(H(rpmValue / 10, (uint32_t)gear), (uint32_t)gsel), (uint32_t)gboxMode), vss), (uint32_t)driveModeRaw), lv & 5u);
  run(2, s, rcCircle(TCX(), TCY(), ps(252)), drawTachDynamic);
  static void (*gfn[4])() = { [] { drawSmallGaugeDynamic(0, coolantC, uiLive.extra, 0); },
                              [] { drawSmallGaugeDynamic(1, eoil, uiLive.main, 0); },
                              [] { drawSmallGaugeDynamic(2, oilBar, uiLive.extra, 1); },
                              [] { drawSmallGaugeDynamic(3, toil, uiLive.main, 0); } };
  const uint32_t gs[4] = { H(q10(coolantC), lv & 2u), H(eoil, lv & 1u), H(q10(oilBar), lv & 2u), H(toil, lv & 1u) };
  for (int i = 0; i < 4; ++i)
    run(3 + i, gs[i], rcCircle(GX(GAUGES[i]), GY(GAUGES[i]), ps(80)), gfn[i]);
  s = H(H(H(H(H(H(lpgL, petL), q10(lpgL100)), q10(petL100)), lpgRange), petRange), lv & 8u);
  run(7, s, Rc{ px(98) - 6, py(463) - 4, px(322) - px(98) + 12, py(585) - py(463) + 8 }, drawTableDyn);
  s = H(H(q10(battV), statusFlags & FLAG_LOCKUP), lv & 4u);
  run(8, s, Rc{ px(960), py(548), px(1240) - px(960), py(588) - py(548) }, drawBattLockDyn);
  s = H((uint32_t)(int32_t)pitchDeg, lv & 16u);
  run(9, s, rcCircle(px(PITCH_CX), py(BOT_CY), ps(70)), drawPitchDyn);
  s = H((uint32_t)(int32_t)rollDeg, lv & 16u);
  run(10, s, rcCircle(px(ROLL_CX), py(BOT_CY), ps(70)), drawRollDyn);
  s = H(H((uint32_t)(int32_t)(gLat * 100), (uint32_t)(int32_t)(gLong * 100)), lv & 16u);
  run(11, s, Rc{ px(GF_CX) - ps(70), py(BOT_CY) - ps(70), px(850) - (px(GF_CX) - ps(70)), 2 * ps(70) }, drawGforceDyn);
  s = H(headingDeg, lv & 16u);
  run(12, s, Rc{ px(880) + 2, py(668) + 2, px(1120) - px(880) - 4, py(748) - py(668) - 4 }, drawCompassDyn);
  s = H(statusFlags, lv & 4u);
  run(13, s, Rc{ px(1150) - ps(16), py(683) - ps(16), px(1238) - px(1150) + 2 * ps(16), ps(32) }, drawLampsDyn);
  run(14, s + 1, Rc{ px(1150) - ps(16), py(740) - ps(16), px(1194) - px(1150) + 2 * ps(16), ps(32) }, drawLampsDyn);
  return any;
}

// ---------------------------------------------------------------------------------
// OTHER PAGES
// ---------------------------------------------------------------------------------
void drawSunButton() {
  const int16_t x = 40, y = 34;
  aaCircle(x, y, 18, C_GREY);
  aaDisc(x, y, 5, C_GREY);
  for (int i = 0; i < 8; ++i) {
    const float a = i * 45.0f;
    aaLine(polX(x, 9, a), polY(y, 9, a), polX(x, 14, a), polY(y, 14, a), 1.3f, C_GREY);
  }
}

void drawBrightnessOverlay() {
  aaRoundRect(LCD_W / 2, 305, 600, 230, 24, C_WHITE, C_BLACK, 1.6f);
  txtC(&F_COND_24, "BRIGHTNESS", LCD_W / 2, 232, C_WHITE);
  aaRoundRect((SLIDER_X1 + SLIDER_X2) / 2, SLIDER_Y, SLIDER_X2 - SLIDER_X1, 16, 8, C_DIM, C_DIM, 0);
  const int16_t knobX = SLIDER_X1 + (int16_t)((long)(brightnessValue - 1) * (SLIDER_X2 - SLIDER_X1) / 254);
  if (knobX - SLIDER_X1 > 2) aaRoundRect((SLIDER_X1 + knobX) / 2.0f, SLIDER_Y, knobX - SLIDER_X1, 16, 8, C_WHITE, C_WHITE, 0);
  aaDisc(knobX, SLIDER_Y, 17, C_WHITE);
  char b[8];
  snprintf(b, sizeof b, "%u%%", (unsigned)((uint16_t)brightnessValue * 100 / 255));
  txtC(&F_COND_24, b, LCD_W / 2, 378, C_WHITE);
}

void drawTxButton() {
  aaCircle(TX_BTN_X, TX_BTN_Y, TX_BTN_R, C_GREY);
  txtC(&F_COND_14, "TX", TX_BTN_X, TX_BTN_Y, C_GREY);
}

void drawRoundButton(int16_t x, int16_t y, const char *label, float hold) {
  aaCircle(x, y, BTN_R, C_GREY);
  if (hold > 0) aaDisc(x, y, (int16_t)(BTN_R * clampf(hold, 0, 1)), C_ORANGE);
  txtC(&F_COND_20, label, x, y, hold > 0 ? C_BLACK : C_GREY);
}

void drawTitle(const char *t) {
  txtC(&F_COND_24, t, LCD_W / 2, 40, C_GREY);
}

// Page 2: data list (two columns)
void drawRow(int col, int row, const char *label, const char *value, uint16_t c) {
  const int16_t x0 = col ? 540 : 70, x1 = col ? 954 : 484;
  const int16_t y = 125 + row * 64;
  txtL(&F_COND_24, label, x0, y, C_GREY);
  txtR(&F_COND_24, value, x1, y, c);
  gfx->drawFastHLine(x0, y + 28, x1 - x0, rgb(40, 38, 35));
}

void drawDataPage() {
  drawPageFrame();
  drawSunButton();
  drawTitle("LIVE DATA");
  char b[24];
  const bool m = uiLive.main, e = uiLive.extra, g = uiLive.eng;
  if (m) snprintf(b, sizeof b, "%u KM/H", vss); else strcpy(b, "--");
  drawRow(0, 0, "SPEED", b, m ? C_WHITE : C_DIM);
  if (m) snprintf(b, sizeof b, "%c", gear); else strcpy(b, "-");
  drawRow(0, 1, "GEAR", b, m ? C_BLUE : C_DIM);
  if (g) snprintf(b, sizeof b, "%u RPM", (unsigned)rpmValue); else strcpy(b, "--");
  drawRow(0, 2, "RPM", b, g ? C_WHITE : C_DIM);
  if (e) snprintf(b, sizeof b, "%d" DEG_C, (int)(coolantC + 0.5f)); else strcpy(b, "--");
  drawRow(0, 3, "COOLANT", b, e ? C_WHITE : C_DIM);
  if (e) snprintf(b, sizeof b, "%.1f BAR", oilBar); else strcpy(b, "--");
  drawRow(0, 4, "OIL PRESS", b, e ? C_WHITE : C_DIM);
  if (e) snprintf(b, sizeof b, "%.1f BAR", fuelBar); else strcpy(b, "--");
  drawRow(0, 5, "FUEL PRESS", b, e ? C_WHITE : C_DIM);
  if (m) snprintf(b, sizeof b, "%u" DEG_C, eoil); else strcpy(b, "--");
  drawRow(1, 0, "ENGINE OIL", b, m ? (eoil > 100 ? C_RED : C_ORANGE) : C_DIM);
  if (m) snprintf(b, sizeof b, "%u" DEG_C, toil); else strcpy(b, "--");
  drawRow(1, 1, "TRANS OIL", b, m ? (toil > 100 ? C_RED : C_ORANGE) : C_DIM);
  if (g) snprintf(b, sizeof b, "%.1f V", battV); else strcpy(b, "--");
  drawRow(1, 2, "BATTERY", b, g ? C_WHITE : C_DIM);
  if (g) snprintf(b, sizeof b, "%u %%", lpgPct); else strcpy(b, "--");
  drawRow(1, 3, "LPG LEVEL", b, g ? C_TEAL : C_DIM);
  if (g) snprintf(b, sizeof b, "%u %%", petPct); else strcpy(b, "--");
  drawRow(1, 4, "PETROL LEVEL", b, g ? C_AMBER : C_DIM);
  snprintf(b, sizeof b, "%u", (unsigned)canRxErr);
  drawRow(1, 5, "CAN ERR", b, canRxErr ? C_RED : C_GREEN);
  drawTxButton();
  drawPageDots();
  if (!touchOk) txtC(&F_COND_14, "T!", LCD_W / 2, 80, C_RED);
  if (!uiLive.main) txtC(&F_COND_20, "NO CAN", LCD_W / 2, 560, C_RED);
  if (brightnessMenu) drawBrightnessOverlay();
}

// Page 3: clock
void drawClockPage() {
  drawPageFrame();
  drawSunButton();
  char hh[4], mm[4], b[32];
  const bool ok = uiTime.ok;
  if (ok) { snprintf(hh, sizeof hh, "%02u", uiTime.h); snprintf(mm, sizeof mm, "%02u", uiTime.m); }
  else    { strcpy(hh, "--"); strcpy(mm, "--"); }
  const uint16_t tc = ok ? C_WHITE : C_DIM;
  const int16_t cy = 250, gap = 24;
  // HH ends left of the colon, MM starts right of it
  {
    int x1, w;
    const int base = refBase(&F_CLOCK, cy);
    txtBounds(&F_CLOCK, hh, x1, w);
    aaText(&F_CLOCK, hh, LCD_W / 2 - gap - w - x1, base, tc);
    txtBounds(&F_CLOCK, mm, x1, w);
    aaText(&F_CLOCK, mm, LCD_W / 2 + gap - x1, base, tc);
  }
  if (!ok || (uiTime.s & 1) == 0) {
    aaDisc(LCD_W / 2, cy - 30, 9, tc);
    aaDisc(LCD_W / 2, cy + 30, 9, tc);
  }
  if (ok) {
    static const char *DAYS[7] = { "SUNDAY", "MONDAY", "TUESDAY", "WEDNESDAY", "THURSDAY", "FRIDAY", "SATURDAY" };
    static const char *MON[12] = { "JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC" };
    snprintf(b, sizeof b, "%s %u %s", DAYS[uiTime.wday % 7], uiTime.mday, MON[(uiTime.mon + 11) % 12]);
    txtC(&F_COND_44, b, LCD_W / 2, 410, C_GREY);
  } else {
    const char *st = "SET UP WIFI"; uint16_t sc = C_RED;
    if (cfgHasSsid) { if (wifiUp) { st = "SYNCING"; sc = C_ORANGE; } else { st = "NO WIFI"; sc = C_RED; } }
    txtC(&F_COND_44, st, LCD_W / 2, 100, sc);
  }
  drawRoundButton(LEFT_BTN_X, LEFT_BTN_Y, "WF", wfHold);
  drawPageDots();
  if (!touchOk) txtC(&F_COND_14, "T!", LCD_W / 2, 80, C_RED);
  if (brightnessMenu) drawBrightnessOverlay();
}

// Page 4: engine fault codes
void drawFaultPage() {
  drawPageFrame();
  drawSunButton();
  drawTitle("ENGINE CODES");
  const char *st = "--"; uint16_t sc = C_GREY; char b[24];
  switch (obdState) {
    case OBD_WAIT:    st = "READING..."; sc = C_ORANGE; break;
    case OBD_NOREPLY: st = "NO REPLY";   sc = C_RED;    break;
    case OBD_REFUSED: st = "REFUSED";    sc = C_RED;    break;
    case OBD_CLEARED: st = "CLEARED";    sc = C_GREEN;  break;
    case OBD_DONE:
      if (dtcCount == 0) { st = "NO CODES"; sc = C_GREEN; }
      else { snprintf(b, sizeof b, "%u CODES", (unsigned)dtcCount); st = b; sc = C_RED; }
      break;
    default: break;
  }
  txtC(&F_COND_44, st, LCD_W / 2, 120, sc);
  for (uint8_t i = 0; i < dtcCount && i < 12; ++i) {            // up to 12 codes, 3 columns x 4 rows
    const int16_t col = 232 + (i % 3) * 280;
    txtC(&F_COND_44, dtcList[i], col, 215 + (i / 3) * 62, C_RED);
  }
  drawRoundButton(LEFT_BTN_X, LEFT_BTN_Y, "SC", 0);
  drawRoundButton(RIGHT_BTN_X, RIGHT_BTN_Y, "CL", clHold);
  txtC(&F_COND_14, "TAP = RESCAN", LEFT_BTN_X + 8, LEFT_BTN_Y + 46, C_DIM);
  txtC(&F_COND_14, "HOLD = CLEAR", RIGHT_BTN_X - 8, RIGHT_BTN_Y + 46, C_DIM);
  drawPageDots();
  if (!touchOk) txtC(&F_COND_14, "T!", LCD_W / 2, 80, C_RED);
  if (brightnessMenu) drawBrightnessOverlay();
}

void drawSetupScreen(const char *apName) {
  gfx->fillScreen(C_BLACK);
  txtC(&F_COND_44, "WIFI SETUP", LCD_W / 2, 90, C_WHITE);
  txtC(&F_COND_24, "Join this Wi-Fi:", LCD_W / 2, 170, C_GREY);
  txtC(&F_COND_44, apName, LCD_W / 2, 220, C_YELLOW);
  txtC(&F_COND_24, "Then open:", LCD_W / 2, 290, C_GREY);
  txtC(&F_COND_44, "192.168.4.1", LCD_W / 2, 340, C_YELLOW);
  txtC(&F_COND_24, "Enter your phone hotspot name and password", LCD_W / 2, 410, C_GREY);
  if (cfgHasSsid) txtC(&F_COND_24, "Swipe to cancel", LCD_W / 2, 520, C_DIM);
}

// ---------------------------------------------------------------------------------
// TEMPERATURE WARNING (replaces the dashboard while oil temp > limit)
// warnPulse (0..255) is set by the caller and makes the frame and icon breathe.
// ---------------------------------------------------------------------------------
uint8_t warnPulse = 255;
constexpr uint8_t WARN_LIMIT_C = 100;       // limit tick on the gauges (same as TEMP_WARN)

static void warnGauge(int16_t cx, int16_t cy, const char *label, uint8_t temp, bool ok) {
  const float r1 = 84, r2 = 104, aMin = -125, aMax = 125;
  const float tMin = 60, tMax = 130;
  arcBand(cx, cy, r1, r2, aMin, aMax, rgb(40, 24, 24));                       // track
  const float f = ok ? clampf((temp - tMin) / (tMax - tMin), 0, 1) : 0;
  const float aEnd = aMin + (aMax - aMin) * f;
  const uint16_t col = !ok ? C_DIM : (temp > WARN_LIMIT_C ? rgb(255, 64, 48) : (temp > 90 ? C_AMBER : C_GREEN));
  if (f > 0) {
    arcBand(cx, cy, r1 - 2, r2 + 2, aMin, aEnd, mix565(col, C_BLACK, 0.55f));  // soft glow
    arcBand(cx, cy, r1, r2, aMin, aEnd, col);
  }
  const float aLim = aMin + (aMax - aMin) * (WARN_LIMIT_C - tMin) / (tMax - tMin);
  tickAt(cx, cy, r1 - 8, r2 + 9, aLim, 3.0f, C_WHITE);                         // limit mark
  char b[8];
  if (ok) snprintf(b, sizeof b, "%u", (unsigned)temp); else strcpy(b, "--");
  txtC(&F_COND_44, b, cx, cy - 4, ok ? C_WHITE : C_DIM);
  txtC(&F_COND_20, DEG_C, cx, cy + 34, C_GREY);
  txtC(&F_COND_20, label, cx, cy + 92, col);
}

void drawWarningScreen() {
  const uint16_t bg = rgb(14, 9, 9);
  gfx->fillScreen(bg);
  const float p = warnPulse / 255.0f;
  const uint16_t hot = mix565(rgb(110, 20, 16), rgb(255, 60, 44), p);
  // breathing frame
  aaRoundRect(LCD_W / 2, LCD_H / 2, LCD_W - 12, LCD_H - 12, 22, hot, bg, 5.0f);
  aaRoundRect(LCD_W / 2, LCD_H / 2, LCD_W - 34, LCD_H - 34, 16, mix565(bg, hot, 0.35f), bg, 1.5f);

  // title
  txtC(&F_COND_44, "TEMP HOOG", LCD_W / 2, 92, hot);
  aaLine(LCD_W / 2 - 110, 128, LCD_W / 2 + 110, 128, 2.0f, mix565(bg, hot, 0.6f));

  // gauges: trans oil (left) / engine oil (right)
  const bool ok = uiLive.main;
  warnGauge(250, 318, "BAK", toil, ok);
  warnGauge(LCD_W - 250, 318, "MOTOR", eoil, ok);

  // warning triangle in the middle
  {
    const float cx = LCD_W / 2, cy = 318, r = 62;
    const uint16_t col = mix565(rgb(150, 30, 22), rgb(255, 70, 50), p);
    const float t[6] = { cx, cy - r, cx + r * 0.9f, cy + r * 0.62f, cx - r * 0.9f, cy + r * 0.62f };
    aaPoly(t, 6 / 2, col);
    const float ti[6] = { cx, cy - r + 17, cx + r * 0.9f - 15, cy + r * 0.62f - 9, cx - r * 0.9f + 15, cy + r * 0.62f - 9 };
    aaPoly(ti, 3, bg);
    aaRoundRect(cx, cy - 6, 9, 38, 3, C_WHITE, C_WHITE, 0);
    aaDisc(cx, cy + 25, 5.5f, C_WHITE);
  }

  txtC(&F_COND_20, "NEEM GAS TERUG  " MID_DOT "  LIMIET 100" DEG_C, LCD_W / 2, 520, C_GREY);
}

// ---------------------------------------------------------------------------------
// ENTRY POINT: draw whatever page is active. Returns nothing; caller flushes the canvas.
// ---------------------------------------------------------------------------------
// Returns: 0 = nothing changed, 1 = whole canvas drawn (caller flushes it), 2 = regions were pushed
int drawScreen(bool pageChanged, const char *apName) {
  if (setupMode) { drawSetupScreen(apName); return 1; }
  if (currentPage == 0) {
    if (!uiBgValid || pageChanged) {
      drawDashStatic();
      drawPageDots();
      uiCacheBackground();
      uiInvalidate();
    }
    if (uiForceFull || brightnessMenu) {          // full repaint (also used while the brightness menu is open)
      if (uiFb && uiBg) memcpy(uiFb, uiBg, (size_t)LCD_W * LCD_H * 2);
      drawDashDynamicAll();
      if (brightnessMenu) { drawBrightnessOverlay(); uiForceFull = true; }
      else { uiForceFull = false; drawDashRegions(true); }   // record what is on screen
      return 1;
    }
    return drawDashRegions() ? 2 : 0;
  }
  uiBgValid = false;                 // other pages overwrite the canvas
  if (currentPage == 1)      drawDataPage();
  else if (currentPage == 2) drawClockPage();
  else                       drawFaultPage();
  return 1;
}