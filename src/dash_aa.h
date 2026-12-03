// dash_aa.h - anti-aliased drawing primitives that write straight into the canvas
// framebuffer (uiFb, RGB565, LCD_W pixels per row). Include it in dash_ui.h right after
// the layout helpers (it needs LCD_W, LCD_H and uiFb to exist).
// Every shape is computed per pixel with an exact distance/coverage, so edges are smooth
// at the panel's native 1024 x 600 resolution (no extra memory needed).
#pragma once
#include <math.h>

static inline float aaClamp01(float v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }

static inline void aaPx(int x, int y, uint16_t c, float a) {
  if (a <= 0.004f || x < 0 || y < 0 || x >= LCD_W || y >= LCD_H) return;
  uint16_t *p = uiFb + (size_t)y * LCD_W + x;
  if (a >= 0.996f) { *p = c; return; }
  const uint16_t d = *p;
  const int ia = (int)(a * 256.0f);
  int dr = (d >> 11) & 31, dg = (d >> 5) & 63, db = d & 31;
  dr += ((((c >> 11) & 31) - dr) * ia) >> 8;
  dg += ((((c >> 5) & 63) - dg) * ia) >> 8;
  db += (((c & 31) - db) * ia) >> 8;
  *p = (uint16_t)((dr << 11) | (dg << 5) | db);
}

static inline uint16_t aaMix(uint16_t a, uint16_t b, float t) {
  const int ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
  const int br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
  return (uint16_t)(((int)(ar + (br - ar) * t) << 11) | ((int)(ag + (bg - ag) * t) << 5) | (int)(ab + (bb - ab) * t));
}

// filled disc (float centre / radius)
static void aaDisc(float cx, float cy, float r, uint16_t c) {
  const int x0 = (int)floorf(cx - r - 1), x1 = (int)ceilf(cx + r + 1), y0 = (int)floorf(cy - r - 1), y1 = (int)ceilf(cy + r + 1);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float dx = x + 0.5f - cx, dy = y + 0.5f - cy;
      aaPx(x, y, c, aaClamp01(r - sqrtf(dx * dx + dy * dy) + 0.5f));
    }
}

// ring between r1 and r2
static void aaRing(float cx, float cy, float r1, float r2, uint16_t c) {
  const int x0 = (int)floorf(cx - r2 - 1), x1 = (int)ceilf(cx + r2 + 1), y0 = (int)floorf(cy - r2 - 1), y1 = (int)ceilf(cy + r2 + 1);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float dx = x + 0.5f - cx, dy = y + 0.5f - cy, d = sqrtf(dx * dx + dy * dy);
      aaPx(x, y, c, aaClamp01((d - r1 < r2 - d ? d - r1 : r2 - d) + 0.5f));
    }
}

// thin outline circle (1.3 px wide)
static void aaCircleLine(float cx, float cy, float r, uint16_t c) { aaRing(cx, cy, r - 0.65f, r + 0.65f, c); }

// angle in degrees, 0 = up, clockwise positive, range (-180, 180]
static inline float aaAngle(float dx, float dy) { return atan2f(dx, -dy) * 57.29578f; }

// arc band: radii r1..r2, clock angles a0..a1 (a0 < a1)
static void aaArc(float cx, float cy, float r1, float r2, float a0, float a1, uint16_t c) {
  const float span = a1 - a0;
  if (span < 0.05f) return;
  const bool full = span >= 359.9f;
  const int x0 = (int)floorf(cx - r2 - 1), x1 = (int)ceilf(cx + r2 + 1), y0 = (int)floorf(cy - r2 - 1), y1 = (int)ceilf(cy + r2 + 1);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float dx = x + 0.5f - cx, dy = y + 0.5f - cy, d = sqrtf(dx * dx + dy * dy);
      const float cr = aaClamp01((d - r1 < r2 - d ? d - r1 : r2 - d) + 0.5f);
      if (cr <= 0.004f) continue;
      float ca = 1.0f;
      if (!full) {
        float t = fmodf(aaAngle(dx, dy) - a0, 360.0f);
        if (t < 0) t += 360.0f;
        float sd;
        if (t <= span) sd = (t < span - t) ? t : span - t;
        else { const float o1 = t - span, o2 = 360.0f - t; sd = -(o1 < o2 ? o1 : o2); }
        ca = aaClamp01(sd * d * 0.0174533f + 0.5f);
      }
      aaPx(x, y, c, cr * ca);
    }
}

// convex polygon (3..6 points, any winding)
static void aaPoly(const float *px, const float *py, int n, uint16_t c) {
  float area = 0, minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
  for (int i = 0; i < n; ++i) {
    const int j = (i + 1) % n;
    area += px[i] * py[j] - px[j] * py[i];
    if (px[i] < minx) minx = px[i]; if (px[i] > maxx) maxx = px[i];
    if (py[i] < miny) miny = py[i]; if (py[i] > maxy) maxy = py[i];
  }
  if (fabsf(area) < 0.01f) return;
  const float sgn = area > 0 ? 1.0f : -1.0f;
  float ex[6], ey[6], inv[6];
  for (int i = 0; i < n; ++i) {
    const int j = (i + 1) % n;
    ex[i] = px[j] - px[i]; ey[i] = py[j] - py[i];
    const float l = sqrtf(ex[i] * ex[i] + ey[i] * ey[i]);
    inv[i] = l > 1e-4f ? sgn / l : 0;
  }
  for (int y = (int)floorf(miny - 1); y <= (int)ceilf(maxy + 1); ++y)
    for (int x = (int)floorf(minx - 1); x <= (int)ceilf(maxx + 1); ++x) {
      const float fx = x + 0.5f, fy = y + 0.5f;
      float m = 1e9f;
      for (int i = 0; i < n; ++i) {
        const float dd = (ex[i] * (fy - py[i]) - ey[i] * (fx - px[i])) * inv[i];   // >0 inside
        if (dd < m) m = dd;
      }
      aaPx(x, y, c, aaClamp01(m + 0.5f));
    }
}

static void aaTri(float x0, float y0, float x1, float y1, float x2, float y2, uint16_t c) {
  const float X[3] = { x0, x1, x2 }, Y[3] = { y0, y1, y2 };
  aaPoly(X, Y, 3, c);
}

// line with width w and flat ends
static void aaLine(float x0, float y0, float x1, float y1, float w, uint16_t c) {
  const float dx = x1 - x0, dy = y1 - y0, L = sqrtf(dx * dx + dy * dy);
  if (L < 0.01f) return;
  const float nx = -dy / L * w * 0.5f, ny = dx / L * w * 0.5f;
  const float X[4] = { x0 + nx, x1 + nx, x1 - nx, x0 - nx }, Y[4] = { y0 + ny, y1 + ny, y1 - ny, y0 - ny };
  aaPoly(X, Y, 4, c);
}

// rounded box: fill + optional border (border width ~1.2 px). fill/border colour 0xFFFF skipped via flags.
static void aaPill(float cx, float cy, float w, float h, float r, uint16_t border, bool hasBorder, uint16_t fill, bool hasFill) {
  const int x0 = (int)floorf(cx - w / 2 - 2), x1 = (int)ceilf(cx + w / 2 + 2), y0 = (int)floorf(cy - h / 2 - 2), y1 = (int)ceilf(cy + h / 2 + 2);
  const float hx = w / 2 - r, hy = h / 2 - r;
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float qx = fabsf(x + 0.5f - cx) - hx, qy = fabsf(y + 0.5f - cy) - hy;
      const float ox = qx > 0 ? qx : 0, oy = qy > 0 ? qy : 0;
      const float d = sqrtf(ox * ox + oy * oy) + (qx > qy ? (qx < 0 ? qx : 0) : (qy < 0 ? qy : 0)) - r;   // signed distance, <0 inside
      if (hasFill) aaPx(x, y, fill, aaClamp01(0.5f - d));
      if (hasBorder) aaPx(x, y, border, aaClamp01(0.6f + 0.5f - fabsf(d + 0.6f)));
    }
}

// bezel ring with a soft highlight sweeping around it (replaces the 120 small segments)
static void aaChrome(float cx, float cy, float rOut, float rIn, uint16_t dark, uint16_t light) {
  const int x0 = (int)floorf(cx - rOut - 1), x1 = (int)ceilf(cx + rOut + 1), y0 = (int)floorf(cy - rOut - 1), y1 = (int)ceilf(cy + rOut + 1);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const float dx = x + 0.5f - cx, dy = y + 0.5f - cy, d = sqrtf(dx * dx + dy * dy);
      const float cov = aaClamp01((d - rIn < rOut - d ? d - rIn : rOut - d) + 0.5f);
      if (cov <= 0.004f) continue;
      float b = 0.5f + 0.5f * cosf(2.0f * (aaAngle(dx, dy) + 45.0f) * 0.0174533f);
      b = b * b * 0.9f + 0.1f;
      // thin dark line on the inner and outer edge makes the metal look machined
      const float edge = (d - rIn < rOut - d ? d - rIn : rOut - d);
      if (edge < 1.2f) b *= 0.55f + 0.45f * (edge / 1.2f);
      aaPx(x, y, aaMix(dark, light, b), cov);
    }
}

// ---- drop-in replacements for the Arduino_GFX calls used in dash_ui.h -------------------------
static inline void aaFillCircle(int16_t x, int16_t y, int16_t r, uint16_t c) { aaDisc(x, y, r, c); }
static inline void aaDrawCircle(int16_t x, int16_t y, int16_t r, uint16_t c)  { aaCircleLine(x, y, r, c); }
static inline void aaFillTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t c) { aaTri(x0, y0, x1, y1, x2, y2, c); }
