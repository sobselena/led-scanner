#pragma once
#include <math.h>
#include <stdint.h>
#include <stddef.h>

namespace LedAnalysis {
constexpr unsigned MAX_POINTS = 181;
constexpr uint32_t DATA_MAGIC = 0x4C534303;
struct Point {
  float angle, dark, light, signal, noise;
};
struct Dataset {
  uint32_t magic = DATA_MAGIC;
  uint32_t durationMs = 0;
  uint32_t runId = 0;
  uint16_t count = 0;
  uint8_t step = 1;
  uint8_t reserved = 0;
  float stepsPerDegree = 3200.0f / 360.0f;
  float homeAngle = -90.0f;
  int32_t signalSign = 1;
  char label[48] = "LED";
  Point points[MAX_POINTS] = {};
};
struct Metrics {
  bool valid = false, leftFound = false, rightFound = false;
  float peak = 0, peakAngle = 0, left50 = NAN, right50 = NAN;
  float fwhm = NAN, asymmetry = NAN, noiseThreshold = 0;
};
inline long angleToSteps(float angle, float scale) { return lroundf(angle * scale); }
inline float positive(float x) { return x > 0 ? x : 0; }
inline float crossing(float x0, float y0, float x1, float y1, float level) {
  return x0 + (x1 - x0) * (level - y0) / (y1 - y0);
}
inline Metrics analyze(const Dataset &d, float minimumSignal = 0.002f) {
  Metrics m;
  if (d.count < 3 || d.count > MAX_POINTS) return m;
  unsigned peakIndex = 0;
  float maxNoise = 0;
  for (unsigned i = 0; i < d.count; ++i) {
    const Point &p = d.points[i];
    if (!isfinite(p.angle) || !isfinite(p.signal) || !isfinite(p.noise) ||
        p.noise < 0 || (i && p.angle <= d.points[i-1].angle)) return m;
    if (p.signal > m.peak) { m.peak = p.signal; peakIndex = i; }
    if (p.noise > maxNoise) maxNoise = p.noise;
  }
  m.noiseThreshold = fmaxf(minimumSignal, 6 * maxNoise);
  if (m.peak <= m.noiseThreshold) return m;
  m.valid = true;
  m.peakAngle = d.points[peakIndex].angle;
  const float half = m.peak * 0.5f;
  // Ближайшие пересечения вокруг глобального максимума: ширина главного лепестка.
  for (unsigned i = peakIndex; i > 0; --i) {
    const Point &a = d.points[i-1], &b = d.points[i];
    if (a.signal <= half && b.signal > half) {
      m.left50 = crossing(a.angle, a.signal, b.angle, b.signal, half);
      m.leftFound = true; break;
    }
  }
  for (unsigned i = peakIndex; i + 1 < d.count; ++i) {
    const Point &a = d.points[i], &b = d.points[i+1];
    if (a.signal > half && b.signal <= half) {
      m.right50 = crossing(a.angle, a.signal, b.angle, b.signal, half);
      m.rightFound = true; break;
    }
  }
  if (m.leftFound && m.rightFound) m.fwhm = m.right50 - m.left50;
  // Интегральная асимметрия относительно геометрического 0°, трапеции.
  float left = 0, right = 0;
  for (unsigned i = 1; i < d.count; ++i) {
    const Point &a = d.points[i-1], &b = d.points[i];
    const float ya = positive(a.signal), yb = positive(b.signal);
    if (b.angle <= 0) left += (b.angle-a.angle) * (ya+yb) / 2;
    else if (a.angle >= 0) right += (b.angle-a.angle) * (ya+yb) / 2;
    else {
      const float y0 = ya + (yb-ya) * (-a.angle) / (b.angle-a.angle);
      left += -a.angle * (ya+y0) / 2;
      right += b.angle * (y0+yb) / 2;
    }
  }
  if (left+right > 0) m.asymmetry = (right-left)/(right+left);
  return m;
}
inline float normalized(const Point &p, const Metrics &m) {
  return m.valid ? positive(p.signal)/m.peak : 0;
}
}
