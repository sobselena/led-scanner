#include "../Analysis.h"
#include <assert.h>
#include <stdio.h>
#include <initializer_list>
using namespace LedAnalysis;

Dataset gaussian(float center=0, float sigma=15, int step=1) {
  Dataset d; d.step=step;
  for (int angle=-90;angle<=90;angle+=step) {
    Point &p=d.points[d.count++];
    p.angle=angle; p.dark=.02f;
    p.signal=expf(-.5f*powf((angle-center)/sigma,2));
    p.light=p.dark+p.signal; p.noise=.00001f;
  }
  return d;
}
int main() {
  for (int step : {1,2,5}) {
    Dataset d=gaussian(0,15,step); Metrics m=analyze(d);
    assert(m.valid && m.leftFound && m.rightFound);
    assert(fabsf(m.peakAngle)<.001f);
    assert(fabsf(m.fwhm - 2.354820f*15) < .25f);
    assert(fabsf(m.asymmetry)<.00001f);
    assert(d.count==180/step+1);
  }
  Dataset shifted=gaussian(12); Metrics sm=analyze(shifted);
  assert(sm.peakAngle==12 && sm.asymmetry>0);
  Dataset flat=gaussian();
  for (auto &p:flat.points) p.signal=1;
  Metrics fm=analyze(flat);
  assert(fm.valid && !fm.leftFound && !fm.rightFound && isnan(fm.fwhm));
  Dataset edge=gaussian(85); Metrics em=analyze(edge);
  assert(em.leftFound && !em.rightFound && isnan(em.fwhm));
  Dataset dark=gaussian();
  for (auto &p:dark.points) p.signal=.001f;
  assert(!analyze(dark).valid);
  for (auto &p:dark.points) p.signal=-.5f;
  assert(!analyze(dark).valid);
  Dataset noisy=gaussian();
  for (auto &p:noisy.points) p.noise=.2f;
  assert(!analyze(noisy).valid);
  Dataset invalid=gaussian(); invalid.points[30].signal=NAN;
  assert(!analyze(invalid).valid);
  invalid=gaussian(); invalid.points[1].angle=invalid.points[0].angle;
  assert(!analyze(invalid).valid);
  Dataset clipped=gaussian(); clipped.points[0].signal=-.01f;
  assert(normalized(clipped.points[0],analyze(clipped))==0);
  const float scale=3200.0f/360;
  assert(angleToSteps(-90,scale)==-800 && angleToSteps(90,scale)==800);
  for (int a=-90;a<=90;++a)
    assert(fabsf(angleToSteps(float(a),scale)/scale-a)<=.5f/scale+.00001f);
  puts("PASS: Gaussian FWHM at 1/2/5 degrees, symmetry, shifted peak, missing crossings,");
  puts("      weak/noisy/negative/invalid data, normalization, absolute step rounding.");
}
