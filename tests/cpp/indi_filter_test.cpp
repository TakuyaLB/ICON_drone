#include "indi_filter.h"
#include <cassert>
#include <cmath>
#include <limits>
int main() {
  IndiFilter f;
  const IndiFilter::Vec hover{0,0,9.81}, low{0,0,8.81};
  auto q=f.update(hover,low,.01,9.81);
  assert(q==hover); // initialization is bumpless
  q=f.update(hover,low,.01,9.81);
  assert(std::abs(q[2]-10.81)<1e-9);
  f.reset(); q=f.update(hover,hover,.01,9.81); assert(q==hover);
  q=f.update(hover,{100,0,9.81},.01,9.81); assert(std::abs(q[0]+5)<1e-9);
  q=f.update(hover,hover,-1,9.81); assert(q==hover);
  q=f.update(hover,low,.01,9.81); assert(q==hover);
  bool threw=false;
  try { f.update({NAN,0,0},hover,.01,9.81); } catch (const std::invalid_argument&) { threw=true; }
  assert(threw);
}
