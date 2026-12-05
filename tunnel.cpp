// tunnel.cpp - the per-pixel inner loop of the neon tunnel renderer.
// Kept out of the header so it can live in IRAM on the ESP32 (see TUNNEL_HOT).
#include "tunnel.h"

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

namespace kaleido {

TUNNEL_HOT void Tunnel::renderSpan(const uint32_t* g, uint16_t* out, int x0, int x1) const {
  const uint16_t* rot = rot_;
  const uint32_t* J   = J_;
  const uint32_t* D   = D_;
  const uint16_t* CL  = cl_;
  const int32_t   ds  = dScale_;

  for (int x = x0; x < x1; x++) {
    const uint32_t e  = g[x];
    const uint32_t ri = e & 0xFFFF;
    // fold the (spun) angle into half a hexagon side: 0 = vertex .. 0x7FFF = side midpoint
    uint32_t p = (((e >> 16) + rot[ri]) * 6) & 0xFFFF;
    if (p & 0x8000) p = 0xFFFF - p;
    const uint32_t jt = J[p >> 6];
    const uint32_t dv = D[(ri * (jt & 0xFFFF)) >> 12];  // depth at this hexagon radius
    // distance to the nearest panel edge, across (fu) and along the tunnel (fd)
    int32_t fd = dv & 0xFF;
    if (fd > 128) fd = 256 - fd;
    fd = (fd * ds) >> 8;
    int32_t fu = (jt >> 16) & 0xFF;
    if (fu > 128) fu = 256 - fu;
    int32_t d = (fu < fd ? fu : fd) >> 2;
    if (d > 31) d = 31;
    // colour pair rides with the ring (and alternates across the side)
    const uint32_t c = (((dv >> 8) & 0xFF) + (jt >> 24) * 3) & 7;
    out[x] = CL[(dv >> 16) + (c << 5) + (uint32_t)d];
  }
}

}  // namespace kaleido
