// オフライン試験でRadxaの候補選択を呼び出す。試行開始時に履歴を破棄する。
#define _USE_MATH_DEFINES
#include "atlas_strategy.h"

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif

extern "C" EXPORT int plan(uint8_t *packet, int ms, double yaw, const double *angles,
                           const double *rpm, const int *limits) {
    static AtlasStrategy s;
    if (ms == 0) s = AtlasStrategy{};
    s.valid = s.ranged = true;
    s.stamp = s.range_stamp = ms;
    s.yaw = yaw * 180 / M_PI;
    for (int i = 0; i < 4; ++i) {
        s.angle[i] = angles[i];
        s.rps[i] = rpm[i]/60;
        s.lower[i] = -limits[i];
        s.upper[i] = limits[i];
    }
    return s.plan(packet, ms);
}
