// オフライン試験でRadxaの候補選択を呼び出す。試行開始時に履歴を破棄する。
#define _USE_MATH_DEFINES
#include "atlas_strategy.h"

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif

// 状態はMainの送信フレームからのみ更新する。時間は試行開始からのms。
extern "C" EXPORT int plan_uart(uint8_t *packet, int ms, const uint8_t *frame, int received) {
    static AtlasStrategy s;
    if (ms == 0) s = AtlasStrategy{};
    if (frame) {
        if (!isFeedbackPacketValid(frame, FEEDBACK_PACKET_SIZE) || frame[1]!=FEEDBACK_SYNC1_4WS)
            return 0;
        s.observe(reinterpret_cast<const char *>(frame), received);
        s.bounds(frame + FEEDBACK_PACKET_SIZE + 8 + 48, received);
    }
    return s.plan(packet, ms);
}
