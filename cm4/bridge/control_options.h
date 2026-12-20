// 位置制御の起動引数のうち、"a,b" のような複合値を解釈する共有ヘルパー。
//
// forward_ai_cmd_v2（実機）と cm4_sim（シミュレータ）が同じ引数を同じ範囲で受け付け、
// 同じ文言で拒否するための唯一の定義。範囲の検査は position_controller の setter が行う。
#pragma once

#include <stdio.h>

#include "../control/position_controller.h"

namespace orion
{

// --latency-comp-body-ms '前後,左右'（各 0〜400 ms）。不正なら理由を stderr へ出して false。
inline bool parseBodyLatencyCompOption(const char * text, PositionControllerConfig * config)
{
  float l[2];
  if (sscanf(text, "%f,%f", &l[0], &l[1]) == 2 && setBodyLatencyComp(config, l[0], l[1])) return true;
  fprintf(stderr, "--latency-comp-body-ms は '前後,左右'（各 0〜400 ms）で指定してください: %s\n", text);
  return false;
}

// --body-map 'm00,m01,m10,m11'（単位行列に近い値）。不正なら理由を stderr へ出して false。
inline bool parseBodyMapOption(const char * text, PositionControllerConfig * config)
{
  float m[4];
  if (sscanf(text, "%f,%f,%f,%f", &m[0], &m[1], &m[2], &m[3]) == 4 && setBodyVelocityMap(config, m[0], m[1], m[2], m[3])) return true;
  fprintf(stderr, "--body-map は 'm00,m01,m10,m11'（単位行列に近い値）で指定してください: %s\n", text);
  return false;
}

}  // namespace orion
