// Copyright 2025 RT Corporation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "pico_common.h"

FAST g_fast;

// 既知の迷路情報で歩数マップを作り、直進が続く区間はまとめてmax_speedまで加速して走る。
// 曲がり角では半区画で止まってその場で回る(設計メモ §9)
void FAST::run(short gx, short gy, short gx2, short gy2)
{
  t_global_direction glob_nextdir;
  int straight_count = 0;
  const int turn_speed = g_run.stoppableSpeed(HALF_SECTION);  // 旋回・ゴール前後の速度

  // 走行中は壁情報が変わらないので、歩数マップは走り出す前に1回だけ作る
  if (!g_map.fastMapMake(gx, gy, gx2, gy2)) return;

  // 次の方向へ向きを合わせる
  switch (g_map.fastDirGet(&glob_nextdir)) {
    case right:
      g_run.rotate(right, 1);
      break;
    case left:
      g_run.rotate(left, 1);
      break;
    case rear:
      g_run.rotate(right, 2);
      break;
    case loca_dir_error:
      // motorDisable()はfastDirGet()の中で実行済み(設計メモ §6)
      return;
    default:
      break;
  }

  g_run.startAccelerate(HALF_SECTION, turn_speed);
  g_map.mypos.dir = glob_nextdir;
  g_map.axisUpdate();

  // 区画へ入るたびに次の方向を決める。直進は数えるだけにして、曲がり角の手前でまとめて走る
  while (!g_map.posIn(gx, gy, gx2, gy2)) {
    const t_local_direction dir = g_map.fastDirGet(&glob_nextdir);
    switch (dir) {
      case front:
        straight_count++;
        break;
      case right:
      case left:
        if (straight_count > 0) {
          g_run.straight(
            straight_count * SECTION, turn_speed, g_run.max_speed, turn_speed, g_run.fast_accel);
          straight_count = 0;
        }
        ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
        g_run.decelerate(HALF_SECTION, turn_speed);
        g_run.rotate(dir, 1);
        g_run.accelerate(HALF_SECTION, turn_speed);
        break;
      case loca_dir_error:
        // motorDisable()はfastDirGet()の中で実行済み(設計メモ §6)
        return;
      default:
        break;
    }
    g_map.mypos.dir = glob_nextdir;
    g_map.axisUpdate();
  }
  if (straight_count > 0) {
    g_run.straight(
      straight_count * SECTION, turn_speed, g_run.max_speed, turn_speed, g_run.fast_accel);
  }
  // 復路の探索が最初の向きを未知の壁で決めないよう、入ったゴール区画の壁を記録する(設計メモ §9)
  g_map.wallSet(g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall, g_sensor.sen_l.is_wall);
  ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
  g_run.decelerate(HALF_SECTION, turn_speed);
}
