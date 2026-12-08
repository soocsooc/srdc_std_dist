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

SEARCH g_search;

// 区画中心で180度回転する。前壁と左壁があればuTurn(right)、前壁と右壁があればuTurn(left)で壁に当てて
// 位置を補正し、どちらでもなければその場でrotate(right, 2)する(設計メモ §4)
void SEARCH::turnBack(bool wall_f, bool wall_r, bool wall_l)
{
  if (wall_f && wall_l) {
    g_run.uTurn(right);
  } else if (wall_f && wall_r) {
    g_run.uTurn(left);
  } else {
    g_run.rotate(right, 2);
  }
}

// 左手法で走行しながら通った区画の壁情報をg_mapに記録する。ゴール区画到達かスイッチ押下で終了。
// myposは呼び出し前にg_map.positionInit()で初期化しておくこと
void SEARCH::lefthandGetWall(char gx, char gy, char gx2, char gy2)
{
  const int cruise_speed = g_run.stoppableSpeed(HALF_SECTION);  // 半区画で止まり切れる巡航速度

  // スタート区画から北へ半区画進み、最初の区画に入る
  g_run.startAccelerate(HALF_SECTION, cruise_speed);
  g_map.axisUpdate();

  while (1) {
    // 現在区画の壁情報を記録する。記録と進む方向の判断に同じ値を使うよう、ここで1回だけ読む
    const bool wall_f = g_sensor.sen_f.is_wall;
    const bool wall_r = g_sensor.sen_r.is_wall;
    const bool wall_l = g_sensor.sen_l.is_wall;
    g_map.wallSet(wall_f, wall_r, wall_l);
    ledWallShow(wall_l, wall_f, wall_r);

    // ゴール到達、またはスイッチ押下で探索終了
    if (g_map.posIn(gx, gy, gx2, gy2) || switchPressed()) {
      break;
    }

    if (wall_l == false) {
      // 左が開いている → 左折して1区画進む
      g_run.decelerate(HALF_SECTION, cruise_speed);
      g_run.rotate(left, 1);
      g_map.nextDir(left);
      g_run.accelerate(HALF_SECTION, cruise_speed);
    } else if (wall_f == false) {
      // 前が開いている → 直進して1区画進む
      g_run.oneStep(SECTION, cruise_speed);
    } else if (wall_r == false) {
      // 右が開いている → 右折して1区画進む
      g_run.decelerate(HALF_SECTION, cruise_speed);
      g_run.rotate(right, 1);
      g_map.nextDir(right);
      g_run.accelerate(HALF_SECTION, cruise_speed);
    } else {
      // 行き止まり → 壁に当てながら180度回り、来た区画へ戻る
      g_run.decelerate(HALF_SECTION, cruise_speed);
      turnBack(wall_f, wall_r, wall_l);
      g_map.nextDir(right);
      g_map.nextDir(right);
      g_run.accelerate(HALF_SECTION, cruise_speed);
    }
    g_map.axisUpdate();
  }

  // 半区画で減速停止(迷路情報の保存は呼び出し元の modeExec で行う)
  g_run.decelerate(HALF_SECTION, cruise_speed);
  switchGet();  // スイッチで終えたときは、離されるのを待つ
}

// 足立法で壁情報を更新しながら(gx,gy)-(gx2,gy2)の長方形まで探索する。区画境界ごとに壁を記録し、
// 歩数マップが小さくなる方向へ進む。曲がるときは半区画で止まってその場で回る
void SEARCH::adachi(char gx, char gy, char gx2, char gy2)
{
  t_global_direction glob_nextdir;
  const int cruise_speed = g_run.stoppableSpeed(HALF_SECTION);  // 半区画で止まり切れる巡航速度

  // 現在位置から最初の進行方向へ向きを合わせる
  switch (g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir)) {
    case front:
      break;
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
      // 壁情報の誤りなどでゴールへ行けないと判定した。motorDisable()はnextDirGet()の中で実行済み
      // (設計メモ §6)
      return;
  }

  // 後ろ壁に合わせるのはスタート区画から出るときだけ(復路の開始は後ろに壁がない、設計メモ §5)
  g_run.startAccelerate(HALF_SECTION, cruise_speed, (g_map.mypos.x == 0) && (g_map.mypos.y == 0));
  g_map.mypos.dir = glob_nextdir;
  g_map.axisUpdate();

  // センサで壁情報を更新し、次の方向へ進む
  while (!g_map.posIn(gx, gy, gx2, gy2)) {
    // 記録と進む方向の判断に同じ値を使うよう、ここで1回だけ読む
    const bool wall_f = g_sensor.sen_f.is_wall;
    const bool wall_r = g_sensor.sen_r.is_wall;
    const bool wall_l = g_sensor.sen_l.is_wall;
    g_map.wallSet(wall_f, wall_r, wall_l);
    ledWallShow(wall_l, wall_f, wall_r);

    switch (g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir)) {
      case front:
        g_run.oneStep(SECTION, cruise_speed);
        break;
      case right:
        g_run.decelerate(HALF_SECTION, cruise_speed);
        g_run.rotate(right, 1);
        g_run.accelerate(HALF_SECTION, cruise_speed);
        break;
      case left:
        g_run.decelerate(HALF_SECTION, cruise_speed);
        g_run.rotate(left, 1);
        g_run.accelerate(HALF_SECTION, cruise_speed);
        break;
      case rear:
        // 当てる壁のある側へ回る(設計メモ §4)
        g_run.decelerate(HALF_SECTION, cruise_speed);
        turnBack(wall_f, wall_r, wall_l);
        g_run.accelerate(HALF_SECTION, cruise_speed);
        break;
      case loca_dir_error:
        // motorDisable()はnextDirGet()の中で実行済み(設計メモ §6)
        return;
    }

    g_map.mypos.dir = glob_nextdir;  // 方向を更新
    g_map.axisUpdate();
  }

  g_map.wallSet(g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall, g_sensor.sen_l.is_wall);
  ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
  g_run.decelerate(HALF_SECTION, cruise_speed);
}
