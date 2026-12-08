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

MapManager g_map;

// 迷路情報とスタート地点、ゴール地点を初期化
MapManager::MapManager()
{
  maze_x = MAZESIZE_X;
  maze_y = MAZESIZE_Y;
  mapClear();

  mypos.x = 0;
  mypos.y = 0;
  mypos.dir = north;
  unreachable = false;
  goal_arrived = false;
  goal_arrive_x = goal_arrive_y = 0;
  goal_equalized = false;

  goal_mx = GOAL_X;
  goal_my = GOAL_Y;
  goal_mx2 = GOAL_X2;
  goal_my2 = GOAL_Y2;
}

// 壁情報を未知の状態(スタート地点周辺と外周のみ既知)へ戻す。現在位置・ゴール座標は変えない。
// 詳細は設計メモ §8参照
void MapManager::mapClear(void)
{
  for (int i = 0; i < maze_x; i++) {
    for (int j = 0; j < maze_y; j++) {
      wall[i][j].north = wall[i][j].east = wall[i][j].south = wall[i][j].west =
        _UNKNOWN;  //迷路情報を未知で初期化する
    }
  }

  for (int i = 0; i < maze_x; i++) {
    wall[i][0].south = WALL;               //四方の壁を追加する(南)
    wall[i][maze_y - 1].north = WALL;  //四方の壁を追加する(北)
  }

  for (int i = 0; i < maze_y; i++) {
    wall[0][i].west = WALL;               //四方の壁を追加する(西)
    wall[maze_x - 1][i].east = WALL;  //四方の壁を追加する(東)
  }
  wall[0][0].east = wall[1][0].west = WALL;  //スタート地点の右の壁を追加する
  wall[0][0].north = wall[0][1].south = NOWALL;
}

// 現在位置と向きをスタート地点へ戻す
void MapManager::positionInit(void)
{
  mypos.x = mypos.y = 0;
  mypos.dir = north;
  goal_arrived = false;
}

// ゴール区画の中にいれば、現在位置をゴールした区画として記録する(設計メモ §7)
void MapManager::goalArriveSet(void)
{
  goal_arrive_x = mypos.x;
  goal_arrive_y = mypos.y;
  goal_arrived = posIn(goal_mx, goal_my, goal_mx2, goal_my2);
}

char MapManager::wallDataGet(unsigned char x, unsigned char y, t_global_direction l_global_dir)
{
  switch (l_global_dir) {
    case north:
      return wall[x][y].north;
      break;
    case west:
      return wall[x][y].west;
      break;
    case south:
      return wall[x][y].south;
      break;
    case east:
      return wall[x][y].east;
      break;
    case glob_dir_error:  // 向きが決まっていないときは何もしない
      break;
  }
  return 99;
}

void MapManager::wallDataSet(
  unsigned char x, unsigned char y, t_global_direction l_global_dir, char data)
{
  switch (l_global_dir) {
    case north:
      wall[x][y].north = data;
      break;
    case west:
      wall[x][y].west = data;
      break;
    case south:
      wall[x][y].south = data;
      break;
    case east:
      wall[x][y].east = data;
      break;
    case glob_dir_error:  // 向きが決まっていないときは何もしない
      break;
  }
}

void MapManager::axisUpdate(void)
{
  switch (mypos.dir) {
    case north:
      mypos.y++;
      break;
    case east:
      mypos.x++;
      break;
    case south:
      mypos.y--;
      break;
    case west:
      mypos.x--;
      break;
    case glob_dir_error:  // 向きが決まっていないときは何もしない
      break;
  }
}

void MapManager::nextDir(t_local_direction l_local_dir)
{
  if (l_local_dir == right) {
    switch (mypos.dir) {
      case north:
        mypos.dir = east;
        break;
      case east:
        mypos.dir = south;
        break;
      case south:
        mypos.dir = west;
        break;
      case west:
        mypos.dir = north;
        break;
      case glob_dir_error:  // 向きが決まっていないときは何もしない
        break;
    }
  } else if (l_local_dir == left) {
    switch (mypos.dir) {
      case north:
        mypos.dir = west;
        break;
      case east:
        mypos.dir = north;
        break;
      case south:
        mypos.dir = east;
        break;
      case west:
        mypos.dir = south;
        break;
      case glob_dir_error:  // 向きが決まっていないときは何もしない
        break;
    }
  }
}

// センサの壁判定を現在位置と隣接マスへ記録
void MapManager::wallSet(bool IS_SEN_F, bool IS_SEN_R, bool IS_SEN_L)
{
  switch (mypos.dir) {
    case north:
      wall[mypos.x][mypos.y].north = IS_SEN_F ? WALL : NOWALL;
      wall[mypos.x][mypos.y].east = IS_SEN_R ? WALL : NOWALL;
      wall[mypos.x][mypos.y].west = IS_SEN_L ? WALL : NOWALL;
      if (mypos.y < (maze_y - 1)) wall[mypos.x][mypos.y + 1].south = IS_SEN_F ? WALL : NOWALL;
      if (mypos.x < (maze_x - 1)) wall[mypos.x + 1][mypos.y].west = IS_SEN_R ? WALL : NOWALL;
      if (mypos.x > 0) wall[mypos.x - 1][mypos.y].east = IS_SEN_L ? WALL : NOWALL;
      break;
    case east:
      wall[mypos.x][mypos.y].east = IS_SEN_F ? WALL : NOWALL;
      wall[mypos.x][mypos.y].south = IS_SEN_R ? WALL : NOWALL;
      wall[mypos.x][mypos.y].north = IS_SEN_L ? WALL : NOWALL;
      if (mypos.x < (maze_x - 1)) wall[mypos.x + 1][mypos.y].west = IS_SEN_F ? WALL : NOWALL;
      if (mypos.y > 0) wall[mypos.x][mypos.y - 1].north = IS_SEN_R ? WALL : NOWALL;
      if (mypos.y < (maze_y - 1)) wall[mypos.x][mypos.y + 1].south = IS_SEN_L ? WALL : NOWALL;
      break;
    case south:
      wall[mypos.x][mypos.y].south = IS_SEN_F ? WALL : NOWALL;
      wall[mypos.x][mypos.y].west = IS_SEN_R ? WALL : NOWALL;
      wall[mypos.x][mypos.y].east = IS_SEN_L ? WALL : NOWALL;
      if (mypos.y > 0) wall[mypos.x][mypos.y - 1].north = IS_SEN_F ? WALL : NOWALL;
      if (mypos.x > 0) wall[mypos.x - 1][mypos.y].east = IS_SEN_R ? WALL : NOWALL;
      if (mypos.x < (maze_x - 1)) wall[mypos.x + 1][mypos.y].west = IS_SEN_L ? WALL : NOWALL;
      break;
    case west:
      wall[mypos.x][mypos.y].west = IS_SEN_F ? WALL : NOWALL;
      wall[mypos.x][mypos.y].north = IS_SEN_R ? WALL : NOWALL;
      wall[mypos.x][mypos.y].south = IS_SEN_L ? WALL : NOWALL;
      if (mypos.x > 0) wall[mypos.x - 1][mypos.y].east = IS_SEN_F ? WALL : NOWALL;
      if (mypos.y < (maze_y - 1)) wall[mypos.x][mypos.y + 1].south = IS_SEN_R ? WALL : NOWALL;
      if (mypos.y > 0) wall[mypos.x][mypos.y - 1].north = IS_SEN_L ? WALL : NOWALL;
      break;
    case glob_dir_error:  // 向きが決まっていないときは何もしない
      break;
  }
}

// 最短歩数が同じ方向の優先度を比較して次の方向を選択
void MapManager::stepMapSet(
  unsigned char posX, unsigned char posY, t_global_direction l_global_dir, int * little,
  t_global_direction * now_dir, int * priority)
{
  int tmp_priority;
  tmp_priority = priorityGet(posX, posY, l_global_dir);
  if (steps_map[posX][posY] < *little) {
    *little = steps_map[posX][posY];
    *now_dir = l_global_dir;
    *priority = tmp_priority;
  } else if (steps_map[posX][posY] == *little) {
    if (*priority < tmp_priority) {
      *now_dir = l_global_dir;
      *priority = tmp_priority;
    }
  }
}

t_local_direction MapManager::nextGdir(t_global_direction * p_global_dir)
{
  switch (*p_global_dir) {
    case north:
      switch (mypos.dir) {
        case north:
          return front;
          break;
        case east:
          return left;
          break;
        case south:
          return rear;
          break;
        case west:
          return right;
          break;
        default:
          return loca_dir_error;
          break;
      }
      break;
    case east:
      switch (mypos.dir) {
        case east:
          return front;
          break;
        case south:
          return left;
          break;
        case west:
          return rear;
          break;
        case north:
          return right;
          break;
        default:
          return loca_dir_error;
          break;
      }
      break;
    case south:
      switch (mypos.dir) {
        case south:
          return front;
          break;
        case west:
          return left;
          break;
        case north:
          return rear;
          break;
        case east:
          return right;
          break;
        default:
          return loca_dir_error;
          break;
      }
      break;
    case west:
      switch (mypos.dir) {
        case west:
          return front;
          break;
        case north:
          return left;
          break;
        case east:
          return rear;
          break;
        case south:
          return right;
          break;
        default:
          return loca_dir_error;
          break;
      }
      break;
    default:
      return loca_dir_error;
      break;
  }
}

t_local_direction MapManager::nextDirGet(
  char x, char y, char x2, char y2, t_global_direction * p_global_dir)
{
  int little, priority;

  searchMapMake(x, y, x2, y2);
  little = 65535;
  priority = 0;

  if ((wall[mypos.x][mypos.y].north != WALL) && (mypos.y < (maze_y - 1))) {
    stepMapSet(mypos.x, mypos.y + 1, north, &little, p_global_dir, &priority);
  }
  if ((wall[mypos.x][mypos.y].east != WALL) && (mypos.x < (maze_x - 1))) {
    stepMapSet(mypos.x + 1, mypos.y, east, &little, p_global_dir, &priority);
  }
  if ((wall[mypos.x][mypos.y].south != WALL) && (mypos.y > 0)) {
    stepMapSet(mypos.x, mypos.y - 1, south, &little, p_global_dir, &priority);
  }
  if ((wall[mypos.x][mypos.y].west != WALL) && (mypos.x > 0)) {
    stepMapSet(mypos.x - 1, mypos.y, west, &little, p_global_dir, &priority);
  }

  if (steps_map[mypos.x][mypos.y] == 65535) {
    unreachableWait();
    return loca_dir_error;
  } else {
    return nextGdir(p_global_dir);
  }

  return front;
}

// 現在位置が(x,y)-(x2,y2)の長方形(対角2座標、順不同)に入っているか
bool MapManager::posIn(short x, short y, short x2, short y2)
{
  const short px = mypos.x, py = mypos.y;
  return (px >= min(x, x2)) && (px <= max(x, x2)) && (py >= min(y, y2)) && (py <= max(y, y2));
}

// 歩数マップを未到達で埋め、目標の長方形内の全区画を0にする(複数区画ゴール、設計メモ §7)
void MapManager::stepMapInit(int x, int y, int x2, int y2)
{
  for (int i = 0; i < maze_x; i++) {
    for (int j = 0; j < maze_y; j++) {
      steps_map[i][j] = 65535;
    }
  }
  for (int i = max(min(x, x2), 0); i <= min(max(x, x2), maze_x - 1); i++) {
    for (int j = max(min(y, y2), 0); j <= min(max(y, y2), maze_y - 1); j++) {
      steps_map[i][j] = 0;
    }
  }
}

void MapManager::stepMapMake(int x, int y, int x2, int y2, bool known_only)
{
  bool change_flag;
  // 通れる辺か。探索では未知の壁も通れるとみなし、最短走行では壁がないと確定した辺だけを通る
  auto passable = [&](char w) { return known_only ? (w == NOWALL) : (w != WALL); };

  stepMapInit(x, y, x2, y2);

  do {
    change_flag = false;
    for (int i = 0; i < maze_x; i++) {
      for (int j = 0; j < maze_y; j++) {
        if (steps_map[i][j] == 65535) continue;
        if ((j < (maze_y - 1)) && passable(wall[i][j].north) && (steps_map[i][j + 1] == 65535)) {
          steps_map[i][j + 1] = steps_map[i][j] + 1;
          change_flag = true;
        }

        if ((i < (maze_x - 1)) && passable(wall[i][j].east) && (steps_map[i + 1][j] == 65535)) {
          steps_map[i + 1][j] = steps_map[i][j] + 1;
          change_flag = true;
        }

        if ((j > 0) && passable(wall[i][j].south) && (steps_map[i][j - 1] == 65535)) {
          steps_map[i][j - 1] = steps_map[i][j] + 1;
          change_flag = true;
        }

        if ((i > 0) && passable(wall[i][j].west) && (steps_map[i - 1][j] == 65535)) {
          steps_map[i - 1][j] = steps_map[i][j] + 1;
          change_flag = true;
        }
      }
    }
  } while (change_flag == true);
}

void MapManager::searchMapMake(int x, int y, int x2, int y2)
{
  stepMapMake(x, y, x2, y2, false);

  goal_equalized = false;
  if (goal_arrived) goalStepsEqualize(x, y, x2, y2);
}

bool MapManager::inGoalArea(int cx, int cy)
{
  return (cx >= min(goal_mx, goal_mx2)) && (cx <= max(goal_mx, goal_mx2)) &&
         (cy >= min(goal_my, goal_my2)) && (cy <= max(goal_my, goal_my2));
}

// 復路: ゴール区画の歩数をすべて、ゴールした区画の歩数sにそろえる。ゴール区画を通って入る区画の
// 歩数がsより小さく残らないよう、ゴール区画をsに固定して歩数マップを作り直す。
// 同じ歩数のゴール区画どうしは歩数で選べないので、出口までの区画数goal_exit_distも作る(設計メモ §7)
void MapManager::goalStepsEqualize(int x, int y, int x2, int y2)
{
  const unsigned short s = steps_map[goal_arrive_x][goal_arrive_y];
  if (s == 65535) return;

  stepMapInit(x, y, x2, y2);
  for (int i = 0; i < maze_x; i++) {
    for (int j = 0; j < maze_y; j++) {
      if (inGoalArea(i, j)) steps_map[i][j] = s;
    }
  }

  // 隣の区画の歩数がこの区画の歩数+1より大きければ、+1の値にする。ゴール区画は変えない
  static const signed char dx[4] = {0, 1, 0, -1};  // north, east, south, west
  static const signed char dy[4] = {1, 0, -1, 0};
  auto neighbor = [&](int i, int j, int d, int * ni, int * nj) {
    *ni = i + dx[d];
    *nj = j + dy[d];
    return (*ni >= 0) && (*ni < maze_x) && (*nj >= 0) && (*nj < maze_y) &&
           (wallDataGet(i, j, (t_global_direction)d) != WALL);
  };
  bool change_flag;
  do {
    change_flag = false;
    for (int i = 0; i < maze_x; i++) {
      for (int j = 0; j < maze_y; j++) {
        if (steps_map[i][j] == 65535) continue;
        for (int d = 0; d < 4; d++) {
          int ni, nj;
          if (!neighbor(i, j, d, &ni, &nj) || inGoalArea(ni, nj)) continue;
          if (steps_map[ni][nj] > steps_map[i][j] + 1) {
            steps_map[ni][nj] = steps_map[i][j] + 1;
            change_flag = true;
          }
        }
      }
    }
  } while (change_flag == true);

  // 出口(ゴールの外の歩数がsより小さい区画へ出られるゴール区画)を0とし、ゴール区画の中だけで広げる
  for (int i = 0; i < maze_x; i++) {
    for (int j = 0; j < maze_y; j++) {
      goal_exit_dist[i][j] = 255;
      if (!inGoalArea(i, j)) continue;
      for (int d = 0; d < 4; d++) {
        int ni, nj;
        if (neighbor(i, j, d, &ni, &nj) && !inGoalArea(ni, nj) && (steps_map[ni][nj] < s)) {
          goal_exit_dist[i][j] = 0;
        }
      }
    }
  }
  do {
    change_flag = false;
    for (int i = 0; i < maze_x; i++) {
      for (int j = 0; j < maze_y; j++) {
        if (goal_exit_dist[i][j] >= 254) continue;
        for (int d = 0; d < 4; d++) {
          int ni, nj;
          if (!neighbor(i, j, d, &ni, &nj) || !inGoalArea(ni, nj)) continue;
          if (goal_exit_dist[ni][nj] > goal_exit_dist[i][j] + 1) {
            goal_exit_dist[ni][nj] = goal_exit_dist[i][j] + 1;
            change_flag = true;
          }
        }
      }
    }
  } while (change_flag == true);
  goal_equalized = true;
}

int MapManager::priorityGet(unsigned char x, unsigned char y, t_global_direction dir)
{
  int priority;

  // 復路のゴール区画は、出口までの区画数が少ないほど優先する。向きと未知の壁で選ぶと、
  // 同じ歩数のゴール区画を回ってから出ることがある(設計メモ §7)
  if (goal_equalized && inGoalArea(x, y) && (goal_exit_dist[x][y] < 255)) {
    return 1000 - goal_exit_dist[x][y];
  }

  priority = 0;

  if (mypos.dir == dir) {
    priority = 2;
  } else if (
    ((mypos.dir == north) && (dir == south)) || ((mypos.dir == east) && (dir == west)) ||
    ((mypos.dir == south) && (dir == north)) || ((mypos.dir == west) && (dir == east))) {
    priority = 0;
  } else {
    priority = 1;
  }

  if (
    (wall[x][y].north == _UNKNOWN) || (wall[x][y].east == _UNKNOWN) ||
    (wall[x][y].south == _UNKNOWN) || (wall[x][y].west == _UNKNOWN)) {
    priority += 4;
  }

  return priority;
}

// ゴールへ行けないことを点滅で知らせる。接触不良による誤判定もあるため、モータを止めて
// スイッチで抜けられるようにする。抜けた後は止めずにすぐ返す(設計メモ §6)
void MapManager::unreachableWait(void)
{
  while (!unreachable && (switchGet() == 0)) {
    motorDisable();
    ledSet(0x0a);
    delay(500);
    ledSet(0x05);
    delay(500);
  }
  unreachable = true;
}

// ---- 最短走行(設計メモ §9) ----

bool MapManager::fastMapMake(short x, short y, short x2, short y2)
{
  stepMapMake(x, y, x2, y2, true);
  if (steps_map[mypos.x][mypos.y] == 65535) {
    Serial.printf("fast run: goal unreachable\r\n");
    unreachableWait();
    return false;
  }
  Serial.printf("fast run: %d steps\r\n", steps_map[mypos.x][mypos.y]);
  return true;
}

// 壁がないと確定した隣の区画のうち、歩数が最小の方向へ進む。同じ歩数なら直進を選び、曲がる回数を減らす
t_local_direction MapManager::fastDirGet(t_global_direction * p_global_dir)
{
  static const signed char dx[4] = {0, 1, 0, -1};  // north, east, south, west
  static const signed char dy[4] = {1, 0, -1, 0};
  unsigned short little = 65535;
  bool found = false;

  for (int d = 0; d < 4; d++) {
    const int nx = mypos.x + dx[d], ny = mypos.y + dy[d];
    if ((nx < 0) || (nx >= maze_x) || (ny < 0) || (ny >= maze_y)) continue;
    if (wallDataGet(mypos.x, mypos.y, (t_global_direction)d) != NOWALL) continue;
    const unsigned short step = steps_map[nx][ny];
    if ((step < little) || ((step == little) && (d == (int)mypos.dir))) {
      little = step;
      *p_global_dir = (t_global_direction)d;
      found = true;
    }
  }

  // 歩数マップの作り方に誤りがなければ起きない
  if (!found || (little >= steps_map[mypos.x][mypos.y])) {
    Serial.printf("fast run: no way at (%d,%d)\r\n", mypos.x, mypos.y);
    unreachableWait();
    return loca_dir_error;
  }
  return nextGdir(p_global_dir);
}
