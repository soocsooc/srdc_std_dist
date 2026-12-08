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

#ifndef MAP_MANAGER_H_
#define MAP_MANAGER_H_

#define MAZESIZE_MAX (16)  //配列の大きさ。実際の迷路の大きさはmaze_x/maze_y(設計メモ §7)

#define _UNKNOWN 2  //壁があるかないか判らない状態の場合の値
#define NOWALL 0    //壁がない場合の値
#define WALL 1      //壁がある場合の値

typedef struct
{
  unsigned char west : 2;   //西の壁情報bit7-6
  unsigned char south : 2;  //南の壁情報 bit5-4
  unsigned char east : 2;   //東の壁情報 bit3-2
  unsigned char north : 2;  //北の壁情報 bit1-0
} t_wall;                   //壁情報を格納する構造体(ビットフィールド)

typedef enum { front, right, left, rear, loca_dir_error } t_local_direction;

typedef enum { north, east, south, west, glob_dir_error } t_global_direction;

typedef struct
{
  unsigned char x;
  unsigned char y;
  t_global_direction dir;
} t_position;

class MapManager
{
public:
  MapManager();

  t_position mypos;
  short maze_x, maze_y;  // 迷路の大きさ[区画](parameter.hのMAZESIZE_X/Y、設計メモ §7)
  // ゴール区画(長方形の対角2座標)。1区画のときは2座標を同じにする(設計メモ §7)
  short goal_mx, goal_my, goal_mx2, goal_my2;
  // ゴールへ行けないと判定し、スイッチで抜けたときtrue。modeExec()が復路以降を中断するのに使う(設計メモ §6)
  bool unreachable;

  void axisUpdate(void);
  void nextDir(t_local_direction dir);
  // 探索で次に進む方向。目標は(x,y)-(x2,y2)の長方形。スタートへ戻るときは(0,0,0,0)
  t_local_direction nextDirGet(char x, char y, char x2, char y2, t_global_direction * dir);
  // 最短走行の歩数マップを作る。壁がないと確定した辺(NOWALL)だけを通る。
  // 現在位置からゴールへ行けなければ点滅で知らせてfalseを返す(設計メモ §9)
  bool fastMapMake(short x, short y, short x2, short y2);
  // fastMapMake()で作った歩数マップで、最短走行の次の方向を決める。区画へ入るたびに呼ぶ
  t_local_direction fastDirGet(t_global_direction * dir);
  // ゴールへ行けないことを点滅で知らせ、スイッチで抜けるまで待つ(設計メモ §6)
  void unreachableWait(void);
  bool posIn(short x, short y, short x2, short y2);  // 現在位置が長方形内か
  void positionInit(void);
  // 現在位置をゴールした区画として記録する。復路の歩数マップでゴール区画の歩数をそろえるのに使う(設計メモ §7)
  void goalArriveSet(void);
  void mapClear(void);
  void wallDataSet(unsigned char x, unsigned char y, t_global_direction dir, char data);
  char wallDataGet(unsigned char x, unsigned char y, t_global_direction dir);
  void wallSet(bool IS_SEN_F, bool IS_SEN_R, bool IS_SEN_L);

private:
  unsigned short steps_map[MAZESIZE_MAX][MAZESIZE_MAX];  //歩数マップ
  t_wall wall[MAZESIZE_MAX][MAZESIZE_MAX];               //壁の情報を格納する構造体配列
  // goalArriveSet()で記録したゴールの区画。positionInit()で無効に戻す
  bool goal_arrived;
  unsigned char goal_arrive_x, goal_arrive_y;
  // goalStepsEqualize()でゴール区画の歩数をそろえたときtrue。goal_exit_distはゴール区画から
  // ゴールエリアの出口までの区画数(出口は0、行けなければ255)
  bool goal_equalized;
  unsigned char goal_exit_dist[MAZESIZE_MAX][MAZESIZE_MAX];

  void stepMapSet(
    unsigned char posX, unsigned char posY, t_global_direction l_global_dir, int * little,
    t_global_direction * now_dir, int * priority);
  t_local_direction nextGdir(t_global_direction * p_global_dir);
  // 歩数マップを作る。known_only=falseなら未知の壁も通れるとみなし(探索)、trueなら壁がないと確定した辺だけを通る(最短走行)
  void stepMapMake(int x, int y, int x2, int y2, bool known_only);
  void searchMapMake(int x, int y, int x2, int y2);
  void stepMapInit(int x, int y, int x2, int y2);
  void goalStepsEqualize(int x, int y, int x2, int y2);
  bool inGoalArea(int cx, int cy);  // (cx,cy)がゴールの長方形内か
  int priorityGet(unsigned char x, unsigned char y, t_global_direction dir);
};

extern MapManager g_map;

#endif  // MAP_MANAGER_H_