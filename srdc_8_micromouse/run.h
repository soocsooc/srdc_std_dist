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

#ifndef SRC_RUN_H_
#define SRC_RUN_H_

#include "map_manager.h"  // t_local_direction

typedef struct
{
  double control;
  double error;
  double kp;
  bool enable;
} t_control;

typedef enum { MOT_FORWARD = 1, MOT_BACK = 2 } t_CW_CCW;

class RUN
{
private:
public:
  volatile double accel;
  volatile double speed;
  volatile double speed_target_r;
  volatile double speed_target_l;
  volatile double upper_speed_limit;
  volatile double lower_speed_limit;
  float search_accel;
  short search_speed;
  short max_speed;
  float turn_accel;
  float fast_accel;  // 最短走行で複数区画をまとめて走るstraight()の加速度[m/s^2]
  short uturn_back_len;   // uTurn()のバック距離[mm]
  short wall_return_len;  // 壁に当てた後、区画中心へ戻る前進距離[mm](uTurn()・走行開始時)
  short uturn_speed;      // uTurn()のバック/前進の速度[mm/s]
  t_control con_wall;

  float tire_diameter;
  float tread_width;
  float pulse;  // 1パルスで進む距離[mm]

  RUN();
  void interrupt(void);
  void counterClear(void);
  // accは加減速の加速度[m/s^2]。0ならsearch_accel
  void straight(int len, int init_speed, int max_sp, int finish_speed, float acc = 0.0f);
  void accelerate(int len, int finish_speed);
  void oneStep(int len, int init_speed);
  void decelerate(int len, float init_speed);
  int stoppableSpeed(int len);
  void rotate(t_local_direction dir, int times);
  // (90度旋回->バック->前進)×2で、壁に当てながら180度回る(設計メモ §5)
  void uTurn(t_local_direction dir);
  // 走行開始時に位置を合わせる。後ろの壁に当ててからwall_return_len前進する(設計メモ §5)
  void alignStartPosition(void);
  // 走行開始時の加速。align=trueなら先にalignStartPosition()で区画中心へ合わせる(設計メモ §5)
  void startAccelerate(int len, int finish_speed, bool align = true);

private:
  int step_lr_len, step_lr;
  void dirSet(t_CW_CCW dir_left, t_CW_CCW dir_right);
  void speedSet(double l_speed, double r_speed);
  void stepGet(void);
  void stay(float l_speed);
  void stop(void);
  void moveFixed(t_CW_CCW dir, int len, int spd);
};

extern RUN g_run;

void controlInterrupt(void);

#endif /* SRC_RUN_H_ */
