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

RUN g_run;

// 走行パラメータはparameter.hの値を使う
RUN::RUN()
{
  speed = 0.0;
  accel = 0.0;
  search_accel = SEARCH_ACCEL;
  search_speed = SEARCH_SPEED;
  max_speed = MAX_SPEED;
  turn_accel = TURN_ACCEL;
  fast_accel = FAST_ACCEL;
  uturn_back_len = UTURN_BACK_LEN;
  wall_return_len = WALL_RETURN_LEN;
  uturn_speed = UTURN_SPEED;
  con_wall.kp = CON_WALL_KP;
  con_wall.enable = false;
  tire_diameter = TIRE_DIAMETER;
  tread_width = TREAD_WIDTH;
  pulse = tire_diameter * PI / PULSE_PER_REV;
}

// 1kHzの制御割り込み(onTimer0)から呼ばれ、RUN::interrupt()で速度と壁制御を更新する
void controlInterrupt(void) { g_run.interrupt(); }

void RUN::interrupt(void)
{

  // 割り込み周期ごとに速度を更新し、上下限で制限

  speed += accel;

  if (speed > upper_speed_limit) {
    speed = upper_speed_limit;
  }
  if (speed < lower_speed_limit) {
    speed = lower_speed_limit;
  }

  // 壁制御が有効なときは左右の壁誤差から左右速度を補正
  if (con_wall.enable == true) {
    // 左の壁誤差に基準値の比(右/左)を掛けて右の大きさにそろえる
    const double lr_ratio = (g_sensor.sen_l.ref > 0)
                              ? (double)g_sensor.sen_r.ref / g_sensor.sen_l.ref
                              : 1.0;
    const double error_r = g_sensor.sen_r.error;
    const double error_l = g_sensor.sen_l.error * lr_ratio;
    if ((g_sensor.sen_r.is_control == true) && (g_sensor.sen_l.is_control == true)) {
      con_wall.error = error_r - error_l;
    } else {
      con_wall.error = 2.0 * (error_r - error_l);
    }
    con_wall.control = 0.001 * speed * con_wall.kp * con_wall.error;
    speed_target_r = speed + con_wall.control;
    speed_target_l = speed - con_wall.control;
  } else {
    // 壁制御を使わない回転中は左右を同じ速度にする
    speed_target_r = speed;
    speed_target_l = speed;
  }

  // 補正後の速度が最低速度を下回らないようにする
  if (speed_target_r < MIN_SPEED) speed_target_r = MIN_SPEED;
  if (speed_target_l < MIN_SPEED) speed_target_l = MIN_SPEED;
}

void RUN::dirSet(t_CW_CCW dir_left, t_CW_CCW dir_right)
{
  stepperDirSet(dir_left == MOT_FORWARD, dir_right == MOT_FORWARD);
}

// 走行パルスのカウンタをクリア
void RUN::counterClear(void) { stepperCounterClear(); }

// 左右の速度[mm/s]をパルス周波数に変換して出力する
void RUN::speedSet(double l_speed, double r_speed) { stepperHzSet(l_speed / pulse, r_speed / pulse); }

// 速度をl_speedに固定し、パルスカウンタを0にして等速で走り続ける
void RUN::stay(float l_speed)
{
  controlInterruptStop();
  speed = (double)l_speed;
  lower_speed_limit = (double)l_speed;
  upper_speed_limit = (double)l_speed;
  accel = 0.0;
  counterClear();
  speedSet(l_speed, l_speed);
  controlInterruptStart();
}

// 左右の走行パルスの合計と走行距離を取得する。走行中は繰り返し呼ばれるので、低電圧の確認もここで行う
void RUN::stepGet(void)
{
  int l, r;
  batteryAlarmCheck();
  stepperCounterGet(&l, &r);
  step_lr = abs(l) + abs(r);
  step_lr_len = (int)((float)step_lr / 2.0 * pulse);
}

// モータを停止し、機体が止まるまで待つ
void RUN::stop(void)
{
  stepperStop();
  delay(STOP_WAIT_MS);
}

// init_speedからmax_spまで加速して直進し、残りの距離が制動距離を切ったらfinish_speedまで減速する。
// finish_speedがMIN_SPEEDなら止まり、それ以外は等速のまま終える。accが0ならsearch_accelで加減速する
void RUN::straight(int len, int init_speed, int max_sp, int finish_speed, float acc)
{
  int obj_step;
  if (acc <= 0.0f) acc = search_accel;

  // 走行パラメータを設定してから割り込み制御を開始
  controlInterruptStop();
  upper_speed_limit = (double)max_sp;
  accel = (double)acc;

  if (init_speed < MIN_SPEED) {
    speed = (double)MIN_SPEED;
  } else {
    speed = (double)init_speed;
  }
  if (finish_speed < MIN_SPEED) {
    finish_speed = MIN_SPEED;
  }
  lower_speed_limit = (double)finish_speed;

  con_wall.enable = true;
  speedSet(speed, speed);
  dirSet(MOT_FORWARD, MOT_FORWARD);
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (
      // 残り距離で減速開始位置を判定
      (int)(len - step_lr_len) <
      (int)(((speed * speed) - (lower_speed_limit * lower_speed_limit)) / (2.0 * 1000.0 * accel))) {
      break;
    }
  }

  accel = -1.0 * acc;

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (step_lr > obj_step) {
      break;
    }
  }

  // 次の動作へつなげる速度があれば停止せず、その速度を維持
  if (finish_speed == MIN_SPEED) {
    stop();
  } else {
    stay(finish_speed);
  }
}

// 最小速度から指定速度まで加速して直進
void RUN::accelerate(int len, int finish_speed)
{
  int obj_step;

  controlInterruptStop();
  accel = search_accel;
  lower_speed_limit = (double)MIN_SPEED;
  speed = (double)MIN_SPEED;
  upper_speed_limit = (double)finish_speed;
  con_wall.enable = true;
  dirSet(MOT_FORWARD, MOT_FORWARD);
  speedSet(speed, speed);
  counterClear();
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (step_lr > obj_step) {
      break;
    }
  }

  stay(finish_speed);
}

// 指定速度で一定距離を直進
void RUN::oneStep(int len, int init_speed)
{
  int obj_step;

  controlInterruptStop();
  accel = 0.0;
  upper_speed_limit = (double)init_speed;
  lower_speed_limit = (double)init_speed;
  speed = (double)init_speed;
  con_wall.enable = true;
  dirSet(MOT_FORWARD, MOT_FORWARD);
  speedSet(speed, speed);
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (step_lr > obj_step) {
      break;
    }
  }

  stay(init_speed);
}

// 指定速度から減速して停止
void RUN::decelerate(int len, float init_speed)
{
  int obj_step;

  controlInterruptStop();
  accel = search_accel;
  upper_speed_limit = init_speed;
  speed = init_speed;
  lower_speed_limit = MIN_SPEED;
  con_wall.enable = true;
  dirSet(MOT_FORWARD, MOT_FORWARD);
  speedSet(speed, speed);
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (
      // 停止に必要な距離へ入ったら減速を開始
      (int)(len - step_lr_len) <
      (int)(((speed * speed) - (MIN_SPEED * MIN_SPEED)) / (2.0 * 1000.0 * accel))) {
      break;
    }
  }

  accel = -1 * search_accel;

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (step_lr > obj_step) {
      break;
    }
  }

  stop();
}

// len[mm]の減速で止まり切れる速度(search_speed上限)。decelerate()が減速し切れず急停止するのを防ぐ
int RUN::stoppableSpeed(int len)
{
  float v_stop = sqrt(MIN_SPEED * MIN_SPEED + 2.0 * 1000.0 * search_accel * len);
  return (int)min((float)search_speed, v_stop);
}

// 指定方向へ90度単位で回転
void RUN::rotate(t_local_direction dir, int times)
{
  int obj_step;
  unsigned long start_ms = millis();
  bool timed_out = false;

  controlInterruptStop();
  accel = turn_accel;
  upper_speed_limit = search_speed;
  lower_speed_limit = MIN_SPEED;
  speed = MIN_SPEED;
  con_wall.enable = false;
  obj_step = (int)(tread_width * PI / 4.0 * (float)times * 2.0 / pulse);

  // 左右モーターを逆方向に回してその場で旋回
  switch (dir) {
    case right:
      dirSet(MOT_FORWARD, MOT_BACK);
      break;
    case left:
      dirSet(MOT_BACK, MOT_FORWARD);
      break;
    default:
      dirSet(MOT_FORWARD, MOT_FORWARD);
      break;
  }
  speedSet(MIN_SPEED, MIN_SPEED);
  counterClear();
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if ((millis() - start_ms) > TURN_TIMEOUT_MS) {
      timed_out = true;
      break;
    }
    if (
      // 回転の残り距離から減速開始位置を判定
      (int)((tread_width * PI / 4.0 * times) - step_lr_len) <
      (int)(((speed * speed) - (MIN_SPEED * MIN_SPEED)) / (2.0 * 1000.0 * accel))) {
      break;
    }
  }

  if (!timed_out) {
    accel = -1.0 * turn_accel;

    while (1) {
      stepGet();
      speedSet(speed_target_l, speed_target_r);
      if ((millis() - start_ms) > TURN_TIMEOUT_MS) {
        timed_out = true;
        break;
      }
      if (step_lr > obj_step) {
        break;
      }
    }
  }

  stop();

  // 基板の接触不良などでstep_lr_lenが進まず、回転が終わらないときに止める(設計メモ §6)
  if (timed_out) {
    buzzerEnable(400);
    delay(200);
    buzzerDisable();
  }
}

// 指定方向(前進/後退)へ一定速度で指定距離だけ動いて停止する
// (Uターンの位置補正など、小さな直線動作用。呼び出し前に停止していることが前提)
void RUN::moveFixed(t_CW_CCW dir, int len, int spd)
{
  int obj_step;

  controlInterruptStop();
  accel = 0.0;
  upper_speed_limit = (double)spd;
  lower_speed_limit = (double)spd;
  speed = (double)spd;
  con_wall.enable = false;
  dirSet(dir, dir);
  speedSet(spd, spd);
  counterClear();
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (step_lr > obj_step) {
      break;
    }
  }

  stop();
}

// 行き止まりUターン: (90度旋回->バック->前進)×2で180度回転し、縦横の位置を中心へ補正する。
// rotate(right,2)の代わりに使う。前後の減速・加速は呼び出し側が行う
void RUN::uTurn(t_local_direction dir)
{
  rotate(dir, 1);
  moveFixed(MOT_BACK, uturn_back_len, uturn_speed);
  moveFixed(MOT_FORWARD, wall_return_len, uturn_speed);
  rotate(dir, 1);
  moveFixed(MOT_BACK, uturn_back_len, uturn_speed);
  moveFixed(MOT_FORWARD, wall_return_len, uturn_speed);
}

// 走行開始時に位置を合わせる。後ろの壁に当ててから前進する。
// uTurn()と同じuturn_back_len/wall_return_len/uturn_speedを使う(設計メモ §5)
void RUN::alignStartPosition(void)
{
  moveFixed(MOT_BACK, uturn_back_len, uturn_speed);
  delay(100);
  moveFixed(MOT_FORWARD, wall_return_len, uturn_speed);
}

// 走行開始時の加速。alignがtrueなら後ろ壁に当てて区画中心に合わせてから、lenの間にfinish_speedまで
// 加速する。後ろに壁がない開始(ゴールからの復路など)はalign=falseで呼ぶ(設計メモ §5)
void RUN::startAccelerate(int len, int finish_speed, bool align)
{
  if (align) alignStartPosition();
  accelerate(len, finish_speed);
}
