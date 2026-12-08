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

SENSOR g_sensor;

// 基準値としきい値はparameter.hの値を使う
SENSOR::SENSOR()
{
  sen_r.ref = REF_SEN_R;
  sen_l.ref = REF_SEN_L;
  sen_r.th_wall = TH_SEN_R;
  sen_l.th_wall = TH_SEN_L;
  sen_f.th_wall = TH_SEN_F;
  battery_low = false;
}

// センサのタイマ割り込み(onTimer1、4kHz)から呼ばれ、SENSOR::interrupt()で電池電圧・前・右・左を
// 1つずつ処理する
void sensorInterrupt(void) { g_sensor.interrupt(); }

// --- センサ値の平滑化 ------------------------------------------------------
// LEDの1回の点灯で1回だけ読む(捨て読みを入れると信号が小さくなるため入れない)。senMedian3()で
// 突発的な値を除き、senFilter()(IIR、時定数約3ms)で平滑化する。ch: 0=前 1=右 2=左

static short g_raw_hist[3][3];
static unsigned char g_raw_pos[3];
static bool g_raw_full[3];

static short senMedian3(unsigned char ch, unsigned short raw)
{
  g_raw_hist[ch][g_raw_pos[ch]] = (short)raw;
  if (++g_raw_pos[ch] >= 3) {
    g_raw_pos[ch] = 0;
    g_raw_full[ch] = true;
  }
  if (!g_raw_full[ch]) return (short)raw;  // 3個揃うまでは生値

  short a = g_raw_hist[ch][0], b = g_raw_hist[ch][1], c = g_raw_hist[ch][2];
  short t;
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;
}

static inline short senFilter(unsigned char ch, short prev, short in)
{
  // 起動直後は読み取り値をそのまま使う
  static bool started[3] = {false, false, false};
  if (!started[ch]) {
    started[ch] = true;
    return in;
  }
  return (short)(((int)prev * SEN_IIR_A + (int)in) / (SEN_IIR_A + 1));
}

// 読み取り値をメディアン、IIRの順に通す
static inline short senProcess(unsigned char ch, short prev, unsigned short raw)
{
  return senFilter(ch, prev, senMedian3(ch, raw));
}

// 横センサの壁判定と壁制御用の誤差を更新する。壁ありのときだけP制御に使う
static void sideUpdate(volatile t_sensor & s)
{
  if (s.value > s.th_wall) {
    s.is_wall = true;
    s.error = s.value - s.ref;  // 誤差 = センサ値 - 基準値
    s.is_control = true;
  } else {
    s.is_wall = false;
    s.error = 0;
    s.is_control = false;
  }
}

// 呼ばれるたびに電池電圧・前・右・左を1つずつ処理し、壁判定と壁制御用誤差を更新する
void SENSOR::interrupt(void)
{
  static char cnt = 0;
  static unsigned short batt_low_cnt = 0;  // 電池低下の連続カウント[ms]

  // 4回の呼び出しで電池電圧処理+前・右・左のセンサを1巡させる
  switch (cnt) {
    case 0:
      battery_value = batteryVoltGet();
      // 電圧が一瞬下がっただけでは鳴らさないよう、BATT_LOW_ALARM_MS[ms]続けて下回ったときだけ知らせる。
      // ブザーは割り込みの外のbatteryAlarmCheck()で鳴らす
      if (battery_value < BATT_MIN) {
        if (batt_low_cnt < BATT_LOW_ALARM_MS) batt_low_cnt++;
      } else {
        batt_low_cnt = 0;
      }
      if (batt_low_cnt >= BATT_LOW_ALARM_MS) battery_low = true;
      break;
    case 1:
      sen_f.value = senProcess(0, sen_f.value, sensorGetF());
      sen_f.is_wall = (sen_f.value > sen_f.th_wall);
      break;
    case 2:
      sen_r.value = senProcess(1, sen_r.value, sensorGetR());
      sideUpdate(sen_r);
      break;
    case 3:
      sen_l.value = senProcess(2, sen_l.value, sensorGetL());
      sideUpdate(sen_l);
      break;
    default:
      break;
  }
  cnt++;
  if (cnt >= 4) cnt = 0;
}
