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

ADJUST g_adjust;

// センサ値と電池電圧をシリアルモニタに表示
// いずれかのスイッチを押すと表示を終了して呼び出し元へ戻る
void ADJUST::adcView(void)
{
  motorDisable();

  while (switchGet() == 0) {
    Serial.printf("r_sen        is\t%d   \r\n", g_sensor.sen_r.value);
    Serial.printf("f_sen        is\t%d   \r\n", g_sensor.sen_f.value);
    Serial.printf("l_sen        is\t%d   \r\n", g_sensor.sen_l.value);
    Serial.printf("VDD          is\t%d mV\r\n", g_sensor.battery_value);
    Serial.printf("\n\r");
    delay(100);
    Serial.printf("\x1b[2J");
    Serial.printf("\x1b[0;0H");
  }
}

// 指定区間数を直進して走行を確認
void ADJUST::straightCheck(int section_check)
{
  motorEnable();
  delay(500);
  g_run.startAccelerate(HALF_SECTION, g_run.search_speed);
  if (section_check > 1) {
    g_run.straight(
      SECTION * (section_check - 1), g_run.search_speed, g_run.max_speed, g_run.search_speed);
  }
  g_run.decelerate(HALF_SECTION, g_run.search_speed);

  motorDisable();
}

// 回転動作を確認
void ADJUST::rotationCheck(void)
{
  motorEnable();
  delay(500);
  g_run.rotate(right, 1);
  delay(200);
  g_run.rotate(left, 1);
  delay(200);
  g_run.rotate(right, 2);
  delay(200);
  g_run.rotate(left, 2);
  delay(200);
  for (int i = 0; i < 8; i++) {
    g_run.rotate(right, 1);
  }
  motorDisable();
}

// 壁1枚の色。白=既知(壁あり/なし)、赤=未知、黄=それ以外
static const char * mapWallColor(char wall)
{
  if (wall == NOWALL || wall == WALL) return "\x1b[37m";
  if (wall == _UNKNOWN) return "\x1b[31m";
  return "\x1b[33m";
}

// 迷路の横の壁1列(各区画のdir側)を「+--+」の形で出力する
static void mapViewHorizontal(int y, t_global_direction dir)
{
  Serial.printf("+");
  for (int x = 0; x < g_map.maze_x; x++) {
    const char w = g_map.wallDataGet(x, y, dir);
    Serial.printf("%s%s\x1b[37m+", mapWallColor(w), (w == NOWALL) ? "  " : "--");
  }
  Serial.printf("\r\n");
}

// Flashに保存した迷路の壁情報を読み込み、シリアルモニタに表示する。上が北、左下がスタート。
// 色はmapWallColor()を参照。表示のためにg_mapの壁情報を保存した内容で上書きする
void ADJUST::mapView(void)
{
  mapCopy();
  Serial.printf("\x1b[2J\x1b[0;0H");
  Serial.printf("maze %dx%d  goal (%d,%d)", g_map.maze_x, g_map.maze_y, g_map.goal_mx, g_map.goal_my);
  if (g_map.goal_mx2 >= 0) Serial.printf("-(%d,%d)", g_map.goal_mx2, g_map.goal_my2);
  Serial.printf("\r\n");

  mapViewHorizontal(g_map.maze_y - 1, north);
  for (int y = g_map.maze_y - 1; y >= 0; y--) {
    const char w_west = g_map.wallDataGet(0, y, west);
    Serial.printf("%s%c", mapWallColor(w_west), (w_west == NOWALL) ? ' ' : '|');
    for (int x = 0; x < g_map.maze_x; x++) {
      const char w = g_map.wallDataGet(x, y, east);
      Serial.printf("%s  %c", mapWallColor(w), (w == NOWALL) ? ' ' : '|');
    }
    Serial.printf("\x1b[37m\r\n");
    mapViewHorizontal(y, south);
  }
  Serial.printf("\x1b[0m");
}

// 「決定」(SW2)がこの時間以上押され続けたら、調整メニューから走行モードの選択へ戻る
static const uint32_t MENU_EXIT_HOLD_MS = 1000;

// 「決定」が押されていれば離されるまで待ち、長押しならtrueを返す。長押しになった時点で
// 確認音を鳴らし、離してよいことを知らせる。押されていなければすぐfalseを返す
static bool menuExitHeld(void)
{
  if (digitalRead(SW2) != LOW) return false;
  const uint32_t t0 = millis();
  bool held = false;
  while (digitalRead(SW2) == LOW) {
    if (!held && millis() - t0 >= MENU_EXIT_HOLD_MS) {
      held = true;
      buzzerEnable(DEC_FREQ);
      delay(80);
      buzzerEnable(INC_FREQ);
      delay(80);
      buzzerEnable(DEC_FREQ);
      delay(80);
      buzzerDisable();
    }
    delay(20);
  }
  return held;
}

// 調整メニュー。番号をLEDの下位3ビットに表示してLED3を点滅させ、「次」で番号を選び、「決定」でmodeExec()を実行する。
// 「決定」の長押し、またはmodeExec()が1を返したら(ADJUST_MODE_EXITを選んだら)走行モードの選択へ戻る
void ADJUST::menu(void)
{
  unsigned char l_mode = 1;
  char LED3_data = 0;
  char sw;

  while (1) {
    ledSet(l_mode);
    while (1) {
      if (digitalRead(SW2) == LOW) {
        // 「決定」は離すまで待って長押しかを判定する。短押しなら通常の「決定」として扱う
        if (menuExitHeld()) return;
        sw = SW_CM;
        break;
      }
      sw = switchGet();
      if (sw != 0) break;
      delay(33);
      LED3_data ^= 1;
      // 下位3ビットに番号を出し、LED3を点滅させて走行モードの選択と区別する
      ledSet((l_mode & 0x7) + ((LED3_data << 3) & 0x08));
      batteryAlarmCheck();  // 低電圧ならLEDを消してブザーを鳴らす
    }
    LED3_data = 0;
    switch (sw) {
      case SW_RM:
        l_mode = g_misc.buttonInc(l_mode, ADJUST_MODE_EXIT, 1);
        break;
      case SW_CM: {
        g_misc.buttonOk();
        const unsigned char ret = modeExec(l_mode);
        if (ret == 1) {
          return;
        }
        break;
      }
      default:
        break;
    }
  }
}

// 選択された調整項目を実行
unsigned char ADJUST::modeExec(unsigned char l_mode)
{
  motorDisable();
  switch (l_mode) {
    case 1:
      // シリアルモニタでセンサ値と電池電圧を確認する。いずれかのスイッチで調整メニューへ戻る
      buzzerEnable(INC_FREQ);
      delay(30);
      buzzerDisable();
      delay(500);
      buzzerEnable(INC_FREQ);
      delay(30);
      buzzerDisable();
      adcView();
      break;
    case 2:
      rotationCheck();  // トレッド幅の調整用。旋回角度が足りなければ大きくする
      break;
    case 3:
      // タイヤ径とPゲインの調整用。目標の手前で止まったらタイヤ径を小さくする。
      // Pゲインは壁際に置いて走らせ、3区画で中央に寄るよう合わせる
      straightCheck(3);
      break;
    case 4:
      mapView();  // Flashに保存した迷路をシリアルモニタに表示
      g_misc.buttonOk();
      break;
    default:
      return 1;
      break;
  }

  return 0;
}
