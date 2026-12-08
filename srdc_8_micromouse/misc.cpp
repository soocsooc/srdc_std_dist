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

MISC g_misc;

// ボタン入力値を増加させ、上限を越えたら先頭へ戻す
short MISC::buttonInc(short data, short limit, short limit_data)
{
  data++;
  if (data > limit) {
    data = limit_data;
  }
  buzzerEnable(INC_FREQ);
  delay(30);
  buzzerDisable();
  return data;
}

// 決定ボタンの確認音を鳴らす
void MISC::buttonOk(void)
{
  buzzerEnable(DEC_FREQ);
  delay(80);
  buzzerEnable(INC_FREQ);
  delay(80);
  buzzerDisable();
}

// ゴール到達をLEDで通知し、探索した地図を保存
void MISC::goalAppeal(void)
{
  unsigned char led_data;

  int wtime = 100;

  motorDisable();
  mapWrite();

  for (int j = 0; j < 6; j++) {
    led_data = 1;
    for (int i = 0; i < 4; i++) {
      ledSet(led_data);
      led_data <<= 1;
      delay(wtime);
    }
    led_data = 8;
    for (int i = 0; i < 4; i++) {
      ledSet(led_data);
      led_data >>= 1;
      delay(wtime);
    }
    wtime -= 5;
  }

  delay(100);
  motorEnable();
}

// 往路のあとゴールで180度回ってゴールアピールをし、足立法でスタートへ戻って迷路情報を保存する。
// 往路でゴールへ行けなかったときは何もしない(設計メモ §6・§7)
static void returnToStart(void)
{
  if (g_map.unreachable) return;  // 到達不能になりスイッチで脱出したら中断(設計メモ §6)
  g_map.goalArriveSet();          // 復路でゴール区画の歩数をそろえる(設計メモ §7)
  g_run.rotate(right, 2);
  g_map.nextDir(right);
  g_map.nextDir(right);
  g_misc.goalAppeal();
  g_search.adachi(0, 0, 0, 0);  // スタートに戻る
  if (g_map.unreachable) return;
  g_run.rotate(right, 2);
  g_map.nextDir(right);
  g_map.nextDir(right);
  mapWrite();
}

// 選択された走行・調整モードを実行
void MISC::modeExec(int mode)
{
  // 実行するモードを選択状態として記録する(全モード共通、設計メモ §10参照)
  mode_select = mode;
  g_map.unreachable = false;
  motorEnable();
  delay(500);

  switch (mode) {
    case 1:  // 迷路情報を取得する左手法
      g_map.positionInit();
      g_search.lefthandGetWall(g_map.goal_mx, g_map.goal_my, g_map.goal_mx2, g_map.goal_my2);
      mapWrite();
      break;
    case 2:  // 足立法で探索し、スタートへ戻る
      g_map.positionInit();
      g_search.adachi(g_map.goal_mx, g_map.goal_my, g_map.goal_mx2, g_map.goal_my2);  // ゴールへ向かう
      returnToStart();
      break;
    case 3:  // 最短走行。復路はモード2と同じ足立法で探索しながら戻る(設計メモ §9)
      mapCopy();
      g_map.positionInit();
      g_fast.run(g_map.goal_mx, g_map.goal_my, g_map.goal_mx2, g_map.goal_my2);
      returnToStart();
      break;
    case MODE_ERASE_MAP:  // Flash上のマップ情報を消去
      mapErase();
      g_misc.buttonOk();  // 完了を音で通知
      break;
    case MODE_ADJUST:
      motorDisable();
      g_adjust.menu();  // 調整メニューに行く
      break;
    default:
      break;
  }

  ledSet(mode);  // 走行中のLED表示を、実行したモード番号の表示へ戻す(設計メモ §10)
  motorDisable();
}
