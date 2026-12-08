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

// 迷路情報のファイル。先頭2バイトが迷路の大きさ(x, y)、続く16×16バイトが壁情報(設計メモ §8)
#define MAP_FILE "/map.txt"

// Flashを読み書きする間は、制御・センサ・パルス生成の割り込みを止める(設計メモ §1)
static void interruptStop(void)
{
  controlInterruptStop();
  sensorInterruptStop();
}

static void interruptStart(void)
{
  controlInterruptStart();
  sensorInterruptStart();
}

// SPIFFSをマウントする。初めて使うときはフォーマットする
void flashBegin(void)
{
  interruptStop();
  delay(100);

  Serial.println("begin SPIFFS");
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS Mount Failed");
    delay(100);
  }
  Serial.println("end SPIFFS");

  interruptStart();
}

// 迷路の壁情報をSPIFFSへ保存する
void mapWrite(void)
{
  interruptStop();

  Serial.printf("\n\r map_data write %s\r\n", MAP_FILE);

  File file = SPIFFS.open(MAP_FILE, FILE_WRITE);
  if (!file) {
    Serial.println("- failed to open file for writing");
    interruptStart();  // 途中で戻るときも割り込みを再開する(設計メモ §8)
    return;
  }
  file.write((uint8_t)g_map.maze_x);
  file.write((uint8_t)g_map.maze_y);
  // 壁情報は16x16=256バイトのまま、実際の迷路範囲(maze_x/maze_y)外は0を書く(設計メモ §8)
  for (int i = 0; i < MAZESIZE_MAX; i++) {
    for (int j = 0; j < MAZESIZE_MAX; j++) {
      unsigned char data_temp = 0;
      if ((i < g_map.maze_x) && (j < g_map.maze_y)) {
        data_temp = g_map.wallDataGet(i, j, north) + (g_map.wallDataGet(i, j, east) << 2) +
                    (g_map.wallDataGet(i, j, south) << 4) + (g_map.wallDataGet(i, j, west) << 6);
      }
      if (!file.write(data_temp)) {
        Serial.println("- write failed");
      }
    }
  }

  file.close();
  interruptStart();
}

// 壁情報を未知の状態へ戻して保存する(走行モード4、設計メモ §8)
void mapErase(void)
{
  g_map.mapClear();
  mapWrite();
}

// SPIFFSから迷路の壁情報を読み込む。保存したときと迷路の大きさが違えば読み込まない(設計メモ §8)
void mapCopy(void)
{
  interruptStop();

  File file = SPIFFS.open(MAP_FILE, FILE_READ);
  if (!file || file.isDirectory()) {
    Serial.println("- failed to open file for reading");
    interruptStart();  // 途中で戻るときも割り込みを再開する(設計メモ §8)
    return;
  }
  if (file.size() != 2 + MAZESIZE_MAX * MAZESIZE_MAX) {
    Serial.println("- map file size mismatch (ignored)");
    file.close();
    interruptStart();
    return;
  }
  const int saved_x = file.read();
  const int saved_y = file.read();
  if ((saved_x != g_map.maze_x) || (saved_y != g_map.maze_y)) {
    Serial.printf(
      "- map size %dx%d differs from %dx%d (ignored)\r\n", saved_x, saved_y, g_map.maze_x,
      g_map.maze_y);
    file.close();
    interruptStart();
    return;
  }
  for (int i = 0; i < MAZESIZE_MAX; i++) {
    for (int j = 0; j < MAZESIZE_MAX; j++) {
      const unsigned char read_data = file.read();
      if ((i >= g_map.maze_x) || (j >= g_map.maze_y)) continue;  // 範囲外へ書かない
      g_map.wallDataSet(i, j, north, read_data & 0x03);
      g_map.wallDataSet(i, j, east, (read_data >> 2) & 0x03);
      g_map.wallDataSet(i, j, south, (read_data >> 4) & 0x03);
      g_map.wallDataSet(i, j, west, (read_data >> 6) & 0x03);
    }
  }
  file.close();
  interruptStart();
}
