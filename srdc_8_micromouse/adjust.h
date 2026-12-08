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

#ifndef SRC_ADJUST_H_
#define SRC_ADJUST_H_

// 調整モードは1〜4、ADJUST_MODE_EXITで走行モードの選択へ戻る。「次」で1つ進め、ADJUST_MODE_EXITの次は1
#define ADJUST_MODE_EXIT 5

class ADJUST
{
public:
  void menu(void);
  void adcView(void);
  void straightCheck(int section_check);
  void rotationCheck(void);
  void mapView(void);  // Flashに保存した迷路をシリアルへ表示
  unsigned char modeExec(unsigned char _mode);
};

extern ADJUST g_adjust;

#endif /* SRC_ADJUST_H_ */
