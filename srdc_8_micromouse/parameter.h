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

#ifndef PARAMETER_H_
#define PARAMETER_H_

// 機体と迷路に合わせて変えるパラメータ。値を変えたら書き込み直す
// 「調整モードN」は走行モード5の調整メニューのN番(STEP8_GUIDE.md §5)

// ---- 機体 ----

// タイヤ径[mm]。調整モード3で3区画前進させ、手前で止まるなら小さく、行き過ぎるなら大きくする
#define TIRE_DIAMETER (51.66)
// トレッド幅[mm]。調整モード2で旋回させ、回り足りないなら大きく、回りすぎるなら小さくする
#define TREAD_WIDTH (100)

// モータ1回転あたりのパルス数
// 1.8°モータ、EIC4311(SLA7078互換)はM2=H・M1/M3=Lの2分割なので200×2
#define PULSE_PER_REV 400.0

// ---- 壁センサ ----
// 調整モード1でシリアルモニタに出る値(r_sen/l_sen/f_sen)を読んで決める

// 横センサの基準値。壁制御はこの値に近づくよう左右を補正する
// 機体を左右の壁の中央に置き、光が柱に当たらない位置で読む
#define REF_SEN_R 518
#define REF_SEN_L 594

// 横センサの壁を判定するしきい値。値がこれを超えたら壁あり
// 機体を反対側の壁に寄せ、見る側の壁から一番遠い位置で読む
#define TH_SEN_R 311
#define TH_SEN_L 340
// 前センサの壁を判定するしきい値。機体の中心を区画境界に合わせて置き、
// 次の区画の奥(174mm先)に壁を置いたときと外したときの値を読み、その中間にする
#define TH_SEN_F 374

// LED点灯からAD変換までの待ち時間[us]。受光の出力は点灯直後の減衰波形なので、
// 傾きの緩い所で読み、読むタイミングの揺れによる値のばらつきを抑える
#define SLED_SETTLE_US 32

// センサ値の平滑化の係数a。value = (value*a + 新しい値)/(a+1)
#define SEN_IIR_A 3

// ---- 迷路 ----

// 迷路の大きさ[区画]。2〜MAZESIZE_MAX(16)。変えたら走行モード4で迷路情報を消す
#define MAZESIZE_X 4
#define MAZESIZE_Y 4

// ゴール区画。(GOAL_X,GOAL_Y)と(GOAL_X2,GOAL_Y2)を対角とする長方形。1区画なら2座標を同じにする
// スタートが(0,0)、北向きがy+。16×16の大会迷路なら中央4区画の(7,7)-(8,8)
#define GOAL_X 3
#define GOAL_Y 3
#define GOAL_X2 3
#define GOAL_Y2 3

#define HALF_SECTION 90  // 半区画[mm]
#define SECTION 180      // 1区画[mm]

// ---- 走行 ----

// 壁制御の比例ゲイン。調整モード3で片側の壁に寄せて置いて走らせ、3区画で中央に寄ればよい
// 蛇行・振動するなら小さく、壁に寄ったまま戻らないなら大きくする
#define CON_WALL_KP 0.5

// 加速度と速度。走行モード1〜3で走らせ、スリップ・脱調・壁への衝突が出たら下げる
#define SEARCH_ACCEL 1.0  // 直進の加速度[m/s^2]
#define TURN_ACCEL 1.0    // 超信地旋回の加速度[m/s^2]
#define FAST_ACCEL 2.5    // 最短走行で複数区画をまとめて走る直進の加速度[m/s^2]
#define SEARCH_SPEED 400  // 探索の速度[mm/s]。曲がり角の前後は半区画で止まれる速度まで下げる
#define MAX_SPEED 1000    // 最短走行の直進の最高速度[mm/s]
#define MIN_SPEED 30      // 最低速度[mm/s]
#define STOP_WAIT_MS 300  // stop()で機体が止まるまで待つ時間[ms]

// 後ろの壁に当てるときのバック距離[mm]。確実に当てるため前進より長くする(設計メモ §5)
#define UTURN_BACK_LEN 60
// 壁に当てた後、区画中心へ戻る前進距離[mm]。行き止まりで回った後に、機体が区画中心より
// 手前(当てた壁の側)に止まるなら大きく、行き過ぎるなら小さくする
#define WALL_RETURN_LEN 40
// バックと前進の速度[mm/s]
#define UTURN_SPEED 100

// 旋回のタイムアウト[ms]。旋回が終わらないときに止める(設計メモ §6)
#define TURN_TIMEOUT_MS 3000

// ---- その他 ----

// ブザーの音程[Hz]
#define INC_FREQ 3000
#define DEC_FREQ 2000

// 電池電圧の下限[mV](LiPo 3セル)。下回ると低電圧のブザーを鳴らす
#define BATT_MIN 10000
// BATT_MINをこの時間[ms]続けて下回ったときだけ鳴らす。モータを回し始めたときなどに電圧が一瞬下がっても鳴らないようにする
#define BATT_LOW_ALARM_MS 200

#endif  // PARAMETER_H_
