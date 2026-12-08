#ifndef PINS_CONFIG_H_
#define PINS_CONFIG_H_

// 受光素子(ADC1)
#define AD_F 39
#define AD_R 34
#define AD_L 36
#define AD_BATT 35

// センサ用LEDピン(HIGHで点灯)。前は1個
#define SLED_F 14
#define SLED_R 4
#define SLED_L 27

// EIC4311(SLA7078互換)の駆動ピン
#define CLOCK_R 19
#define CLOCK_L 18
#define CW_R 22
#define CW_L 21
// 前進時のCW/CCWピンの出力。モータの向きが逆なら、ここを反転する
#define CW_R_FORWARD HIGH
#define CW_L_FORWARD LOW

// タイヤ径・トレッド幅[mm]。STEP5・STEP6で合わせた値と同じにする
#define TIRE_DIAMETER (51.66)
#define TREAD_WIDTH (101.00)
#define MIN_SPEED 30

// モータ1回転あたりのパルス数(1.8°モータ、EIC4311はM2=H・M1/M3=Lの2分割で200×2)
#define PULSE_PER_REV 400.0
#define PULSE (TIRE_DIAMETER * PI / PULSE_PER_REV)

//環境に合わせて変更する。SW1(次)を押すとシリアルモニタにセンサ値が出るので、それを読んで決める
//ここから
// 横センサの基準値。機体を左右の壁の中央に置いて読む。区画中心では光が柱に当たって値が低く出るので、
// 前後にずらして光が壁に当たる位置で読む
#define REF_SEN_R 757
#define REF_SEN_L 592

// 壁ありなしのしきい値。値がこれを超えたら壁あり
// 横は、機体を反対側の壁に寄せて(見る側の壁から一番遠い位置で)読む。壁を外したときの値より十分大きいこと
#define TH_SEN_R 385
#define TH_SEN_L 350
// 前は、機体の中心を区画境界に合わせて置き、次の区画の奥に壁を置いたときと外したときの値の中間にする
#define TH_SEN_F 447

// 壁制御の比例ゲイン。SW2(決定)で走らせ、片側の壁に寄せて置いたとき3〜4区画で中央に寄ればよい。
// 蛇行・振動するなら小さく、壁に寄ったまま戻らないなら大きくする
#define CON_WALL_KP (0.5)
//ここまで

#endif
