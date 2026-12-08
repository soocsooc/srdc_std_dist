#ifndef PINS_CONFIG_H_
#define PINS_CONFIG_H_

// EIC4311(SLA7078互換)の駆動ピン
#define CLOCK_R 19
#define CLOCK_L 18
#define CW_R 22
#define CW_L 21
// 前進時のCW/CCWピンの出力。モータの向きが逆なら、ここを反転する
#define CW_R_FORWARD HIGH
#define CW_L_FORWARD LOW

// タイヤ径[mm]。STEP5で合わせた値と同じにする
#define TIRE_DIAMETER (51.66)
// トレッド幅[mm]。STEP6で回った角度を見る。
// 新しい幅 = 今の幅 × 目標の角度 / 実際の角度。回り足りないなら大きく、回りすぎるなら小さくする
#define TREAD_WIDTH (101.00)
#define MIN_SPEED 30

// モータ1回転あたりのパルス数(1.8°モータ、EIC4311はM2=H・M1/M3=Lの2分割で200×2)
#define PULSE_PER_REV 400.0
#define PULSE (TIRE_DIAMETER * PI / PULSE_PER_REV)

#endif
