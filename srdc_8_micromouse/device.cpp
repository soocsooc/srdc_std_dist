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

hw_timer_t * g_timer0 = NULL;
hw_timer_t * g_timer1 = NULL;

portMUX_TYPE g_timer_mux = portMUX_INITIALIZER_UNLOCKED;

// 1kHzの走行制御タイマ割り込み。controlInterrupt()で速度と壁制御を更新する
void IRAM_ATTR onTimer0(void)
{
  portENTER_CRITICAL_ISR(&g_timer_mux);
  controlInterrupt();
  portEXIT_CRITICAL_ISR(&g_timer_mux);
}

// 4kHzのセンサタイマ割り込み。sensorInterrupt()で電池電圧・前・右・左を1つずつ処理する。
// 4回で1巡するので、各センサは1msごとに読まれる(STEP7と同じ作り)
void IRAM_ATTR onTimer1(void)
{
  portENTER_CRITICAL_ISR(&g_timer_mux);
  sensorInterrupt();
  portEXIT_CRITICAL_ISR(&g_timer_mux);
}

void controlInterruptStart(void) { timerStart(g_timer0); }
void controlInterruptStop(void) { timerStop(g_timer0); }

static void stepperTimerStart(void);
static void stepperTimerStop(void);

// Flashの読み書きの前後に呼ぶ。Flashへ書き込む間はキャッシュが止まるため、
// センサとパルス生成のタイマも止める
void sensorInterruptStart(void)
{
  timerStart(g_timer1);
  stepperTimerStart();
}

void sensorInterruptStop(void)
{
  timerStop(g_timer1);
  stepperTimerStop();
}

// --- ステッピングモータのパルス生成 (EIC4311/SLA7078互換) ---------------------
// 左右のタイマ割り込みでCLOCKにパルスを出し、パルス数を数える
// 周期は次のパルスで反映されるため、速度の変更は最大1パルス分遅れる
#define STEP_TIMER_HZ 2000000
#define STEP_HZ_MIN 30  // 周期の上限(約33ms)。これより遅いと速度の変更が反映されるまで待たされる

static hw_timer_t * g_timer2 = NULL;  // 右モータ
static hw_timer_t * g_timer3 = NULL;  // 左モータ
static volatile bool g_motor_move = false;
static volatile unsigned short g_step_hz_r = STEP_HZ_MIN;
static volatile unsigned short g_step_hz_l = STEP_HZ_MIN;
static volatile int g_step_r = 0, g_step_l = 0;          // 前進方向を正とする符号付きパルス数
static volatile int g_step_sign_r = 1, g_step_sign_l = 1;  // 現在の回転方向(+1:前進、-1:後退)

static inline void IRAM_ATTR clockPulse(uint8_t pin)
{
  digitalWrite(pin, HIGH);
  for (int i = 0; i < 100; i++) {
    asm("nop \n");
  }
  digitalWrite(pin, LOW);
}

void IRAM_ATTR isrR(void)
{
  portENTER_CRITICAL_ISR(&g_timer_mux);
  if (g_motor_move) {
    timerAlarm(g_timer2, STEP_TIMER_HZ / g_step_hz_r, true, 0);
    clockPulse(CLOCK_R);
    g_step_r += g_step_sign_r;
  }
  portEXIT_CRITICAL_ISR(&g_timer_mux);
}

void IRAM_ATTR isrL(void)
{
  portENTER_CRITICAL_ISR(&g_timer_mux);
  if (g_motor_move) {
    timerAlarm(g_timer3, STEP_TIMER_HZ / g_step_hz_l, true, 0);
    clockPulse(CLOCK_L);
    g_step_l += g_step_sign_l;
  }
  portEXIT_CRITICAL_ISR(&g_timer_mux);
}

static void stepperTimerStart(void)
{
  timerStart(g_timer2);
  timerStart(g_timer3);
}

static void stepperTimerStop(void)
{
  timerStop(g_timer2);
  timerStop(g_timer3);
}

static unsigned short stepHzClamp(double hz)
{
  hz = fabs(hz);
  if (hz < STEP_HZ_MIN) return STEP_HZ_MIN;
  if (hz > 65535.0) return 65535;
  return (unsigned short)hz;
}

void stepperDirSet(bool forward_l, bool forward_r)
{
  portENTER_CRITICAL(&g_timer_mux);
  digitalWrite(CW_L, forward_l ? CW_L_FORWARD : !CW_L_FORWARD);
  digitalWrite(CW_R, forward_r ? CW_R_FORWARD : !CW_R_FORWARD);
  g_step_sign_l = forward_l ? 1 : -1;
  g_step_sign_r = forward_r ? 1 : -1;
  portEXIT_CRITICAL(&g_timer_mux);
}

// 左右のパルス周波数[Hz]を設定し、パルス出力を始める
void stepperHzSet(double hz_l, double hz_r)
{
  g_step_hz_l = stepHzClamp(hz_l);
  g_step_hz_r = stepHzClamp(hz_r);
  g_motor_move = true;
}

void stepperStop(void) { g_motor_move = false; }

void stepperCounterClear(void)
{
  portENTER_CRITICAL(&g_timer_mux);
  g_step_l = 0;
  g_step_r = 0;
  portEXIT_CRITICAL(&g_timer_mux);
}

void stepperCounterGet(int * l, int * r)
{
  portENTER_CRITICAL(&g_timer_mux);
  *l = g_step_l;
  *r = g_step_r;
  portEXIT_CRITICAL(&g_timer_mux);
}


// GPIO、タイマ、シリアル通信を初期化
void deviceInit(void)
{
  pinMode(LED0, OUTPUT);
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  pinMode(LED3, OUTPUT);
  ledSet(0);

  pinMode(SW1, INPUT_PULLUP);
  pinMode(SW2, INPUT_PULLUP);

  ledcAttach(BUZZER, 440, 10);
  ledcWrite(BUZZER, 1024);

  pinMode(SLED_F, OUTPUT);
  pinMode(SLED_R, OUTPUT);
  pinMode(SLED_L, OUTPUT);
  digitalWrite(SLED_F, LOW);
  digitalWrite(SLED_R, LOW);
  digitalWrite(SLED_L, LOW);

  pinMode(MOTOR_EN, OUTPUT);
  digitalWrite(MOTOR_EN, LOW);  // モータドライバをSLEEPにする
  pinMode(CW_R, OUTPUT);
  pinMode(CW_L, OUTPUT);
  pinMode(CLOCK_R, OUTPUT);
  pinMode(CLOCK_L, OUTPUT);
  digitalWrite(CLOCK_R, LOW);
  digitalWrite(CLOCK_L, LOW);
  stepperDirSet(true, true);

  g_timer0 = timerBegin(1000000);  // 1MHz(1us)
  timerAttachInterrupt(g_timer0, &onTimer0);
  timerAlarm(g_timer0, 1000, true, 0);  // 1000us(1kHz)
  timerStart(g_timer0);

  g_timer1 = timerBegin(1000000);
  timerAttachInterrupt(g_timer1, &onTimer1);
  timerAlarm(g_timer1, 250, true, 0);  // 250us(4kHz)
  timerStart(g_timer1);

  g_timer2 = timerBegin(STEP_TIMER_HZ);
  timerAttachInterrupt(g_timer2, &isrR);
  timerAlarm(g_timer2, STEP_TIMER_HZ / STEP_HZ_MIN, true, 0);
  timerStart(g_timer2);

  g_timer3 = timerBegin(STEP_TIMER_HZ);
  timerAttachInterrupt(g_timer3, &isrL);
  timerAlarm(g_timer3, STEP_TIMER_HZ / STEP_HZ_MIN, true, 0);
  timerStart(g_timer3);

  Serial.begin(115200);
}

// dataの下位4ビットをLED0〜3に表示する(ビットが1なら点灯)
void ledSet(unsigned char data)
{
  digitalWrite(LED0, (data & 0x01) ? LED_ON : LED_OFF);
  digitalWrite(LED1, (data & 0x02) ? LED_ON : LED_OFF);
  digitalWrite(LED2, (data & 0x04) ? LED_ON : LED_OFF);
  digitalWrite(LED3, (data & 0x08) ? LED_ON : LED_OFF);
}

// 判定した壁をLEDに表示する(左:0b1000, 前:0b0110, 右:0b0001の論理和)
void ledWallShow(bool wall_l, bool wall_f, bool wall_r)
{
  ledSet((wall_l ? 0b1000 : 0) | (wall_f ? 0b0110 : 0) | (wall_r ? 0b0001 : 0));
}

// ブザーを指定周波数で鳴らす
void buzzerEnable(short f) { ledcWriteTone(BUZZER, f); }

void buzzerDisable(void)
{
  ledcWrite(BUZZER, 1024);  // デューティ100%にして音を止める
}

// パルス出力はスリープ中も止まらないため、有効・無効のどちらでも止めておく。止めないと、
// 走行の途中で抜けたモードのパルスが残り、次に有効にした瞬間にモータが回り出す
void motorEnable(void)
{
  stepperStop();
  digitalWrite(MOTOR_EN, HIGH);  // モータドライバを有効にする
}

void motorDisable(void)
{
  stepperStop();
  digitalWrite(MOTOR_EN, LOW);  // モータドライバをSLEEPにする
}

// どちらかのスイッチが押されていればtrue。離されるのを待たないので、走行中の停止の判定に使う。
// 止めた後にswitchGet()を呼んで離されるのを待つ
bool switchPressed(void) { return (digitalRead(SW1) == LOW) || (digitalRead(SW2) == LOW); }

// 押されたスイッチを取得し、離されるまで待つ。SW1=SW_RM(次)、SW2=SW_CM(決定)
unsigned char switchGet(void)
{
  unsigned char ret = 0;
  if (digitalRead(SW1) == LOW) {
    do {
      delay(20);
    } while (digitalRead(SW1) == LOW);
    ret |= SW_RM;
  }
  if (digitalRead(SW2) == LOW) {
    do {
      delay(20);
    } while (digitalRead(SW2) == LOW);
    ret |= SW_CM;
  }
  return ret;
}

// SLEDを点灯し、SLED_SETTLE_US待ってからanalogRead()する
static unsigned short sledRead(uint8_t sled_pin, uint8_t adc_pin)
{
  digitalWrite(sled_pin, HIGH);
  delayMicroseconds(SLED_SETTLE_US);
  unsigned short tmp = analogRead(adc_pin);
  digitalWrite(sled_pin, LOW);
  return tmp;
}

unsigned short sensorGetR(void) { return sledRead(SLED_R, AD_R); }
unsigned short sensorGetL(void) { return sledRead(SLED_L, AD_L); }
unsigned short sensorGetF(void) { return sledRead(SLED_F, AD_F); }

// 電池電圧[mV]を返す。51kと10kの分圧を戻して計算する
short batteryVoltGet(void) { return (double)analogReadMilliVolts(AD_BATT) / 10.0 * (10.0 + 51.0); }

void batteryAlarmCheck(void)
{
  if (g_sensor.battery_low) {
    buzzerEnable(400);
    ledSet(0);
  }
}
