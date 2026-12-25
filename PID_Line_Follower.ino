// Revised ESP32 line-follower sketch based on Shivam's original source.
// ESP32 Arduino core 3.x, L298N, RLS-08 eight digital outputs.
// Original GPIO order, PID constants and PWM configuration preserved.
#include <Arduino.h>
#include "LineFollowerPID.h"

// ================= MOTOR PINS =================
constexpr int ENA=5, IN1=18, IN2=19;
constexpr int ENB=23, IN3=21, IN4=22;

// ================= SENSOR PINS =================
// IMPORTANT: physical sensor order from left to right.
const int S[8]={13,35,14,25,27,26,33,32};
constexpr int BLACK_LEVEL=LOW; // original code: black=0; verify on the sensor.

// ================= PID AND PWM =================
constexpr float Kp=25, Ki=0, Kd=15;
constexpr int BASE_SPEED=170, MAX_SPEED=255;
constexpr int PWM_FREQ=5000, PWM_RES=8;
constexpr unsigned CONTROL_MS=10;

// Start disabled until sensor polarity, motor direction, and wiring checked.
constexpr bool ENABLE_MOTION=false;
LineFollowerPID controller(Kp,Ki,Kd,BASE_SPEED,MAX_SPEED);

bool pwmReady=false, running=false;
int sensors[8]={};
unsigned long lastControl=0, lastLog=0;

void stopBot() {
    if(pwmReady) { ledcWrite(ENA,0); ledcWrite(ENB,0); }
    digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
    digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
    running=false;
}
void moveForward(int left,int right) {
    if(!running || !pwmReady || !ENABLE_MOTION) return;
    digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
    digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
    bool a=ledcWrite(ENA,left);
    bool b=ledcWrite(ENB,right);
    if(!a || !b) { stopBot(); Serial.println("PWM write failed"); }
}
void readSensors() {
    for(int i=0;i<8;++i) sensors[i]=digitalRead(S[i]);
}
void logSensors(const LineFollowerPID::Result &result) {
    for(int i=0;i<8;++i) { Serial.print(sensors[i]); Serial.print(' '); }
    Serial.printf(" position=%.2f L=%d R=%d\n",result.position,
                  result.leftPWM,result.rightPWM);
}
void setup() {
    Serial.begin(115200);
    for(int i=0;i<8;++i) pinMode(S[i],INPUT);
    pinMode(IN1,OUTPUT);pinMode(IN2,OUTPUT);
    pinMode(IN3,OUTPUT);pinMode(IN4,OUTPUT);
    stopBot();
    bool a=ledcAttach(ENA,PWM_FREQ,PWM_RES);
    bool b=ledcAttach(ENB,PWM_FREQ,PWM_RES);
    pwmReady=a && b;
    // Ensure an attached channel is zero even if the other failed.
    if(a) ledcWrite(ENA,0);
    if(b) ledcWrite(ENB,0);
    if(!pwmReady) { Serial.println("PWM setup failed"); return; }
    Serial.println("G = start, S = stop. Check the sensor readings first.");
    if(!ENABLE_MOTION) Serial.println("DRY RUN: motors are disabled");
}
void loop() {
    while(Serial.available()) {
        char c=char(Serial.read());
        if(c=='S' || c=='s') { stopBot(); Serial.println("STOP"); }
        if((c=='G' || c=='g') && pwmReady) {
            controller.reset();
            running=true;
            lastControl=millis();
            Serial.println(ENABLE_MOTION?"START":"DRY RUN START");
        }
    }

    unsigned long now=millis();
    if(now-lastControl<CONTROL_MS) { delay(1); return; }
    lastControl=now;

    readSensors();
    if(!running) {
        if(now-lastLog>=100) {
            lastLog=now;
            for(int i=0;i<8;++i) { Serial.print(sensors[i]); Serial.print(' '); }
            Serial.println();
        }
        return;
    }

    auto out=controller.step(sensors,BLACK_LEVEL);
    // All black = stop marker; all white = line lost.
    // In either case the motors stop and a new G command is required.
    if(out.state!=LineFollowerPID::State::Tracking) {
        stopBot();
        Serial.println(out.state==LineFollowerPID::State::StopBox?
                       "STOP BOX DETECTED":"LINE LOST / STOPPED");
        return;
    }
    moveForward(out.leftPWM,out.rightPWM);
    if(now-lastLog>=100) { lastLog=now; logSensors(out); }
}
