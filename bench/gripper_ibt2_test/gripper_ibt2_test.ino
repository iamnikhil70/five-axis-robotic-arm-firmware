#include <Arduino.h>
// Arduino ESP32 core 3.x. Confirm exact module logic levels and motor supply.
// Keep motor detached from gripper. Hardware enable pull-downs and cutoff required.
constexpr int RPWM=16, LPWM=17, EN=23;
constexpr bool MOTOR_TEST_ENABLED=false;
constexpr int DUTY=100;
bool ready=false;
void stop(){digitalWrite(EN,LOW);ledcWrite(RPWM,0);ledcWrite(LPWM,0);}
void setup(){
 Serial.begin(115200);pinMode(EN,OUTPUT);digitalWrite(EN,LOW);
 bool r=ledcAttach(RPWM,10000,8),l=ledcAttach(LPWM,10000,8);
 ready=r&&l;stop();
 Serial.println(ready?"f=forward r=reverse 0=stop":"PWM init failed");
}
bool abortMove(){while(Serial.available())if(Serial.read()=='0')return true;return false;}
void run(bool forward){
 stop();delay(500);
 if(abortMove())return;
 int pin=forward?RPWM:LPWM;
 digitalWrite(EN,HIGH);
 for(int d=0;d<=DUTY;d+=5){if(abortMove()){stop();return;}ledcWrite(pin,d);delay(20);}
 uint32_t t=millis();
 while(millis()-t<500){if(abortMove()){stop();return;}delay(5);}
 for(int d=DUTY;d>=0;d-=5){if(abortMove()){stop();return;}ledcWrite(pin,d);delay(20);}
 stop();while(Serial.available())Serial.read();
}
void loop(){
 if(!ready||!MOTOR_TEST_ENABLED){delay(10);return;}
 if(Serial.available()){char c=Serial.read();if(c=='f'||c=='r')run(c=='f');else if(c=='0')stop();}
 delay(1);
}
