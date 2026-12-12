#include <Arduino.h>
#include <math.h>
// Bench only. Unloaded motors; verify travel before coupling.
// Manual finite moves; no automatic restart, no encoder or limit protection.
constexpr int SA=25, DA=26, SB=32, DB=33;
constexpr int N=50;
constexpr bool RAMP=false; // constant 50 Hz baseline; ramp optional
constexpr float START=25, RUN=100;
void setup(){
 Serial.begin(115200);
 for(int p: {SA,DA,SB,DB}) {pinMode(p,OUTPUT); digitalWrite(p,LOW);}
 Serial.println("1=A 2=B 3=both same 4=opposite f=A forward r=A reverse 0=stop");
}
void move(bool a,bool b,bool da,bool db){
 digitalWrite(DA,da); digitalWrite(DB,db); delayMicroseconds(100);
 for(int i=0;i<N;i++){
  while(Serial.available()) if(Serial.read()=='0'){while(Serial.available())Serial.read();return;}
  float speed=50;
  if(RAMP){float x=min(i,N-1-i)/20.0f; x=min(x,1.0f); speed=START+(RUN-START)*0.5f*(1-cosf(PI*x));}
  unsigned half=500000.0f/speed;
  if(a)digitalWrite(SA,HIGH); if(b)digitalWrite(SB,HIGH);
  delayMicroseconds(half);
  digitalWrite(SA,LOW); digitalWrite(SB,LOW); delayMicroseconds(half);
 }
 while(Serial.available())Serial.read();
 Serial.println("Move complete (commanded pulses only)");
}
void loop(){
 if(!Serial.available()){delay(1);return;}
 char c=Serial.read();
 switch(c){
 case '1':case 'f':move(true,false,true,true);break;
 case 'r':move(true,false,false,true);break;
 case '2':move(false,true,true,true);break;
 case '3':move(true,true,true,true);break;
 case '4':move(true,true,true,false);break;
 }
}
