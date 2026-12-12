#include <Arduino.h>
#include "driver/twai.h"
// Isolated bench protocol, not production CAN. Motor output disabled by default.
constexpr bool MOTOR_TEST_ENABLED=false;
constexpr int SA=25, DA=26, SB=32, DB=33;
constexpr uint32_t CMD=0x123, STOP=0x124, STATUS=0x125;
struct Motor{int step,dir; int rate=0; uint32_t last=0;};
Motor a{SA,DA}, b{SB,DB};
int pitch=0,roll=0;
bool ready=false,fault=false,timeout=true;
uint32_t lastCmd=0,lastStatus=0,lastDebug=0;
void setRate(Motor &m,int v){
 if(m.rate==v)return;
 digitalWrite(m.step,LOW);
 if(v)digitalWrite(m.dir,v>0);
 m.rate=v; m.last=micros();
}
void stop(){pitch=roll=0;setRate(a,0);setRate(b,0);timeout=true;}
void tick(Motor &m){
 if(!MOTOR_TEST_ENABLED||!m.rate)return;
 uint32_t now=micros();
 if(now-m.last>=1000000UL/abs(m.rate)){
  m.last=now;digitalWrite(m.step,HIGH);delayMicroseconds(20);digitalWrite(m.step,LOW);
 }
}
int signedByte(uint8_t v){return v<128?v:int(v)-256;}
void setup(){
 Serial.begin(115200);
 for(int p:{SA,DA,SB,DB}){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
 twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_21,GPIO_NUM_22,TWAI_MODE_NORMAL);
 twai_timing_config_t t=TWAI_TIMING_CONFIG_500KBITS();
 twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();
 ready=twai_driver_install(&g,&t,&f)==ESP_OK;
 if(ready)ready=twai_start()==ESP_OK;
 Serial.println(ready?"CAN ready at 500 kbps":"CAN initialization failed");
}
void loop(){
 if(!ready){delay(100);return;}
 twai_status_info_t s={};
 if(twai_get_status_info(&s)!=ESP_OK||s.state!=TWAI_STATE_RUNNING){fault=true;stop();}
 if(millis()-lastDebug>=500){
  lastDebug=millis();
  if(!MOTOR_TEST_ENABLED||fault)Serial.printf("State=%d TEC=%lu REC=%lu errors=%lu failed=%lu A=%d B=%d\n",int(s.state),(unsigned long)s.tx_error_counter,(unsigned long)s.rx_error_counter,(unsigned long)s.bus_error_count,(unsigned long)s.tx_failed_count,a.rate,b.rate);
 }
 if(fault){delay(10);return;}
 twai_message_t m={};
 for(int i=0;i<4&&twai_receive(&m,0)==ESP_OK;i++){
  if(m.extd||m.rtr)continue;
  if(m.identifier==STOP){stop();twai_clear_receive_queue();break;}
  if(m.identifier!=CMD)continue;
  if(m.data_length_code!=2){stop();continue;}
  int p=signedByte(m.data[0]),r=signedByte(m.data[1]);
  if(abs(p)>100||abs(r)>100){stop();continue;}
  pitch=p;roll=r;setRate(a,p+r);setRate(b,p-r);lastCmd=millis();timeout=false;
 }
 if(millis()-lastCmd>=500)stop();
 tick(a);tick(b);
 if(millis()-lastStatus>=250){
  lastStatus=millis();twai_message_t tx={};tx.identifier=STATUS;tx.data_length_code=7;tx.ss=1;
  tx.data[0]=pitch;tx.data[1]=roll;
  uint16_t av=a.rate,bv=b.rate;
  tx.data[2]=av;tx.data[3]=av>>8;tx.data[4]=bv;tx.data[5]=bv>>8;
  tx.data[6]=(timeout?1:0)|(fault?2:0)|(!MOTOR_TEST_ENABLED?4:0);
  twai_transmit(&tx,0);
 }
}
