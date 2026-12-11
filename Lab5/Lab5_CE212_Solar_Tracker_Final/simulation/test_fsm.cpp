#include <cassert>
#include <cstdlib>
#include "../Lab5_SolarTracker/Lab5_SolarTracker.ino"
void tick(unsigned n){for(unsigned i=0;i<n;i+=20){simMs+=20;loop();}}
void setADC(int a,int b,int c,int d){adc[0]=a;adc[1]=b;adc[2]=c;adc[3]=d;printf("HOST_INPUT,ADC=%d,%d,%d,%d\n",a,b,c,d);}
void cmd(const char*s){Serial.q+=s;Serial.q+='\n';tick(20);}
void press(){puts("HOST_INPUT,BUTTON_PRESS");button=false;tick(100);button=true;tick(100);}
void autoMode(){tick(2200);press();assert(mode==Mode::AUTO);}
void saturate(){setADC(4095,4095,4095,4095);float angle=pan.angle;tick(2200);assert(mode==Mode::FAILSAFE);assert(pan.angle==angle);}
int main(int argc,char**argv){int t=argc>1?atoi(argv[1]):1;printf("HOST_SIMULATION,T%d,NO_PHYSICAL_BOARD\n",t);setup();
 switch(t){
 case 1:autoMode();setADC(2600,1000,2600,1000);tick(1000);assert(pan.angle<90);break;
 case 2:autoMode();press();assert(mode==Mode::MANUAL);cmd("LEFT");tick(1000);assert(manualPan==85&&pan.angle<90);cmd("RIGHT");tick(1000);cmd("UP");tick(1000);assert(manualTilt==95&&tilt.angle>90);cmd("DOWN");tick(1000);assert(manualTilt==90);break;
 case 3:autoMode();saturate();press();assert(mode==Mode::FAILSAFE);break;
 case 4:autoMode();saturate();setADC(1200,1200,1200,1200);cmd("CLEAR");assert(mode==Mode::FAILSAFE);tick(2200);cmd("CLEAR");assert(mode==Mode::IDLE);press();assert(mode==Mode::AUTO);break;
 case 5:autoMode();setADC(30,30,30,30);tick(3800);assert(mode==Mode::HOMING||mode==Mode::IDLE);tick(2000);assert(mode==Mode::IDLE&&nightIdle);setADC(1200,1200,1200,1200);tick(2400);assert(mode==Mode::AUTO);break;
 case 6:tick(2200);try{cmd("HANG");assert(false);}catch(Timeout&){printf("HOST_WDT_STUB,elapsed_ms=%u,timeout_simulated\n",simMs-fedAt);assert(!armed&&mode==Mode::IDLE);puts("HOST_NOTE,physical reset and reboot NOT tested");}break;
 case 7:autoMode();cmd("STOP");assert(mode==Mode::FAILSAFE);cmd("AUTO");assert(mode==Mode::FAILSAFE);break;
 default:return 2;}
 printf("HOST_ASSERT,T%d,PASS (logic only)\n",t);
}
