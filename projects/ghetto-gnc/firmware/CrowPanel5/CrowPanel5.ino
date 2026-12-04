#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Wire.h>
#include <esp_lcd_panel_rgb.h>
#include <esp_lcd_panel_ops.h>
#include "FlightModel.h"
#include "CabinSensors.h"
#include "PanelAlerts.h"
#include "AirInstruments.h"
#include "LaserAgl.h"
#include "PodRadio.h"
#include <Preferences.h>

constexpr int W=800, H=480, CX=400, CY=210;
constexpr uint16_t white=0xf7be, ice=0x771e, slate=0x19a6, dark=0x08e4, muted=0x9db8, amber=0xfe29, danger=0xf989, green=0x6ef4, magenta=0xfa7e;
class Frame : public GFXcanvas16 {
public:
  Frame() : GFXcanvas16(W,H,false) {}
  bool allocate() { buffer=static_cast<uint16_t*>(ps_malloc(W*H*2)); return buffer!=nullptr; }
};
Frame screen;
esp_lcd_panel_handle_t lcd;
FlightModel flight;
CabinImu cabin;
CabinPressure pressure;
CabinLight light;
PressureTrend verticalSpeed;
LaserHeight laserHeight;
AglTracker aglTracker;
HeadingSolution cabinHeading;
float localFieldBearing=NAN;
constexpr int altX=695,altWidth=98,baroY=68,baroHeight=34;
bool live=true;
enum Page { Instrument, Settings, Direct, Altimeter };
Page page=Instrument;
Page baroReturn=Instrument;
enum Tab { DisplayTab, AlignmentTab, SensorsTab, EquipmentTab, SimulatorTab, PodTab };
Tab tab=DisplayTab;
enum Gesture { Idle, Raise, Lower };
Gesture gesture=Idle;
Mount mount;
Preferences prefs;
bool prefsReady=false,confirmClear=false,csv=false;
int sensorGroup=0,frontCandidate=0;
float startElevation[2]{};
String alignmentNote;
PanelAlerts alerts;
bool air=true, paused=false, down=false, dragging=false, nav=false;
int touchX, touchY, startX, startY;
float initialBank, initialPitch;
uint8_t gt=0;
unsigned frames=0, touches=0, brightness=85;
uint32_t previousTime, lastDraw;
uint16_t skyColor[405], groundColor[405];
String latitude="43.65", longitude="-79.55";
bool editLon=false, replaceValue=true;
double destLat, destLon;
constexpr int standardBaro=2992, minBaro=2500, maxBaro=3500;
int baroSetting=standardBaro, draftBaro=standardBaro;
float baroOffsetFt=0;

String baroText(int hundredths){return String(hundredths*.01f,2);}
float altitudeOffset(int hundredths){
  // Kollsman scale displacement from the standard pressure-altitude datum.
  return 145442.2f*(powf(float(hundredths)/standardBaro,.190263f)-1);
}

bool readI2c(uint8_t addr,uint16_t reg,uint8_t* data,int n) {
  Wire.beginTransmission(addr); Wire.write(reg>>8); Wire.write(reg&255);
  if(Wire.endTransmission(false) || Wire.requestFrom(addr,(uint8_t)n)!=n) return false;
  return Wire.readBytes(data,n)==(size_t)n;
}
void clearTouch() {
  Wire.beginTransmission(gt); Wire.write(0x81); Wire.write(0x4e); Wire.write(0); Wire.endTransmission();
}
bool backlight() {
  Wire.beginTransmission(0x2f); Wire.write(0x20); Wire.write(brightness); return Wire.endTransmission()==0;
}
void initPanel() {
  Wire.begin(45,46,400000);
  pinMode(36,OUTPUT); pinMode(42,OUTPUT); digitalWrite(36,LOW); digitalWrite(42,LOW);
  delay(15); digitalWrite(36,HIGH); delay(55); pinMode(42,INPUT); delay(60);
  uint8_t id[5]={};
  for(uint8_t addr:{0x5d,0x14}) {
    if(readI2c(addr,0x8140,id,4) && !memcmp(id,"911",3)) {gt=addr; break;}
  }
  esp_lcd_rgb_panel_config_t c={};
  c.clk_src=LCD_CLK_SRC_DEFAULT; c.data_width=16; c.num_fbs=1; c.flags.fb_in_psram=1;
  c.dma_burst_size=64;
  c.timings.pclk_hz=18000000; c.timings.h_res=W; c.timings.v_res=H;
  c.timings.hsync_pulse_width=4; c.timings.hsync_back_porch=8; c.timings.hsync_front_porch=8;
  c.timings.vsync_pulse_width=4; c.timings.vsync_back_porch=16; c.timings.vsync_front_porch=16;
  c.timings.flags.pclk_active_neg=1;
  c.hsync_gpio_num=40; c.vsync_gpio_num=41; c.de_gpio_num=2; c.pclk_gpio_num=3; c.disp_gpio_num=-1;
  const int pins[]={8,7,6,5,4,14,13,12,11,10,9,19,18,17,16,15};
  memcpy(c.data_gpio_nums,pins,sizeof(pins));
  ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&c,&lcd));
  ESP_ERROR_CHECK(esp_lcd_panel_reset(lcd)); ESP_ERROR_CHECK(esp_lcd_panel_init(lcd));
  if(!screen.allocate()) {Serial.println("PSRAM canvas allocation failed"); abort();}
  screen.setTextWrap(false);
  Serial.printf("Ghetto GNC / DHE04005D / 800x480 / GT911=%s addr=%02x backlight=%s PSRAM=%u\n",
    id,gt,backlight()?"OK":"FAIL",ESP.getPsramSize());
}
void textAt(int x,int y,const String& s,uint16_t color=white,bool bold=false,bool centered=false) {
  screen.setFont(bold?&FreeSansBold12pt7b:&FreeSans9pt7b);
  if(centered) { int16_t a,b; uint16_t w,h; screen.getTextBounds(s,0,0,&a,&b,&w,&h); x-=a+w/2; }
  screen.setTextColor(color); screen.setCursor(x,y); screen.print(s);
}
void button(int x,int y,int w,int h,const String& label,bool active=false) {
  screen.fillRoundRect(x,y,w,h,8,active?0x1b8a:slate);
  textAt(x+w/2,y+h/2+7,label,active?ice:white,false,true);
}
void alertRow(int y,const String& title,bool warning,bool advisory=false){
  if(!title.length())return;
  uint16_t ink=advisory?white:warning?0xfdb6:0xff31;
  int16_t a,b;uint16_t width,height;
  screen.setFont(&FreeSansBold12pt7b);
  screen.getTextBounds(title,0,0,&a,&b,&width,&height);
  bool bold=width<=452;
  if(!bold){screen.setFont(&FreeSans9pt7b);screen.getTextBounds(title,0,0,&a,&b,&width,&height);}
  int w=width+40;
  int left=CX-w/2;
  screen.fillRoundRect(left,y,w,36,7,advisory?dark:warning?0x4803:0x3121);
  screen.drawRoundRect(left,y,w,36,7,advisory?muted:warning?danger:amber);
  textAt(CX,y+25,title,ink,bold,true);
}
String heading(float v) { char b[5]; snprintf(b,sizeof(b),"%03d",((int)lroundf(v)%360+360)%360); return String(b); }
void updateAirInstruments(){
  PodStatus pod=readPodStatus();
  bool freshReply=pod.frame.version==3 && pod.synchronized && pod.rangeCurrent() &&
    (pod.diag.laser==GncPod::Measured || pod.diag.laser==GncPod::NoReturn);
  laserHeight=aglTracker.update(millis(),pod.session,pod.timing.sequence,pod.shotAt,
    GncPod::rangeLifetime(pod.timing.periodMs),freshReply,pod.has(GncPod::Range) && pod.frame.rangeDm,
    freshSample(cabin.poseAt,160) && gesture==Idle,laserDownFraction(cabin.bank,cabin.pitch),
    cabinDownAt(pod.shotAt),pod.frame.rangeDm*.1);
  if(freshSample(pressure.at,500))verticalSpeed.add(pressure.at,pressure.altitudeFt);
  else verticalSpeed.reset();
  bool pose=freshSample(cabin.poseAt,500);
  bool freshField=freshSample(cabin.fieldAt,500);
  bool disturbed=freshField && !plausibleField(cabin.field);
  localFieldBearing=pose && freshField?fieldBearing(cabin.rawPose,mount.correction(),cabin.field):NAN;
  float fused=!disturbed && freshSample(cabin.magAt,500) && cabin.magHorizontal?cabin.magnetic:NAN;
  cabinHeading=resolveHeading(fused,cabin.magQuality,disturbed?NAN:localFieldBearing,cabin.fieldQuality,
    pose && fabsf(cabin.pitch)<80?cabin.yaw:NAN);
}
String signedValue(float v,int digits) {return (v>=0?String("+"):String(""))+String(v,digits);}
uint16_t rgb(int r,int g,int b) { return ((r&248)<<8)|((g&252)<<3)|(b>>3); }
void attitude(float bank,float pitch,float viewHeading,float cameraHeight,float eastM,float northM) {
  float angle=bank*DEG_TO_RAD, cs=cosf(angle),sn=sinf(angle);
  float offset=pitch*5.4f;
  for(int y=0;y<405;y++){
    if(fabsf(sn)<.0001f){screen.drawFastHLine(0,y,W,(y-CY)*cs<offset?skyColor[y]:groundColor[y]);continue;}
    int split=(int)constrain(CX+(offset-(y-CY)*cs)/sn,0.f,(float)W);
    screen.drawFastHLine(0,y,split,sn>0?skyColor[y]:groundColor[y]);
    screen.drawFastHLine(split,y,W-split,sn>0?groundColor[y]:skyColor[y]);
  }
  auto xy=[&](float x,float y,int& px,int& py){
    float off=y+pitch*5.4f; px=CX+lroundf(x*cs+off*sn); py=CY+lroundf(-x*sn+off*cs);
  };
  auto segment=[&](float x,float y,float xx,float yy,uint16_t color){
    int a,b,c,d;xy(x,y,a,b);xy(xx,yy,c,d);screen.drawLine(a,b,c,d,color);
  };
  // Project fixed world grid lines and clip them to the ground before the attitude rotation.
  float cam=fmaxf(4,cameraHeight), focal=305, far=cam*20, near=cam*.45f;
  float stride=exp2f(floorf(log2f(fmaxf(cam,40)/2))), hd=viewHeading*DEG_TO_RAD;
  float sine=sinf(hd), cosine=cosf(hd);
  auto grid=[&](float side,float ahead,float ds,float da) {
    float lo=-far*3, hi=far*3;
    auto clip=[&](float p,float q) {
      if(fabsf(p)<.00001f) return q>=0;
      float t=q/p; if(p>0) hi=fminf(hi,t); else lo=fmaxf(lo,t);
      return lo<hi;
    };
    if(!clip(-da,ahead-near)||!clip(da,far-ahead)||!clip(ds-2*da,2*ahead-side)||!clip(-ds-2*da,2*ahead+side))return;
    float z1=ahead+lo*da,z2=ahead+hi*da;
    segment(focal*(side+lo*ds)/z1,focal*cam/z1,focal*(side+hi*ds)/z2,focal*cam/z2,0x82a9);
  };
  for(int i=-50;i<=50;i++){
    float e=i*stride-fmodf(eastM,stride), n=i*stride-fmodf(northM,stride);
    grid(e*cosine,e*sine,-sine,cosine); grid(-n*sine,n*cosine,cosine,sine);
  }
  segment(-900,0,900,0,white);
  for(int p=-80;p<=80;p+=5) {
    if(!p||fabsf(p-pitch)>25)continue;
    int width=p%10==0?54:22;
    segment(-width,-p*5.4f,-6,-p*5.4f,white);segment(6,-p*5.4f,width,-p*5.4f,white);
    if(p%10==0) {int x,y;xy(width+7,-p*5.4f,x,y);textAt(x,y+5,String(p),white);}
  }
  for(int deg=-60;deg<=60;deg+=10) {
    float a=deg*DEG_TO_RAD,r=143,inner=(deg%30==0)?131:137;
    screen.drawLine(CX+r*sinf(a),CY-r*cosf(a),CX+inner*sinf(a),CY-inner*cosf(a),white);
  }
  float a=-angle; screen.fillTriangle(CX+146*sinf(a),CY-146*cosf(a),CX+136*sinf(a)-5,CY-136*cosf(a)+2,CX+136*sinf(a)+5,CY-136*cosf(a)+2,amber);
  for(int t=0;t<5;t++){
    screen.drawLine(315,CY+t,369,CY+t,amber); screen.drawLine(369,CY+t,381,CY+10+t,amber);
    screen.drawLine(485,CY+t,431,CY+t,amber); screen.drawLine(431,CY+t,419,CY+10+t,amber);
  }
  screen.fillCircle(CX,CY,5,amber);
}
void tape(bool speed, float value, bool valid) {
  int x=speed?7:altX, y=baroY, w=altWidth, mid=203,step=speed?10:100;
  screen.fillRect(x,y,w,252,slate);
  if(speed)textAt(x+8,y+19,"IAS  KT",ice);
  else{
    screen.fillRoundRect(x,y,w,baroHeight,5,0x1249);
    screen.drawRoundRect(x,y,w,baroHeight,5,ice);
    textAt(x+w/2,y+23,baroText(baroSetting),ice,false,true);
  }
  if(!valid) {textAt(x+w/2,mid+7,"INOP",amber,true,true);return;}
  int base=(int)floorf(value/step)*step;
  for(int i=base-6*step;i<=base+6*step;i+=step) {
    int py=mid+lroundf((value-i)*33/step);
    if(py<(speed?100:114)||py>305||(speed&&i<0))continue;
    screen.drawFastHLine(speed?x+w-12:x,py,12,muted);
    if(abs(py-mid)>24)textAt(x+w/2,py+5,String(i),muted,false,true);
  }
  if(speed) for(int py=96;py<316;py++) {
    float k=value+(mid-py)*step/33.f;
    uint16_t c=k>=172?danger:k>=130?amber:k>=66?green:slate;
    screen.drawFastHLine(x+w-4,py,4,c);
  }
  screen.fillRect(x+3,mid-15,w-6,34,dark);textAt(x+w/2,mid+9,String(lroundf(value)),white,true,true);
}
void drawVerticalSpeed(float rate){
  int mid=altX+altWidth/2;
  screen.fillRect(altX,322,altWidth,42,dark);
  textAt(mid,336,"V/S  FPM",muted,false,true);
  if(!isfinite(rate)){textAt(mid,358,"INOP",amber,false,true);return;}
  int rounded=lroundf(rate/50)*50;
  int x=altX+12;
  if(rounded){
    bool climb=rounded>0;int tip=climb?343:358,base=climb?350:351;
    screen.drawFastVLine(x,345,12,ice);
    screen.fillTriangle(x,tip,x-4,base,x+4,base,ice);
  }else screen.drawFastHLine(x-4,351,9,muted);
  textAt(mid+6,359,String(abs(rounded)),white,abs(rounded)<10000,true);
}
void instrument() {
  bool pose=freshSample(cabin.poseAt,500);
  bool hasHeading=!live || isfinite(cabinHeading.degrees);
  float bearing=live?(hasHeading?cabinHeading.degrees:0):flight.heading;
  if(!live)attitude(flight.bank,flight.pitch,bearing,flight.height,flight.east,flight.north);
  else if(pose)attitude(cabin.bank,cabin.pitch,bearing,198,0,0);
  else {screen.fillRect(0,0,W,405,dark);textAt(CX,CY,"ATT  INOP",amber,true,true);}
  tape(true,flight.ias,!live && air);
  tape(false,(live?pressure.altitudeFt:2800+flight.height/flight.foot)+baroOffsetFt,live?freshSample(pressure.at,1200):air);
  screen.fillRect(0,0,W,47,dark);
  int hd=lroundf(bearing);
  for(int t=(hd/5)*5-55;hasHeading && t<=hd+55;t+=5){
    int x=CX+(t-bearing)*7;
    if(x<24 || x>715) continue;
    screen.drawFastVLine(x,36,t%10==0?9:4,muted);
    if(t%10==0 && abs(x-CX)>73)textAt(x,26,heading(t),muted,false,true);
  }
  textAt(CX,27,hasHeading?heading(hd):"INOP",hasHeading?white:amber,true,true);
  if(live && hasHeading)textAt(CX+25,26,cabinHeading.label(),cabinHeading.source==NorthRef::Magnetic?ice:amber);
  screen.fillTriangle(CX-5,37,CX+5,37,CX,43,ice);
  screen.fillRoundRect(736,-12,78,60,13,slate);
  // A solid toothed ring remains readable at panel resolution.
  int lastX=770+12,lastY=23;
  const int radii[]={12,17,17,12};
  for(int i=1;i<=32;i++){
    float a=i*PI/16;
    int radius=radii[i%4];
    int x=770+lroundf(radius*cosf(a)),y=23+lroundf(radius*sinf(a));
    screen.fillTriangle(770,23,lastX,lastY,x,y,ice);
    lastX=x;lastY=y;
  }
  screen.fillCircle(770,23,6,slate);
  drawVerticalSpeed(live?verticalSpeed.fpm:air?flight.vertical*60/flight.foot:NAN);
  LaserHeight agl=laserHeight;
  if(!live){
    double down=laserDownFraction(flight.bank,flight.pitch);
    agl=air?projectLaserRange(down>0?flight.height/down:0,down):LaserHeight{};
  }
  screen.fillRoundRect(642,366,151,36,6,dark);textAt(650,390,"AGL",ice);
  String height=agl.tiltLimited?"TILT LIM":isfinite(agl.feet)?String(lround(agl.feet))+(agl.marked?"* ft":" ft"):"INOP";
  textAt(741,390,height,isfinite(agl.feet) && !agl.closer?white:amber,false,true);
  bool hasTurn=!live || (freshSample(cabin.turnAt,200) && freshSample(cabin.poseAt,200));
  float turn=live?cabin.turnRate:flight.turn;
  screen.fillRoundRect(7,328,153,67,6,dark);
  textAt(15,349,"TURN",ice);
  textAt(110,349,hasTurn?String(fabsf(turn),1)+"/s":"INOP",hasTurn?white:amber,false,true);
  textAt(16,382,"L",muted);textAt(140,382,"R",muted);
  screen.drawFastHLine(35,375,97,muted);
  for(int x:{41,83,125})screen.drawFastVLine(x,370,11,muted);
  if(hasTurn){
    int x=83+lroundf(constrain(turn,-3.4f,3.4f)*14);
    screen.fillTriangle(x-5,362,x+5,362,x,371,ice);
  }
  String attitudeCue;
  if(alerts.bank){
    attitudeCue=alerts.limit?"BANK LIMIT":"BANK ANGLE";
    float roll=live?cabin.bank:flight.bank;
    if(fabsf(roll)<179 && fabsf(live?cabin.pitch:flight.pitch)<85)
      attitudeCue+=roll>0?"   /   ROLL LEFT":"   /   ROLL RIGHT";
  }
  if(alerts.high || alerts.low){
    if(attitudeCue.length())attitudeCue+="   |   ";
    attitudeCue+=alerts.high?"PITCH HIGH":"PITCH LOW";
  }
  if(attitudeCue.length())alertRow(alerts.primary || alerts.heightCall>=0?314:358,attitudeCue,alerts.limit);
  if(alerts.primary)alertRow(358,alerts.primary,alerts.warning);
  else if(alerts.heightCall>=0)alertRow(358,String(alerts.heightCall)+" FT",false,true);
  screen.fillRect(0,405,W,75,dark);
  const char* names[]={"ROLL","PITCH","REL YAW","NORMAL G"};
  String values[]={signedValue(flight.bank,1),signedValue(flight.pitch,1),signedValue(remainderf(flight.heading,360),1),String(flight.load,2)+" g"};
  if(live){
    names[3]="TOTAL G";
    values[0]=pose?signedValue(cabin.bank,1):"INOP";
    values[1]=pose?signedValue(cabin.pitch,1):"INOP";
    values[2]=pose?signedValue(cabin.yaw,1):"INOP";
    values[3]=freshSample(cabin.accelAt,500)?String(cabin.totalG,2)+" g":"INOP";
  }
  for(int i=0;i<4;i++){textAt(14+i*112,428,names[i],muted);textAt(14+i*112,461,values[i],white,true);}
  screen.drawFastVLine(449,415,52,slate);
  textAt(467,429,live?"GPS  /  INOP":paused?"SIM  /  PAUSED":air?"GPS  /  SIM":"SIM  /  GPS INOP",live?ice:amber);
  if(!live && air)textAt(467,458,"GS "+String(lroundf(flight.forward/flight.knot))+" kt    TRK "+heading(hd),white);
  if(!live && nav && air) {
    double lat=43.6+flight.north/111320.0,lon=-79.6+flight.east/(111320.0*cos(43.6*DEG_TO_RAD));
    double dy=(destLat-lat)*111320, dx=(destLon-lon)*111320*cos(lat*DEG_TO_RAD);
    screen.fillRect(460,406,245,31,dark);
    textAt(467,429,"SIM  D "+heading(atan2(dx,dy)*RAD_TO_DEG)+"   "+String(hypot(dx,dy)/1852,1)+" NM",magenta);
  }
  if(!live)button(710,415,82,53,"D  >",nav);
}
#include "PanelSettings.h"
void directPage() {
  screen.fillScreen(dark);textAt(32,46,"Direct to waypoint",white,true);
  button(615,12,152,53,"Close");
  button(32,80,353,62,"LAT   "+latitude,!editLon); button(405,80,362,62,"LON   "+longitude,editLon);
  const char* keys[]={"1","2","3","4","5","6","7","8","9","+/-","0","."};
  for(int i=0;i<12;i++)button(32+(i%3)*113,159+(i/3)*75,104,62,keys[i]);
  button(405,159,362,60,"Backspace");button(405,235,362,60,"Clear route");
  button(405,311,362,60,"Activate direct to",true);
  textAt(406,420,"Decimal degrees. West is negative.",muted);
}
constexpr int baroSteps[]={-10,-1,1,10};
void baroEditor(){
  instrument();
  screen.fillRoundRect(170,90,460,293,14,dark);
  screen.drawRoundRect(170,90,460,293,14,slate);
  textAt(194,124,"ALTIMETER SETTING",ice);
  textAt(400,175,baroText(draftBaro)+" inHg",white,true,true);
  const char* labels[]={"-0.10","-0.01","+0.01","+0.10"};
  for(int i=0;i<4;i++)button(190+i*107,197,98,62,labels[i]);
  button(190,296,110,64,"Cancel");
  button(310,296,164,64,"STD  29.92");
  button(484,296,126,64,"Set",true);
}
void touchEvent(int x,int y,bool first) {
  if(first){touches++;dragging=false; startX=x;startY=y;initialBank=flight.bank; initialPitch=flight.pitch;}
  if(page==Altimeter){
    if(!first)return;
    if(y>=197 && y<259 && x>=190 && x<609){
      int dx=x-190;
      if(dx%107<98)draftBaro=constrain(draftBaro+baroSteps[dx/107],minBaro,maxBaro);
    }else if(y>=296 && y<360){
      if(x>=190 && x<300)page=baroReturn;
      if(x>=310 && x<474)draftBaro=standardBaro;
      if(x>=484 && x<610){
        baroSetting=draftBaro;baroOffsetFt=altitudeOffset(baroSetting);page=baroReturn;
      }
    }
    return;
  }
  if(page==Settings){if(first)settingsTap(x,y);return;}
  if(page==Direct && first){
    if(y<70&&x>610){page=Instrument;return;}
    if(y>=80&&y<142){editLon=x>=397;replaceValue=true;return;}
    String& v=editLon?longitude:latitude;
    if(x>=32&&x<363&&y>=159&&y<446){
      int k=((y-159)/75)*3+(x-32)/113; if(k>=12)return;
      if(k==9){if(v.startsWith("-"))v.remove(0,1);else v="-"+v;replaceValue=false;}
      else {char c="123456789?0."[k];if(replaceValue){v="";replaceValue=false;} if(v.length()<10 && (c!='.'||v.indexOf('.')<0))v+=c;}
    } else if(x>=405&&y>=159&&y<219){if(v.length())v.remove(v.length()-1);replaceValue=false;}
    else if(x>=405&&y>=235&&y<295){nav=false;page=Instrument;}
    else if(x>=405&&y>=311&&y<371){
      char *latEnd,*lonEnd;double lat=strtod(latitude.c_str(),&latEnd),lon=strtod(longitude.c_str(),&lonEnd);
      if(latEnd!=latitude.c_str()&&lonEnd!=longitude.c_str()&&!*latEnd&&!*lonEnd&&fabs(lat)<=90 && fabs(lon)<=180){
        destLat=lat;destLon=lon;nav=true;page=Instrument;
      }
    }return;
  }
  if(page!=Instrument)return;
  if(first){
    if(y<55 && x>729){targetCount=0;page=Settings;return;}
    if(x>=altX && x<altX+altWidth && y>=baroY-8 && y<baroY+baroHeight+4){baroReturn=Instrument;draftBaro=baroSetting;page=Altimeter;return;}
    if(live)return;
    if(y>405 && x>700){page=Direct;replaceValue=true;return;}
    dragging=x>110&&x<680&&y>55&&y<390;
  }
  if(dragging){
    flight.bank=constrain(initialBank+(x-startX)*.28f,-65.f,65.f);
    flight.pitch=constrain(initialPitch+(startY-y)*.18f,-32.f,32.f);
  }
}
void pollTouch() {
  if(!gt)return;
  uint8_t status=0,p[8];
  if(!readI2c(gt,0x814e,&status,1)||!(status&0x80))return;
  bool active=(status&15)>0 && (status&15)<=5;
  if(active&&readI2c(gt,0x814f,p,8)){
    int x=p[1]|(p[2]<<8),y=p[3]|(p[4]<<8);
    if(x<W && y<H){touchX=x;touchY=y;touchEvent(x,y,!down);}
  } else if(!active && down && dragging && abs(touchX-startX)<6 && abs(touchY-startY)<6 &&
            abs(startX-CX)<55 && abs(startY-CY)<40){flight.bank=flight.pitch=0;}
  clearTouch(); down=active; if(!down)dragging=false;
}
void setup(){
  Serial.begin(115200);delay(120);
  prefsReady=prefs.begin("gnc-panel",false);
  if(prefsReady){
    brightness=constrain(prefs.getUChar("brightness",85),10,100);
    if(prefs.getBytesLength("mount")==sizeof(mount)){
      prefs.getBytes("mount",&mount,sizeof(mount));if(!mount.valid())mount=Mount{};
    }
  }
  applyCabinMount(mount);initPanel();beginCabinSensors();flight.reset(650);
  beginPodRadio();
  for(int y=0;y<405;y++){
    float sky=fminf(1,y/260.f), ground=fmaxf(0,(y-90)/315.f);
    skyColor[y]=rgb(21+34*sky,52+87*sky,86+72*sky);
    groundColor[y]=rgb(158-71*ground,107-50*ground,76-26*ground);
  }
  previousTime=millis();
}
void loop(){
  cabin=readCabinImu();pressure=pollCabinPressure();light=pollCabinLight();
  updateAirInstruments();
  pollTouch();
  uint32_t now=millis();float dt=fminf(.15f,(now-previousTime)*.001f);previousTime=now;
  if(!live && !paused){while(dt>.02f){flight.step(.02f);dt-=.02f;}flight.step(dt);}
  observeGesture();
  bool pose=live ? freshSample(cabin.poseAt,500) && gesture==Idle : true;
  bool simAir=!live && air;
  alerts.update(pose?(live?cabin.bank:flight.bank):NAN,pose?(live?cabin.pitch:flight.pitch):NAN,
    simAir?flight.ias:NAN,simAir?flight.height/flight.foot:NAN,
    simAir?-flight.vertical*60/flight.foot:NAN,simAir && flight.approaching,simAir && flight.stalled,simAir && flight.grounded,now);
  static uint32_t lastCsv=0;
  if(csv && now-lastCsv>=200){
    lastCsv=now;Serial.printf("CSV,%u",now);
    const float* vectors[]={cabin.accel,cabin.gyro,cabin.field};
    uint32_t times[]={cabin.accelAt,cabin.gyroAt,cabin.fieldAt};
    for(int i=0;i<3;i++)for(int k=0;k<3;k++)Serial.printf(",%.3f",freshSample(times[i],550)?vectors[i][k]:NAN);
    Serial.printf(",%.2f,%.0f\n",freshSample(pressure.at,1200)?pressure.hPa:NAN,freshSample(light.at,1000)?float(light.counts):NAN);
  }
  if(now-lastDraw>=50){
    lastDraw=now;
    if(page==Settings)settings();else if(page==Direct)directPage();else if(page==Altimeter)baroEditor();else instrument();
    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(lcd,0,0,W,H,screen.getBuffer()));frames++;
  }
  // Return a small copy of the rendered frame for USB-only bench diagnostics.
  int command = Serial.available() ? Serial.read() : -1;
  if(command=='g'){
    auto p=readPodStatus();
    Serial.printf("GNC5 AGL seq=%lu period_ms=%u probe_ms=%u rtt_ms=%lu sync=%d age_ms=%ld raw_m=%.1f ft=%.2f tilt=%d star=%d closer=%d\n",
      (unsigned long)p.timing.sequence,p.timing.periodMs,p.timing.probeMs,(unsigned long)p.rttMs,p.synchronized,
      (long)int32_t(millis()-p.shotAt),p.has(GncPod::Range)?p.frame.rangeDm*.1:NAN,
      laserHeight.feet,laserHeight.tiltLimited,laserHeight.marked,laserHeight.closer);
  }
  if(command=='p'){
    PodStatus s=readPodStatus();
    Serial.printf("POD ready=%d nearby=%u first=%s paired=%s connected=%d fresh=%d frames=%u seq=%u sensors=%u hPa=%.2f temp=%.2f\n",
      s.ready,s.count,s.count?s.nearby[0].id:"-",s.paired,s.connected,s.fresh(),s.samples,
      s.frame.sequence,s.fresh()?s.frame.sensors:0,s.has(GncPod::Pressure)?s.frame.pressurePa*.01f:NAN,
      s.has(GncPod::Pressure)?s.frame.temperatureCentiC*.01f:NAN);
  }
  // USB bench controls exercise the same rendered touch targets as the touchscreen.
  if(command=='P'){page=Settings;tab=PodTab;settings();}
  if(command=='D' || command=='E'){
    page=Settings;settings();
    settingsTap(command=='D'?334:464,95);settings();
    if(command=='D'){settingsTap(536,151);settings();}
  }
  if(command=='K' && page==Settings && tab==PodTab)settingsTap(675,221);
  if(command=='X' && page==Settings && tab==PodTab)settingsTap(675,423);
  if(command=='Q' && page==Settings && tab==PodTab)settingsTap(725,34);
  if(command=='i'){
    Serial.print("GNC5 I2C responders:");
    for(uint8_t addr=8;addr<120;addr++){
      Wire.beginTransmission(addr);
      if(Wire.endTransmission()==0)Serial.printf(" %02x",addr);
    }
    Serial.println();
    for(uint8_t addr:{0x46,0x47}){
      Wire.beginTransmission(addr); Wire.write(1);
      if(!Wire.endTransmission(false) && Wire.requestFrom(addr,(uint8_t)1)==1){
        Serial.printf("GNC5 barometer at %02x CHIP_ID=%02x\n",addr,Wire.read());
        Serial.print("GNC5 BMP registers");
        for(uint8_t reg:{0x1d,0x1e,0x1f,0x20,0x21,0x22,0x28,0x36,0x37,0x38}){
          Wire.beginTransmission(addr);Wire.write(reg);
          if(!Wire.endTransmission(false) && Wire.requestFrom(addr,(uint8_t)1)==1)
            Serial.printf(" %02x=%02x",reg,Wire.read());
        }
        Serial.println();
      }
    }
  }
  if(command=='?' && frames){
    Serial.println("GNC5 RGB565LE 200 120");
    uint16_t row[200];
    for(int y=0;y<H;y+=4){
      for(int x=0;x<W;x+=4)row[x/4]=screen.getPixel(x,y);
      Serial.write((const uint8_t*)row,sizeof(row));
    }
    Serial.println(); previousTime=millis();
  }
  if(command=='!' && frames){
    // Native framebuffer capture. Each little-endian pair is a run length and RGB565 color.
    Serial.printf("GNC5 RLE565LE %d %d\n",W,H);
    static uint16_t runs[W*2];
    const uint16_t* pixels=screen.getBuffer();
    for(int y=0;y<H;y++){
      int words=0;
      for(int x=0;x<W;){
        int start=x++;
        while(x<W && pixels[x]==pixels[start])x++;
        runs[words++]=x-start;
        runs[words++]=pixels[start];
      }
      Serial.write((const uint8_t*)runs,words*sizeof(uint16_t));
      pixels+=W;
    }
    Serial.println(); previousTime=millis();
  }
  static uint32_t statusTime;
  if(now-statusTime>=3000){statusTime=now;
    if(live)Serial.printf("GNC5 SENSORS frame=%u touch=%02x BNO085=%s roll=%.1f pitch=%.1f BMP580=%s hPa=%.2f PA_ft=%.0f VEML7700=%s ALS=%u total_g=%.2f turn_dps=%.2f inHg=%.2f ALT_ft=%.0f VSI_fpm=%.0f HDG=%s %.1f field_deg=%.1f field_q=%d rot_q=%d fused_deg=%.1f disagree=%d front_set=%d edge=%d\n",frames,gt,
      freshSample(cabin.poseAt,500)?"OK":"MISSING",cabin.bank,cabin.pitch,freshSample(pressure.at,1200)?"OK":"MISSING",pressure.hPa,pressure.altitudeFt,
      freshSample(light.at,1000)?"OK":"MISSING",light.counts,
      freshSample(cabin.accelAt,500)?cabin.totalG:NAN,freshSample(cabin.turnAt,200)?cabin.turnRate:NAN,
      baroSetting*.01f,freshSample(pressure.at,1200)?pressure.altitudeFt+baroOffsetFt:NAN,
      verticalSpeed.fpm,cabinHeading.label(),cabinHeading.degrees,cabinHeading.fieldDegrees,
      freshSample(cabin.fieldAt,500)?int(cabin.fieldQuality):-1,freshSample(cabin.magAt,500)?int(cabin.magQuality):-1,
      freshSample(cabin.magAt,500) && cabin.magHorizontal?cabin.magnetic:NAN,cabinHeading.disagreement,mount.front,mount.edge);
    else Serial.printf("GNC5 SIM frame=%u touch=%02x presses=%u page=%d bank=%.1f pitch=%.1f IAS=%.1f AGL=%.0f\n",frames,gt,touches,page,flight.bank,flight.pitch,flight.ias,flight.height/flight.foot);}
  delay(3);
}
