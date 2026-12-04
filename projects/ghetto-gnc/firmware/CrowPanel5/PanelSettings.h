#pragma once

// Touch targets are registered from the same rectangles used to paint each control.
enum SettingAction {
  DoneAction,TabDisplay,TabAlignment,TabSensors,TabEquipment,TabSimulator,TabPod,
  Dimmer,Brighter,EditBaro,LevelMount,DetectFront,ClearMount,GroupImu,GroupAir,GroupCompass,GroupPod,
  SaveCompass,ToggleCsv,UseLive,UseSim,PauseSim,MockFeeds,LowReset,HighReset,LevelSim,
  PairFirst,PairSecond,PairThird,ForgetPod,CancelForget
};
struct Target {int x,y,w,h;SettingAction action;};
Target targets[24];
unsigned targetCount=0;
NearbyPod displayedPods[3]{};
bool confirmForget=false,podStorageError=false;
const uint16_t panelSurface=0x1126, panelLine=0x2a8b, selectedFill=0x1249;

void target(int x,int y,int w,int h,SettingAction action){
  if(targetCount<24)targets[targetCount++]={x,y,w,h,action};
}
void settingKey(int x,int y,int w,int h,const String& name,SettingAction action,bool selected=false,bool enabled=true){
  screen.fillRoundRect(x,y,w,h,8,selected?selectedFill:panelSurface);
  screen.drawRoundRect(x,y,w,h,8,enabled?(selected?ice:panelLine):slate);
  textAt(x+w/2,y+h/2+6,name,enabled?(selected?ice:white):muted,false,true);
  if(enabled)target(x,y,w,h,action);
}
void sectionLabel(int x,int y,const String& s){textAt(x,y,s,ice);}
void divider(int y){screen.drawFastHLine(24,y,752,panelLine);}
void dataRow(int x,int y,const String& name,const String& value){
  textAt(x,y,name,muted);textAt(x+122,y,value,white);
}
String rawHex(const uint8_t* bytes,unsigned count){
  if(!count)return "--";
  char out[24]={};
  for(unsigned i=0;i<count && i<8;i++)snprintf(out+3*i,sizeof(out)-3*i,"%02X ",bytes[i]);
  return out;
}
const char* laserState(const PodStatus& p){
  if(!p.fresh())return "Pod offline";
  if(p.diag.laser==GncPod::InvalidFrame)return "Invalid reply";
  if(!p.rangeCurrent())return "No fresh reply";
  if(p.has(GncPod::Range))return "Ranging";
  if(p.frame.version==1)return "No range";
  switch(p.diag.laser){
    case GncPod::NoReturn:return "No return";
    case GncPod::InvalidFrame:return "Invalid reply";
    default:return "No UART reply";
  }
}
const char* pitotState(const PodStatus& p){
  if(!p.fresh())return "Pod offline";
  if(p.frame.version==1)return "No diagnostics";
  if(!p.diag.airCount)return "No I2C reply";
  if(p.diag.airCount!=4)return "Short read";
  const char* status[]={"Receiving","Command mode","Stale sample","Sensor fault"};
  return status[p.diag.airBytes[0]>>6];
}
void podDiagnostics(const PodStatus& p){
  bool detailed=p.fresh() && p.frame.version>=2;
  auto& d=p.diag;
  sectionLabel(28,203,"LR1200E2   /   LASER");
  textAt(545,203,laserState(p),p.has(GncPod::Range)?green:amber);
  dataRow(28,228,"UART RX",detailed?rawHex(d.laserBytes,d.laserCount):"--");
  dataRow(445,228,"Range",p.has(GncPod::Range)?String(p.frame.rangeDm*.1f,1)+" m":"--");
  String angle="--",boot="--";
  if(detailed){
    if(d.angleState==GncPod::AngleValid)angle="Raw 0x"+String((d.angleHigh<<8)|d.angleLow,HEX);
    if(d.angleState==GncPod::AngleFailed)angle="Failed (0x"+String(d.angleStatus,HEX)+")";
    if(d.angleState==GncPod::NoAngleReply)angle="No valid reply";
    boot=!d.bootSeen?"Not observed":d.bootStatus==1?"Passed":"Error 0x"+String(d.bootError,HEX);
  }
  dataRow(28,253,"Angle query",angle);dataRow(445,253,"Power-on test",boot);
  divider(265);
  sectionLabel(28,289,"BMP585   /   STATIC PRESSURE");
  textAt(545,289,p.has(GncPod::Pressure)?"Receiving":p.fresh()?"No sample":"Pod offline",p.has(GncPod::Pressure)?green:amber);
  dataRow(28,315,"Pressure",p.has(GncPod::Pressure)?String(p.frame.pressurePa*.01f,2)+" hPa":"--");
  dataRow(445,315,"Chip temp",p.has(GncPod::Pressure)?String(p.frame.temperatureCentiC*.01f,2)+" C":"--");
  dataRow(28,341,"Registers",detailed && d.bmpAddress?rawHex(d.bmpBytes,6):"--");
  dataRow(445,341,"I2C address",detailed && d.bmpAddress?"0x"+String(d.bmpAddress,HEX):"--");
  divider(356);
  sectionLabel(28,383,"ASPD-4525   /   DIFFERENTIAL PRESSURE");
  textAt(545,383,pitotState(p),detailed && d.airCount==4 && !(d.airBytes[0]>>6)?green:muted);
  dataRow(28,412,"I2C RX",detailed?rawHex(d.airBytes,d.airCount):"--");
  bool decoded=detailed && d.airCount==4 && (d.airBytes[0]>>6)==0;
  dataRow(28,445,"Diff pressure",decoded?String(GncPod::pitotCounts(d))+" counts":"--");
  dataRow(445,445,"Chip temp",decoded?String(GncPod::pitotTempCounts(d))+" counts":"--");
}
void equipmentRow(int y,const char* name,bool installed,const char* status,uint16_t color){
  textAt(28,y,name,white);textAt(378,y,installed?"Installed":"Planned",installed?white:muted);
  textAt(546,y,status,color);divider(y+13);
}
String xyz(const float* a,uint32_t at,int digits){
  if(!freshSample(at,550))return "No feed";
  char line[80];snprintf(line,sizeof(line),"%.*f    %.*f    %.*f",digits,a[0],digits,a[1],digits,a[2]);
  return line;
}
float lateralElevation(){
  return asinf(constrain(sinf(cabin.bank*DEG_TO_RAD)*cosf(cabin.pitch*DEG_TO_RAD),-1.f,1.f))*RAD_TO_DEG;
}
void storeMount(){
  applyCabinMount(mount);
  if(!prefsReady || prefs.putBytes("mount",&mount,sizeof(mount))!=sizeof(mount))
    alignmentNote="Active for this session. Storage unavailable.";
}
void observeGesture(){
  if(gesture==Idle)return;
  if(!freshSample(cabin.poseAt,350)){
    gesture=Idle;alignmentNote="IMU feed lost. Restart nose alignment.";return;
  }
  float delta[]={cabin.pitch-startElevation[0],lateralElevation()-startElevation[1]};
  if(gesture==Raise){
    if(fmaxf(fabsf(delta[0]),fabsf(delta[1]))<15)return;
    frontCandidate=Mount::liftedEdge(delta[0],delta[1]);
    if(frontCandidate<0){alignmentNote="Lift one edge squarely, then return to level.";return;}
    gesture=Lower;alignmentNote="Lower the same edge back to level.";
  }else if(fabsf(delta[0])<=4 && fabsf(delta[1])<=4){
    mount.edge=(mount.edge+frontCandidate)%4;mount.front=1;
    gesture=Idle;alignmentNote="Nose direction saved. Relative yaw zeroed.";storeMount();
  }
}
void northPointer(float bearing,uint16_t color,bool fieldOnly){
  constexpr int cx=131,cy=274,r=59;
  textAt(cx,201,"NOSE",muted,false,true);
  screen.drawCircle(cx,cy,r,panelLine);
  for(int i=0;i<12;i++){
    float a=i*PI/6,s=sinf(a),c=cosf(a);
    screen.drawLine(cx+(r-5)*s,cy-(r-5)*c,cx+r*s,cy-r*c,muted);
  }
  screen.fillTriangle(cx-4,207,cx+4,207,cx,214,white);
  if(!isfinite(bearing)){textAt(cx,cy+6,"No north",amber,false,true);return;}
  float a=-bearing*DEG_TO_RAD,s=sinf(a),c=cosf(a);
  int tipX=cx+36*s,tipY=cy-36*c;
  screen.drawLine(cx-22*s,cy+22*c,tipX,tipY,color);
  screen.fillTriangle(tipX,tipY,cx+17*s-6*c,cy-17*c-6*s,cx+17*s+6*c,cy-17*c+6*s,color);
  screen.fillCircle(cx,cy,3,white);
  textAt(cx+47*s,cy-47*c+5,fieldOnly?"F":"N",color,false,true);
}
void settings(){
  targetCount=0;
  screen.fillScreen(dark);
  screen.fillRect(0,0,W,65,panelSurface);
  screen.fillRect(23,19,4,26,ice);
  textAt(40,42,"Settings",white,true);
  textAt(193,40,live?"DA40 NG   /   Cabin":"DA40 NG   /   Simulator",muted);
  settingKey(680,8,97,49,"Done",DoneAction,true);
  const char* names[]={"Display","Alignment","Sensors","Equipment","Simulator","Sensor pod"};
  for(int i=0;i<6;i++){
    int x=10+i*130;
    textAt(x+65,101,names[i],i==tab?white:muted,false,true);
    if(i==tab)screen.fillRoundRect(x+12,113,106,3,1,ice);
    target(x,65,130,53,SettingAction(TabDisplay+i));
  }
  divider(119);
  bool pose=freshSample(cabin.poseAt,500);
  if(tab==DisplayTab){
    sectionLabel(28,158,"FLIGHT DISPLAY");
    textAt(28,201,"Aircraft profile",muted);textAt(272,201,"Diamond DA40 NG",white,true);
    divider(223);
    textAt(28,269,"Panel brightness",white);textAt(273,269,String(brightness)+"%",ice,true);
    settingKey(506,235,123,53,"Dimmer",Dimmer,false,brightness>10);
    settingKey(640,235,134,53,"Brighter",Brighter,false,brightness<100);
    divider(306);
    textAt(28,355,"Altimeter setting",white);textAt(272,355,baroText(baroSetting)+" inHg",ice,true);
    settingKey(569,320,205,57,"Adjust",EditBaro);
    textAt(28,442,"CrowPanel 5 in     /     800 x 480",muted);
  }else if(tab==AlignmentTab){
    sectionLabel(28,158,"AIRCRAFT REFERENCE");
    textAt(28,198,"Level reference",muted);textAt(235,198,mount.leveled?"Saved":"Sensor axes",white,true);
    settingKey(506,165,268,52,"Set wings level",LevelMount,false,pose && gesture==Idle);
    textAt(28,260,"Forward direction",muted);textAt(235,260,mount.front?"Saved":"Sensor +X",white,true);
    settingKey(506,227,268,52,gesture==Idle?"Identify nose":"Cancel gesture",DetectFront,gesture!=Idle,pose);
    divider(296);
    textAt(28,331,gesture==Raise?"Raise the nose at least 15 degrees.":gesture==Lower?"Return to the starting attitude.":"Hold the unit in its level flight orientation to set level.",white);
    textAt(28,362,alignmentNote,muted);
    settingKey(28,392,312,58,confirmClear?"Confirm clear":"Clear both references",ClearMount);
  }else if(tab==SensorsTab){
    settingKey(24,131,139,48,"Motion",GroupImu,sensorGroup==0);
    settingKey(172,131,139,48,"Air & light",GroupAir,sensorGroup==1);
    settingKey(320,131,139,48,"Compass",GroupCompass,sensorGroup==2);
    settingKey(468,131,139,48,"Pod sensors",GroupPod,sensorGroup==3);
    settingKey(616,131,160,48,csv?"USB CSV on":"USB CSV off",ToggleCsv,csv);
    if(sensorGroup==3){
      podDiagnostics(readPodStatus());
    }else if(sensorGroup==0){
      sectionLabel(28,215,"BNO085  /  SENSOR AXES");
      for(int k=0;k<3;k++)textAt(446+k*144,215,String(char('X'+k)),muted,false,true);
      const char* labels[]={"Acceleration   /   m/s2","Angular rate   /   rad/s","Linear accel   /   m/s2","Gravity   /   m/s2"};
      const float* values[]={cabin.accel,cabin.gyro,cabin.linear,cabin.gravity};
      uint32_t ages[]={cabin.accelAt,cabin.gyroAt,cabin.linearAt,cabin.gravityAt};
      for(int i=0;i<4;i++){
        int y=257+i*52;textAt(28,y,labels[i],muted);
        for(int k=0;k<3;k++)textAt(446+k*144,y,freshSample(ages[i],550)?String(values[i][k],2):"--",white,true,true);
        divider(y+15);
      }
    }else if(sensorGroup==1){
      bool bar=freshSample(pressure.at,1200),lit=freshSample(light.at,1000);
      sectionLabel(28,216,"BMP580  /  BAROMETER");
      dataRow(28,261,"Pressure",bar?String(pressure.hPa,2)+" hPa":"No feed");
      dataRow(409,261,"Chip temp",bar?String(pressure.temperatureC,2)+" C":"No feed");
      dataRow(28,306,"Pressure alt",bar?String(lroundf(pressure.altitudeFt))+" ft":"No feed");
      divider(331);sectionLabel(28,369,"VEML7700  /  AMBIENT LIGHT");
      dataRow(28,414,"ALS output",lit?String(light.counts)+" counts":"No feed");
    }else{
      bool field=freshSample(cabin.fieldAt,500),rot=freshSample(cabin.magAt,500);
      bool magnetic=cabinHeading.source==NorthRef::Magnetic;
      bool estimate=cabinHeading.source==NorthRef::Estimate;
      bool fieldOnly=!magnetic && !estimate && isfinite(localFieldBearing);
      float north=fieldOnly?localFieldBearing:cabinHeading.source==NorthRef::Relative?NAN:cabinHeading.degrees;
      northPointer(north,magnetic?ice:amber,fieldOnly);
      sectionLabel(254,211,"MAGNETIC NORTH");
      if(field)textAt(615,211,String(hypotf(hypotf(cabin.field[0],cabin.field[1]),cabin.field[2]),1)+" uT",muted);
      String northText=isfinite(north)?heading(north)+" M":"No bearing";
      if(estimate)northText+="   /   Estimated";
      if(fieldOnly)northText=plausibleField(cabin.field)?"Uncalibrated   /   F = field":"Field out of range   /   F = field";
      if(cabinHeading.disagreement)northText="Bearings disagree   /   F = field";
      textAt(254,245,northText,magnetic?white:amber,true);
      dataRow(254,278,"XYZ / uT",xyz(cabin.field,cabin.fieldAt,1));
      textAt(254,310,"Field  "+(field?String(cabin.fieldQuality)+"/3":String("--"))+
        "      Rotation  "+(rot?String(cabin.magQuality)+"/3":String("--"))+"      Ribbon  "+cabinHeading.label(),muted);
      const char* edges[]={"+X","+Y","-X","-Y"};
      textAt(254,334,String("Nose ")+edges[mount.edge]+(mount.front?" (set)":" (default)")+
        "     Fused "+(rot && cabin.magHorizontal?heading(cabin.magnetic):String("--"))+
        "     Field "+(isfinite(localFieldBearing)?heading(localFieldBearing):String("--")),muted);
      divider(346);
      textAt(28,373,"Turn through all three axes to calibrate. Compare with magnetic north.",white);
      const char* status=cabin.compassSave==2?"IMU confirmed save":cabin.compassSave<0?"Save failed":cabin.compassSave==1?"Saving...":"Both qualities must reach 2/3.";
      textAt(28,418,cabinHeading.disagreement?"Resolve bearing disagreement before saving.":status,muted);
      settingKey(460,384,314,60,"Save compass calibration",SaveCompass,false,magnetic && field && rot && cabin.fieldQuality>=2 && cabin.compassSave!=1);
    }
  }else if(tab==PodTab){
    PodStatus pod=readPodStatus();
    sectionLabel(28,157,*pod.paired?"PAIRED POD":"NEARBY PODS");
    textAt(548,157,podStorageError?"Storage unavailable":!pod.ready?"Radio starting":*pod.paired?
      (pod.fresh()?"Receiving":pod.incompatible?"Version mismatch":pod.connected?"Waiting for data":"Reconnecting"):"Auto-discovery",
      pod.fresh()?green:muted);
    if(!*pod.paired){
      memcpy(displayedPods,pod.nearby,sizeof(displayedPods));
      if(!pod.count)textAt(28,230,"Searching for a powered sensor pod...",muted);
      for(unsigned i=0;i<pod.count;++i){
        int y=194+75*i;
        textAt(28,y+32,String("Pod   ")+String(displayedPods[i].id).substring(9),white,true);
        textAt(315,y+31,String(displayedPods[i].rssi)+" dBm",muted);
        settingKey(574,y,198,54,"Pair pod",SettingAction(PairFirst+i),true);
        divider(y+64);
      }
      textAt(28,449,"A paired pod reconnects automatically when powered.",muted);
    }else{
      textAt(28,212,String("Pod   ")+pod.paired,white,true);
      divider(233);
      dataRow(28,275,"BMP585",pod.has(GncPod::Pressure)?String(pod.frame.pressurePa*.01f,2)+" hPa":"No feed");
      dataRow(404,275,"Chip temp",pod.has(GncPod::Pressure)?String(pod.frame.temperatureCentiC*.01f,2)+" C":"No feed");
      dataRow(28,332,"Laser range",pod.has(GncPod::Range)?String(pod.frame.rangeDm*.1f,1)+" m":String(laserState(pod)));
      dataRow(404,332,"Airspeed",pod.has(GncPod::Airspeed)?String(pod.frame.airspeedCentiKt*.01f,1)+" kt":"No feed");
      divider(361);
      if(confirmForget)settingKey(360,395,155,56,"Cancel",CancelForget);
      else textAt(28,429,"Automatic reconnect enabled",muted);
      settingKey(530,395,242,56,confirmForget?"Confirm forget":"Forget pod",ForgetPod);
    }
  }else if(tab==EquipmentTab){
    bool bar=freshSample(pressure.at,1200),lit=freshSample(light.at,1000);
    PodStatus pod=readPodStatus();
    sectionLabel(28,155,"SYSTEM");sectionLabel(378,155,"INSTALLATION");sectionLabel(546,155,"STATUS");
    equipmentRow(196,"Cabin attitude",true,pose?"Receiving":"No feed",pose?green:amber);
    equipmentRow(238,"Cabin pressure",true,bar?"Receiving":"No feed",bar?green:amber);
    equipmentRow(280,"Ambient light",true,lit?"Receiving":"No feed",lit?green:amber);
    equipmentRow(322,"GPS navigation",false,"--",muted);
    bool pressureOk=pod.has(GncPod::Pressure);
    equipmentRow(364,"Pod static pressure",true,pressureOk?"Receiving":pod.fresh()?"No sample":"Pod offline",pressureOk?green:amber);
    equipmentRow(406,"Laser range",true,laserState(pod),pod.has(GncPod::Range)?green:amber);
    bool pitot=pod.pitotSeen || pod.has(GncPod::Airspeed);
    equipmentRow(448,"Pitot airspeed",pitot,pitot?pitotState(pod):"--",pitot && pod.fresh() && pod.diag.airCount==4 && !(pod.diag.airBytes[0]>>6)?green:pitot?amber:muted);
  }else{
    sectionLabel(28,159,"DATA SOURCE");
    settingKey(28,178,358,55,"Cabin sensors",UseLive,live);
    settingKey(400,178,374,55,"Simulator",UseSim,!live);
    settingKey(28,258,358,57,paused?"Resume motion":"Pause motion",PauseSim,paused && !live,!live);
    settingKey(400,258,374,57,air?"Air data + GPS on":"Air data + GPS off",MockFeeds,!live && air,!live);
    settingKey(28,330,358,57,"Restart at 650 ft AGL",LowReset,false,!live);
    settingKey(400,330,374,57,"Restart at 5,000 ft AGL",HighReset,false,!live);
    settingKey(28,402,358,55,"Wings level",LevelSim,false,!live);
  }
}
void settingsTap(int x,int y){
  for(unsigned i=0;i<targetCount;i++){
    Target t=targets[i];
    if(x<t.x || x>=t.x+t.w || y<t.y || y>=t.y+t.h)continue;
    targetCount=0;
    if(t.action!=ClearMount)confirmClear=false;
    if(t.action!=ForgetPod)confirmForget=false;
    if(t.action>=TabDisplay && t.action<=TabPod){
      tab=Tab(t.action-TabDisplay);
      if(tab!=AlignmentTab && gesture!=Idle){gesture=Idle;alignmentNote="Nose alignment cancelled.";}
      return;
    }
    switch(t.action){
      case PairFirst:case PairSecond:case PairThird:
        podStorageError=!selectPod(displayedPods[t.action-PairFirst].id);break;
      case ForgetPod:
        if(confirmForget){podStorageError=!selectPod("");confirmForget=false;}
        else confirmForget=true;
        break;
      case CancelForget:break;
      case DoneAction: page=Instrument;if(gesture!=Idle)alignmentNote="Nose alignment cancelled.";gesture=Idle;break;
      case Dimmer: case Brighter:{
        unsigned next=constrain(int(brightness)+(t.action==Dimmer?-10:10),10,100);
        unsigned previous=brightness;brightness=next;
        if(!backlight())brightness=previous;
        else if(prefsReady)prefs.putUChar("brightness",brightness);
        break;}
      case EditBaro:draftBaro=baroSetting;baroReturn=Settings;page=Altimeter;break;
      case LevelMount:if(freshSample(cabin.poseAt,500)){
        mount.level(cabin.rawPose);alignmentNote="Level saved. Relative yaw zeroed.";storeMount();}break;
      case DetectFront:
        if(gesture!=Idle){gesture=Idle;alignmentNote="Nose alignment cancelled.";}
        else if(freshSample(cabin.poseAt,500)){
          startElevation[0]=cabin.pitch;startElevation[1]=lateralElevation();gesture=Raise;alignmentNote="";}
        break;
      case ClearMount:
        if(confirmClear){mount=Mount{};gesture=Idle;confirmClear=false;alignmentNote="Factory sensor axes restored.";storeMount();}
        else confirmClear=true;
        break;
      case GroupImu:case GroupAir:case GroupCompass:case GroupPod:sensorGroup=t.action-GroupImu;break;
      case SaveCompass:requestCompassSave();break;
      case ToggleCsv:csv=!csv;if(csv)Serial.println("CSV,ms,ax,ay,az,gx,gy,gz,mx,my,mz,hPa,ALS");break;
      case UseLive:case UseSim:live=t.action==UseLive;alerts=PanelAlerts{};break;
      case PauseSim:paused=!paused;break;
      case MockFeeds:air=!air;alerts=PanelAlerts{};break;
      case LowReset:case HighReset:flight.reset(t.action==LowReset?650:5000);paused=false;alerts=PanelAlerts{};page=Instrument;break;
      case LevelSim:flight.bank=flight.pitch=0;page=Instrument;break;
      default:break;
    }
    return;
  }
}
