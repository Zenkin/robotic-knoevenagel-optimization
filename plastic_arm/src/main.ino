
#include <Arduino.h>
#include <ArduinoJson.h>
#include "Config/Config.h"
#include "Robot/Robot.h"

Robot robot;

void setup(){
  Serial.begin(BAUD_RATE);
  while(!Serial){;}
  robot.init();
  Serial.println(F("{\"status\":\"boot\",\"msg\":\"robot ready\"}"));
}

static void handleCommand(const JsonDocument& doc){
  const char* cmd = doc["cmd"] | "";
  if(strcmp(cmd,"home")==0){
    robot.homeAll();
    Serial.println(F("{\"ok\":true,\"cmd\":\"home\"}"));
  } else if(strcmp(cmd,"move")==0){
    float x = doc["x"] | 0.0;
    float y = doc["y"] | 0.0;
    float z = doc["z"] | 0.0;
    bool ok = robot.moveTo(x,y,z);
    Serial.print(F("{\"ok\":")); Serial.print(ok?"true":"false"); Serial.println(F(",\"cmd\":\"move\"}"));
  } else if(strcmp(cmd,"pick")==0){
    int uL = doc["ul"] | 0;
    robot.pick_uL(uL);
    Serial.println(F("{\"ok\":true,\"cmd\":\"pick\"}"));
  } else if(strcmp(cmd,"drop")==0){
    int uL = doc["ul"] | 0;
    robot.drop_uL(uL);
    Serial.println(F("{\"ok\":true,\"cmd\":\"drop\"}"));
  } else {
    Serial.println(F("{\"ok\":false,\"err\":\"unknown cmd\"}"));
  }
}

void loop(){
  // Simple line-based JSON protocol
  if(Serial.available()){
    String line = Serial.readStringUntil('\n');
    if(line.length()>0){
      StaticJsonDocument<256> doc;
      DeserializationError err = deserializeJson(doc, line);
      if(err){
        Serial.println(F("{\"ok\":false,\"err\":\"bad json\"}"));
      } else {
        handleCommand(doc);
      }
    }
  }
}
