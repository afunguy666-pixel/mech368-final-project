#include "motors.h"
#include "encoders.h"
#include "sensors.h"
#include <Arduino_BMI270_BMM150.h>
#include <stdlib.h>
#include <string.h>

// Same rad/s-to-255-PWM convention as the J4 bench. J3: 8327 x4 edges in 3 hand turns.
float leftCpr = 8327.0f / 3.0f;
constexpr float RIGHT_CPR = 2712.2f;
constexpr uint32_t PERIOD_US = 20000, BASELINE_MS = 1000, COAST_MS = 600;
constexpr float LIMIT = 0.70f * 255;
struct Controller {
  float kp, ki, kd, integral, lastError, derivative;
  uint32_t lastMotion;
  bool first;
  void reset(uint32_t now) {
    integral = lastError = derivative = 0; first = true; lastMotion = now;
  }
  float duty(float target, float measured, float dt) {
    if (target == 0) return 0;
    float sign = target > 0 ? 1 : -1;
    float error = fabsf(target) - sign * measured;
    float slope = first ? 0 : (error - lastError) / dt;
    first = false; lastError = error;
    derivative += dt / (0.05f + dt) * (slope - derivative);
    float pd = kp * error + kd * derivative;
    float next = constrain(integral + ki * error * dt, -LIMIT, LIMIT);
    if (!((pd + next > LIMIT && error > 0) || (pd + next < 0 && error < 0))) integral = next;
    return sign * constrain(pd + integral, 0.0f, LIMIT) / 255;
  }
  bool tracking(float target, float measured, float pwm, uint32_t now) {
    if (target == 0) return true;
    float along = target > 0 ? measured : -measured;
    if (along > 0.1f || fabsf(pwm) < 0.15f) lastMotion = now;
    return along >= -0.5f && now - lastMotion <= 600;
  }
};
Controller left = {20, 150, 0}, right = {25, 150, 0};
struct Row {
  uint32_t ms;
  float tl, wl, tr, wr, pl, pr, yaw, gyroZ;
};
Row rows[400];
size_t rowCount;
bool active = false, driving = false, coasting = false, imuOK, batteryMonitored;
int32_t prevL, prevR;
int32_t driveStartL, driveStartR;
uint32_t startEdgesA, startEdgesB;
uint32_t prevUs, nextUs, startMs, driveMs, coastMs, durationMs, lastGoodBattery;
uint32_t lastYawAdvanceMs;
float lastYawAdvanceDeg;
float targetL, targetR, goalYaw, goalWheel, cutoff, yaw, bias, biasSum, minRate, maxRate;
float biasSquares, firstHalfSum, rateSd, halfDrift, boardVertical;
unsigned firstHalfN;
int leftYawSign = 1;
bool ramped = false, holdHeading = false;
unsigned biasN;
bool yawOK;
char line[64];
size_t length;
bool overflow;

void finish(const char* reason) {
  Motors::disarm();
  active = driving = coasting = false;
  if (!Serial) return;
  Serial.println("ms,targetL,omegaL,targetR,omegaR,dutyL,dutyR,yaw_deg,gz_dps");
  for (size_t i = 0; i < rowCount && Serial; ++i) {
    const Row& r = rows[i];
    Serial.print(r.ms);
    const float fields[] = {r.tl,r.wl,r.tr,r.wr,r.pl,r.pr,r.yaw,r.gyroZ};
    for (float f : fields) { Serial.print(','); Serial.print(f, 4); }
    Serial.println();
  }
  Serial.print("# end "); Serial.print(reason);
  Serial.print(" gyro="); Serial.print(yawOK ? 1 : 0);
  Serial.print(" bias_dps="); Serial.print(bias, 3);
  Serial.print(" span_dps="); Serial.print(maxRate-minRate, 3);
  Serial.print(" sd_dps="); Serial.print(rateSd, 3);
  Serial.print(" half_drift_dps="); Serial.print(halfDrift, 3);
  Serial.print(" z_vertical="); Serial.print(boardVertical, 3);
  uint32_t a,b; Encoders::leftEdges(a,b);
  Serial.print(" LA_edges="); Serial.print(a-startEdgesA);
  Serial.print(" LB_edges="); Serial.println(b-startEdgesB);
}

void startTrial(float l, float r, uint32_t duration, float angle, float lead, float wheelAngle) {
  if (digitalRead(PIN_BTN) == LOW || Sensors::driverFault()) {
    Serial.println("# refused SW2 or FAULT"); return;
  }
  float v = Sensors::batteryVolts();
  batteryMonitored = v > 0.5f;
  if (batteryMonitored && v < 4.0f) { Serial.println("# refused low battery"); return; }
  if (angle != 0 && !imuOK) { Serial.println("# refused no gyro"); return; }
  targetL = l; targetR = r; durationMs = duration; goalYaw = angle; cutoff = lead; goalWheel = wheelAngle;
  yaw = bias = biasSum = 0; minRate = 10000; maxRate = -10000; biasN = 0;
  firstHalfN = 0; firstHalfSum = biasSquares = 0; rateSd = halfDrift = boardVertical = 0;
  yawOK = imuOK;
  rowCount = 0; active = true; coasting = driving = false;
  Encoders::snapshot(prevL, prevR);
  Encoders::leftEdges(startEdgesA,startEdgesB);
  startMs = millis(); prevUs = micros(); nextUs = prevUs + PERIOD_US;
  Serial.println("# accepted");
}

void coast(uint32_t now) {
  Motors::disarm(); driving = false; coasting = true; coastMs = now;
}

void tick() {
  if (!active) return;
  if (!Serial || digitalRead(PIN_BTN) == LOW) { finish("operator-stop"); return; }
  uint32_t us = micros();
  if ((int32_t)(us - nextUs) < 0) return;
  uint32_t elapsedUs = us - prevUs;
  prevUs = us; nextUs += PERIOD_US;
  if ((int32_t)(us - nextUs) >= 0) nextUs = us + PERIOD_US;
  if (elapsedUs > 5 * PERIOD_US) { finish("sampling-delay"); return; }
  uint32_t now = millis();
  float dt = elapsedUs * 1e-6f;
  int32_t l,r; Encoders::snapshot(l,r);
  float wl = (l-prevL) * TWO_PI / (leftCpr*dt);
  float wr = (r-prevR) * TWO_PI / (RIGHT_CPR*dt);
  prevL=l; prevR=r;
  float x,y,z=NAN;
  if (imuOK && IMU.readGyroscope(x,y,z) && isfinite(z)) {
    if (!driving && !coasting) {
      biasSum += z; biasSquares += z*z; ++biasN;
      if (now-startMs <= BASELINE_MS/2) { firstHalfSum += z; ++firstHalfN; }
      minRate=fminf(minRate,z); maxRate=fmaxf(maxRate,z);
    }
    else if (yawOK) yaw += (z-bias)*dt;
  } else yawOK = false;
  if (!driving && !coasting && now-startMs >= BASELINE_MS) {
    if (fabsf(wl)>0.5f || fabsf(wr)>0.5f) { finish("wheels-moving-at-start"); return; }
    if (biasN) bias = biasSum/biasN;
    if (biasN>firstHalfN && firstHalfN) {
      rateSd = sqrtf(fmaxf(0.0f, biasSquares/biasN-bias*bias));
      halfDrift = fabsf(firstHalfSum/firstHalfN-(biasSum-firstHalfSum)/(biasN-firstHalfN));
    }
    float ax,ay,az;
    if (imuOK && IMU.readAcceleration(ax,ay,az)) {
      float norm=sqrtf(ax*ax+ay*ay+az*az);
      if (norm>0.7f && norm<1.3f) boardVertical=fabsf(az)/norm;
    }
    // A stable zero estimate and a near-vertical Z axis are required for body yaw.
    yawOK = yawOK && biasN>=40 && firstHalfN>=18 && biasN-firstHalfN>=18 &&
            rateSd<=3 && halfDrift<=1.5f && fabsf(bias)<5 && boardVertical>=0.97f;
    if ((goalYaw || holdHeading) && !yawOK) { finish("gyro-baseline"); return; }
    if (!targetL && !targetR) {
      coast(now);
    } else {
      if (Sensors::driverFault()) { finish("driver-FAULT-before-arm"); return; }
      if (!Motors::arm()) { finish("latch-did-not-set"); return; }
      driving = true; driveMs = lastGoodBattery = lastYawAdvanceMs = now;
      lastYawAdvanceDeg = 0;
      driveStartL=l; driveStartR=r;
      left.reset(now); right.reset(now);
    }
  }
  float tl=0,tr=0,pl=0,pr=0;
  if (driving) {
    if (Sensors::driverFault()) { finish("driver-FAULT"); return; }
    if (!Sensors::latchSet()) { finish("latch-cleared"); return; }
    if (batteryMonitored && Sensors::batteryVolts() < 4.0f) {
      if (now-lastGoodBattery >= 500) { finish("low-battery"); return; }
    } else lastGoodBattery = now;
    if ((goalYaw || holdHeading) && !yawOK) { finish("gyro-read"); return; }
    float progress = yaw * leftYawSign * (goalYaw>0 ? 1.0f : -1.0f);
    if (goalYaw && progress < -6) { finish("opposite-turn"); return; }
    if (goalYaw && progress > lastYawAdvanceDeg+3) {
      lastYawAdvanceMs=now; lastYawAdvanceDeg=progress;
    }
    if (goalYaw && now-lastYawAdvanceMs>1000) { finish("no-body-turn"); return; }
    // Encoder-only pivot target is the mean absolute wheel travel for opposed wheels.
    // Ground markings calibrate physical body angle separately for left and right.
    float wheelTravel=((r-driveStartR)/RIGHT_CPR-(l-driveStartL)/leftCpr)*PI;
    float remainingWheel=fabsf(goalWheel)-wheelTravel*(goalWheel>0?1.0f:-1.0f);
    if ((goalYaw && progress >= fabsf(goalYaw)-cutoff) ||
        (goalWheel && remainingWheel<=cutoff)) coast(now);
    else if (now-driveMs >= durationMs) {
      if (goalYaw || goalWheel) { finish("turn-timeout"); return; }
      coast(now);
    } else {
      tl=targetL; tr=targetR;
      if (goalYaw) {
        // Slow near the target. Log the coast angle for tuning the cutoff.
        float limit = fmaxf(1.6f, 0.12f*(fabsf(goalYaw)-progress));
        tl=copysignf(fminf(fabsf(tl),limit),tl);
        tr=copysignf(fminf(fabsf(tr),limit),tr);
      }
      if (goalWheel) {
        float limit=fmaxf(1.6f,2.5f*remainingWheel);
        tl=copysignf(fminf(fabsf(tl),limit),tl);
        tr=copysignf(fminf(fabsf(tr),limit),tr);
      }
      if (ramped) {
        float fraction=fminf(1.0f,(now-driveMs+20)/500.0f);
        tl*=fraction; tr*=fraction;
      }
      if (holdHeading) {
        float age=(now-driveMs)*0.001f;
        // Briefly favor the slower-starting J3, then use gyro heading and yaw rate.
        float launch=0.70f*fmaxf(0.0f,1.0f-age/0.75f);
        float trim=launch+leftYawSign*(0.14f*yaw+0.025f*(z-bias));
        float bound=fminf(tl*0.75f,1.5f);
        trim=constrain(trim,-bound,bound);
        tl+=trim; tr-=trim;
      }
      pl=left.duty(tl,wl,dt); pr=right.duty(tr,wr,dt);
      if (!left.tracking(tl,wl,pl,now) || !right.tracking(tr,wr,pr,now)) {
        finish("encoder-stalled-or-reversed"); return;
      }
      Motors::set(pl,pr);
    }
  }
  if (rowCount >= sizeof(rows)/sizeof(rows[0])) { finish("log-full"); return; }
  rows[rowCount++]={now-startMs,tl,wl,tr,wr,pl,pr,yawOK?yaw:NAN,z};
  if (coasting && now-coastMs >= COAST_MS) finish("complete");
}

void command() {
  if (!strcmp(line,"stop")) { if (active) finish("serial-stop"); return; }
  if (active) return;
  holdHeading = false;  // Commands reach this point only while disarmed.
  if (!strcmp(line,"still")) { startTrial(0,0,0,0,0,0); return; }
  if (!strcmp(line,"status")) {
    Serial.print("# status SW2="); Serial.print(digitalRead(PIN_BTN));
    Serial.print(" nFAULT_ADC="); Serial.print(analogRead(PIN_FAULT));
    Serial.print(" LATCHQ_ADC="); Serial.print(analogRead(PIN_MUX_Z));
    Serial.print(" VBAT="); Serial.print(Sensors::batteryVolts(),3);
    Serial.print(" gyro="); Serial.println(imuOK?1:0); return;
  }
  if (!strcmp(line,"h")) {
    Serial.print("# DualWheelBench v1 gyro="); Serial.println(imuOK?1:0);
    Serial.println("# straight SPEED SPEED ms (equal positive targets) | run or ramp LEFT_rad_s RIGHT_rad_s ms | pivot signed_wheel_rad speed coast_lead_rad (+left) | turn signed_gyro_degrees speed cutoff_deg | axis left_yaw_sign | pid Kp Ki Kd (left) | cpr left_counts_per_rev | counts | still | status | stop");
    return;
  }
  if (!strcmp(line,"counts")) {
    int32_t l,r; Encoders::snapshot(l,r);
    uint32_t a,b; Encoders::leftEdges(a,b);
    Serial.print("# counts "); Serial.print(l); Serial.print(' '); Serial.print(r);
    Serial.print(" LA_edges="); Serial.print(a); Serial.print(" LB_edges="); Serial.println(b); return;
  }
  char* save; const char* cmd = strtok_r(line," ",&save);
  if (!cmd) return;
  float v[3]; int n=0;
  for (char* token=strtok_r(nullptr," ",&save);token;token=strtok_r(nullptr," ",&save)) {
    char* end; float value=strtof(token,&end);
    if (n==3 || *end || !isfinite(value)) { Serial.println("# refused argument"); return; }
    v[n++]=value;
  }
  if (!strcmp(cmd,"pid") && n==3 && v[0]>=0 && v[0]<=100 && v[1]>=0 && v[1]<=400 && v[2]>=0 && v[2]<=10) {
    left.kp=v[0]; left.ki=v[1]; left.kd=v[2]; Serial.println("# pid set");
  } else if (!strcmp(cmd,"cpr") && n==1 && v[0]>=100 && v[0]<=10000) {
    leftCpr=v[0]; Serial.println("# cpr set");
  } else if (!strcmp(cmd,"axis") && n==1 && (v[0]==1 || v[0]==-1)) {
    leftYawSign=(int)v[0]; Serial.println("# axis set");
  } else if (!strcmp(cmd,"straight") && n==3 && v[0]==v[1] && v[0]>=1 && v[0]<=4 && v[2]>=500 && v[2]<=4000) {
    holdHeading=true; ramped=true; startTrial(v[0],v[1],v[2],0,0,0);
  } else if ((!strcmp(cmd,"run") || !strcmp(cmd,"ramp")) && n==3 && fabsf(v[0])<=6 && fabsf(v[1])<=6 && (v[0] || v[1]) && v[2]>=200 && v[2]<=4000) {
    ramped=!strcmp(cmd,"ramp");
    startTrial(v[0],v[1],v[2],0,0,0);
  } else if (!strcmp(cmd,"pivot") && n==3 && fabsf(v[0])>=0.5f && fabsf(v[0])<=10 && v[1]>=1.6f && v[1]<=4 && v[2]>=0 && v[2]<=0.3f) {
    ramped=true; float speed=copysignf(v[1],v[0]); startTrial(-speed,speed,6000,0,v[2],v[0]);
  } else if (!strcmp(cmd,"turn") && n==3 && fabsf(v[0])>=15 && fabsf(v[0])<=100 && v[1]>=1.6f && v[1]<=4 && v[2]>=0 && v[2]<=10) {
    ramped=true; float speed=copysignf(v[1],v[0]); startTrial(-speed,speed,6000,v[0],v[2],0);
  } else Serial.println("# refused syntax");
}

void setup() {
  Motors::begin(); Sensors::begin(); Encoders::begin(); Serial.begin(115200);
  imuOK = IMU.begin(BOSCH_ACCELEROMETER_ONLY);
}
void loop() {
  tick();
  if (Serial.available()) {
    char c=Serial.read();
    if (c=='\n' || c=='\r') {
      if (length && !overflow) { line[length]=0; command(); }
      length=0; overflow=false;
    } else if (length<sizeof(line)-1) line[length++]=c;
    else overflow=true;
  }
}
