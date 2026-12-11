/*
  Симулятор квадрокоптера — Processing (P3D)
  ------------------------------------------
  Фізика: 4 мотори з інерцією, тяга, гравітація, опір повітря, вітер,
          крутні моменти від різниці тяг і реактивний момент гвинтів.
  Керування: каскадні PID-регулятори (кут, швидкість обертання, висота, позиція).
  Введення: клавіатура або Arduino з двома джойстиками (див. arduino/joysticks).

  РЕЖИМИ
    1 — РУЧНИЙ: без стабілізації, стіки напряму задають моменти і газ
    2 — СТАБІЛІЗАЦІЯ: стік нахилу = кут нахилу, стік газу = швидкість підйому
    3 — УТРИМАННЯ ПОЗИЦІЇ: стіки задають швидкість, відпустили — дрон висить на місці

  КЛАВІШІ
    W / S — вгору / вниз (газ)        A / D — поворот вліво / вправо
    Стрілки — нахил: вперед, назад, вліво, вправо
    1 2 3 — режим        V — вітер         C — камера (за дроном / вільна)
    R — скинути          P — пауза         T — стерти слід       N — наступний COM-порт
    [ ] — Kp кута -/+    ; ' — Kd кута -/+
  Працює і в українській розкладці.
*/

import processing.serial.*;

// ================== Параметри дрона (одиниці СІ) ==================
final float MASS = 1.0;                 // кг
final float G = 9.81;                   // м/с²
final float ARM = 0.25;                 // м, від центру до мотора
final float A = ARM / sqrt(2);          // проєкція плеча на осі (X-схема)
final float T_MAX = 5.0;                // Н, максимальна тяга одного мотора
final float K_YAW = 0.02;               // м, реактивний момент гвинта / тяга
final float IXX = 0.02, IYY = 0.03, IZZ = 0.02;   // кг·м², моменти інерції
final float MOTOR_TAU = 0.04;           // с, інерція мотора
final float DRAG_LIN = 0.35;            // лінійний опір повітря
final float DRAG_ROT = 0.6;             // опір обертанню
final float MAX_ANGLE = radians(30);    // максимальний кут нахилу у режимах 2, 3
final float MAX_CLIMB = 3.0;            // м/с
final float MAX_SPEED = 6.0;            // м/с, режим 3
final float MAX_YAW_RATE = 1.8;         // рад/с

final float S = 100;                    // пікселів на 1 метр
final int BAUD = 115200;

// ================== PID-коефіцієнти ==================
float kpAng = 40, kiAng = 4, kdAng = 10;   // кут крену/тангажу
float kpYaw = 5;                            // швидкість рискання
float kpVz = 4, kiVz = 1.5;                 // вертикальна швидкість
float kpPos = 0.8, kpVel = 2.0;             // позиція → швидкість → прискорення

// ================== Стан дрона ==================
PVector pos = new PVector(), vel = new PVector();   // світові координати: X, Y (вгору), Z
float roll, pitch, yaw;                             // φ (навколо Z), θ (навколо X), ψ (навколо Y)
float rollRate, pitchRate, yawRate;
// мотори: 0 — передній правий, 1 — передній лівий, 2 — задній лівий, 3 — задній правий
final float[] MX = { 1, -1, -1,  1};
final float[] MZ = {-1, -1,  1,  1};   // -Z = вперед
final int[] SPIN = { 1, -1,  1, -1};
float[] motor = new float[4], motorCmd = new float[4], propAngle = new float[4];
boolean landed = true, crashed = false;
String crashMsg = "";

int mode = 2;
float manualThrottle = 0;
float iRoll, iPitch, iVz;
float desRoll, desPitch;
PVector holdPos = new PVector();
boolean holdLocked = false;

// ================== Введення ==================
float sThr, sYaw, sPitch, sRoll;          // стіки -1..1
boolean[] held = new boolean[256];
boolean kUp, kDown, kLeft, kRight;
final String LAT = "qwertyuiop[]asdfghjkl;'zxcvbnm";
final String CYR = "йцукенгшщзхїфівапролджєячсмить";

Serial port;
String portName = "—";
int portIdx = -1;
int lastData = -10000;
int[] ard = new int[6];
int prevBtnMode = 0, prevBtnReset = 0;
boolean ardActive = false;

// ================== Світ ==================
boolean windOn = false;
PVector wind = new PVector();
boolean paused = false;
int lastMillis;

boolean chase = true;
float camYaw = 0.6, camPitch = 0.35, camDist = 6;
PVector camEye = null;

ArrayList<PVector> trail = new ArrayList<PVector>();
float[][] buildings;   // x, z, w, d, h, сірий

final int HIST = 300;
float[] hPitch = new float[HIST], hPitchDes = new float[HIST];
float[] hRoll = new float[HIST], hRollDes = new float[HIST];
float[] hAlt = new float[HIST];
int hIdx = 0;

// =====================================================================
void settings() {
  size(1280, 760, P3D);
  smooth(8);
}

void setup() {
  surface.setTitle("Симулятор квадрокоптера — Processing");
  textFont(createFont("SansSerif", 14, true));
  sphereDetail(10);

  randomSeed(7);
  buildings = new float[28][6];
  for (int i = 0; i < buildings.length; i++) {
    float ang = random(TWO_PI), r = random(14, 55);
    buildings[i][0] = cos(ang) * r;
    buildings[i][1] = sin(ang) * r;
    buildings[i][2] = random(2, 7);
    buildings[i][3] = random(2, 7);
    buildings[i][4] = random(3, 18);
    buildings[i][5] = random(120, 200);
  }

  String[] ports = Serial.list();
  println("Доступні порти:");
  printArray(ports);
  if (ports.length > 0) connect(ports.length - 1);

  resetDrone();
  lastMillis = millis();
}

// ================== Серійний порт (Arduino з джойстиками) ==================
void connect(int idx) {
  if (port != null) { port.stop(); port = null; }
  String[] ports = Serial.list();
  if (ports.length == 0) { portName = "портів немає"; return; }
  portIdx = ((idx % ports.length) + ports.length) % ports.length;
  try {
    port = new Serial(this, ports[portIdx], BAUD);
    port.bufferUntil('\n');
    portName = ports[portIdx];
  } catch (Exception e) {
    port = null;
    portName = ports[portIdx] + " (зайнятий / помилка)";
  }
}

void serialEvent(Serial p) {
  String line = p.readStringUntil('\n');
  if (line == null) return;
  String[] parts = split(trim(line), ',');
  if (parts.length != 6) return;
  int[] v = new int[6];
  try {
    for (int i = 0; i < 6; i++) v[i] = Integer.parseInt(parts[i].trim());
  } catch (NumberFormatException e) {
    return;
  }
  arrayCopy(v, ard);
  lastData = millis();
}

// ================== Головний цикл ==================
void draw() {
  int now = millis();
  float frameDt = min((now - lastMillis) / 1000.0, 1.0 / 20);
  lastMillis = now;

  readInput(frameDt);
  if (!paused) {
    updateWind();
    int steps = max(1, ceil(frameDt / 0.004));
    float dt = frameDt / steps;
    for (int i = 0; i < steps; i++) physicsStep(dt);
    for (int i = 0; i < 4; i++) propAngle[i] += SPIN[i] * motor[i] * 60 * frameDt;
    recordHistory();
  }

  background(165, 200, 232);
  setupCamera();
  ambientLight(110, 110, 120);
  directionalLight(200, 195, 180, -0.4, 0.9, -0.3);
  directionalLight(60, 70, 90, 0.5, 0.2, 0.7);

  drawGround();
  drawBuildings();
  drawShadow();
  drawTrail();
  drawDrone();
  drawHUD();
}

// ================== Введення ==================
char norm(char c) {
  c = Character.toLowerCase(c);
  int i = CYR.indexOf(c);
  return i >= 0 ? LAT.charAt(i) : c;
}

boolean down(char c) { return held[c]; }

void readInput(float dt) {
  ardActive = port != null && millis() - lastData < 300;
  if (ardActive) {
    sThr   = ard[0] / 100.0;
    sYaw   = ard[1] / 100.0;
    sPitch = ard[2] / 100.0;
    sRoll  = ard[3] / 100.0;
    if (ard[4] == 1 && prevBtnMode == 0) cycleMode();
    if (ard[5] == 1 && prevBtnReset == 0) resetDrone();
    prevBtnMode = ard[4];
    prevBtnReset = ard[5];
    if (mode == 1) manualThrottle = (sThr + 1) / 2;    // стік газу: низ = 0 %, верх = 100 %
  } else {
    float tThr   = (down('w') ? 1 : 0) - (down('s') ? 1 : 0);
    float tYaw   = (down('d') ? 1 : 0) - (down('a') ? 1 : 0);
    float tPitch = (kUp ? 1 : 0) - (kDown ? 1 : 0);
    float tRoll  = (kRight ? 1 : 0) - (kLeft ? 1 : 0);
    float k = min(1, dt * 8);     // плавний «стік» замість різких натискань
    sThr   = lerp(sThr, tThr, k);
    sYaw   = lerp(sYaw, tYaw, k);
    sPitch = lerp(sPitch, tPitch, k);
    sRoll  = lerp(sRoll, tRoll, k);
    if (mode == 1) manualThrottle = constrain(manualThrottle + tThr * 0.35 * dt, 0, 1);
  }
}

void keyPressed() {
  if (key == CODED) {
    if (keyCode == UP) kUp = true;
    if (keyCode == DOWN) kDown = true;
    if (keyCode == LEFT) kLeft = true;
    if (keyCode == RIGHT) kRight = true;
    return;
  }
  char c = norm(key);
  if (c < 256) held[c] = true;
  switch (c) {
    case '1': setMode(1); break;
    case '2': setMode(2); break;
    case '3': setMode(3); break;
    case 'v': windOn = !windOn; break;
    case 'c': chase = !chase; camEye = null; break;
    case 'r': resetDrone(); break;
    case 'p': paused = !paused; break;
    case 't': trail.clear(); break;
    case 'n': connect(portIdx + 1); break;
    case '[': kpAng = max(5, kpAng - 5); break;
    case ']': kpAng = min(150, kpAng + 5); break;
    case ';': kdAng = max(0, kdAng - 1); break;
    case '\'': kdAng = min(40, kdAng + 1); break;
  }
}

void keyReleased() {
  if (key == CODED) {
    if (keyCode == UP) kUp = false;
    if (keyCode == DOWN) kDown = false;
    if (keyCode == LEFT) kLeft = false;
    if (keyCode == RIGHT) kRight = false;
    return;
  }
  char c = norm(key);
  if (c < 256) held[c] = false;
}

void mouseDragged() {
  chase = false;
  camYaw   -= (mouseX - pmouseX) * 0.01;
  camPitch  = constrain(camPitch + (mouseY - pmouseY) * 0.01, -0.2, 1.45);
}

void mouseWheel(MouseEvent e) {
  camDist = constrain(camDist + e.getCount() * 0.5, 1.5, 40);
}

void cycleMode() { setMode(mode % 3 + 1); }

void setMode(int m) {
  if (m == 1 && mode != 1) {
    // плавний перехід: газ ручного режиму = поточна тяга
    float sum = 0;
    for (float t : motor) sum += t;
    manualThrottle = constrain(sum / (4 * T_MAX), 0, 1);
  }
  mode = m;
  iRoll = iPitch = iVz = 0;
  holdLocked = false;
}

void resetDrone() {
  pos.set(0, 0, 0);
  vel.set(0, 0, 0);
  roll = pitch = yaw = 0;
  rollRate = pitchRate = yawRate = 0;
  for (int i = 0; i < 4; i++) { motor[i] = 0; motorCmd[i] = 0; }
  landed = true;
  crashed = false;
  crashMsg = "";
  manualThrottle = 0;
  iRoll = iPitch = iVz = 0;
  holdLocked = false;
  trail.clear();
  camEye = null;
}

void updateWind() {
  if (!windOn) { wind.set(0, 0, 0); return; }
  float t = millis() / 1000.0;
  float base = 3.0;
  float gust = 3.0 * noise(t * 0.4, 10);
  float dir = 0.8 + 1.2 * (noise(t * 0.05, 20) - 0.5);
  wind.set(cos(dir) * (base + gust), 0.6 * (noise(t * 0.7, 30) - 0.5), sin(dir) * (base + gust));
}

// ================== Фізика і керування ==================
float[][] mul(float[][] a, float[][] b) {
  float[][] r = new float[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      r[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
  return r;
}

// R = Ry(ψ) · Rx(θ) · Rz(φ): з тіла дрона у світ
float[][] rotMatrix() {
  float cy = cos(yaw), sy = sin(yaw);
  float cp = cos(pitch), sp = sin(pitch);
  float cr = cos(roll), sr = sin(roll);
  float[][] ry = {{cy, 0, sy}, {0, 1, 0}, {-sy, 0, cy}};
  float[][] rx = {{1, 0, 0}, {0, cp, -sp}, {0, sp, cp}};
  float[][] rz = {{cr, -sr, 0}, {sr, cr, 0}, {0, 0, 1}};
  return mul(mul(ry, rx), rz);
}

float wrapPi(float a) {
  while (a > PI) a -= TWO_PI;
  while (a < -PI) a += TWO_PI;
  return a;
}

PVector forwardDir() { return new PVector(-sin(yaw), 0, -cos(yaw)); }
PVector rightDir()   { return new PVector(cos(yaw), 0, -sin(yaw)); }

void physicsStep(float dt) {
  // ---------- 1. Регулятор: що хочемо отримати ----------
  float collective = 0, tx = 0, ty = 0, tz = 0;   // загальна тяга і моменти (тангаж, рискання, крен)

  if (crashed) {
    collective = 0;
  } else if (mode == 1) {
    // Без стабілізації: стік = момент. Утримати дрон дуже складно — саме це й показує режим.
    collective = manualThrottle * 4 * T_MAX;
    tx = -IXX * 4 * sPitch;
    tz = -IZZ * 4 * sRoll;
    ty = -IYY * 3 * sYaw;
    desPitch = pitch;
    desRoll = roll;
  } else {
    if (mode == 2) {
      desPitch = -sPitch * MAX_ANGLE;
      desRoll  = -sRoll * MAX_ANGLE;
    } else {
      positionController();
    }

    float ePitch = desPitch - pitch;
    float eRoll  = desRoll - roll;
    if (!landed) {
      iPitch = constrain(iPitch + ePitch * dt, -0.3, 0.3);
      iRoll  = constrain(iRoll + eRoll * dt, -0.3, 0.3);
    }
    tx = IXX * (kpAng * ePitch + kiAng * iPitch - kdAng * pitchRate);
    tz = IZZ * (kpAng * eRoll + kiAng * iRoll - kdAng * rollRate);
    ty = IYY * kpYaw * (-sYaw * MAX_YAW_RATE - yawRate);

    float vzDes = sThr * MAX_CLIMB;
    if (landed && vzDes <= 0.05) {
      collective = 0.3 * MASS * G;        // мотори на холостому ходу
      iVz = iPitch = iRoll = 0;
    } else {
      float e = vzDes - vel.y;
      iVz = constrain(iVz + e * dt, -2, 2);
      float az = kpVz * e + kiVz * iVz;
      float tilt = max(cos(pitch) * cos(roll), 0.5);
      collective = MASS * (G + az) / tilt;
    }
  }

  // ---------- 2. Мікшер: тяга і моменти → 4 мотори ----------
  float u  = collective / 4;
  float px = tx / (4 * A);
  float pz = tz / (4 * A);
  float py = ty / (4 * K_YAW);
  float yawLim = 0.5 * min(u, T_MAX - u);      // рискання має найнижчий пріоритет
  py = constrain(py, -max(yawLim, 0), max(yawLim, 0));
  motorCmd[0] = u + px + pz - py;   // передній правий
  motorCmd[1] = u + px - pz + py;   // передній лівий
  motorCmd[2] = u - px - pz - py;   // задній лівий
  motorCmd[3] = u - px + pz + py;   // задній правий
  float k = min(1, dt / MOTOR_TAU);
  for (int i = 0; i < 4; i++) {
    motorCmd[i] = constrain(motorCmd[i], 0, T_MAX);
    motor[i] += (motorCmd[i] - motor[i]) * k;
  }

  // ---------- 3. Фізика: сили і моменти від справжніх тяг ----------
  float thrust = motor[0] + motor[1] + motor[2] + motor[3];
  float txA = A * (motor[0] + motor[1] - motor[2] - motor[3]);
  float tzA = A * (motor[0] + motor[3] - motor[1] - motor[2]);
  float tyA = K_YAW * (motor[1] + motor[3] - motor[0] - motor[2]);

  pitchRate += (txA / IXX - DRAG_ROT * pitchRate) * dt;
  rollRate  += (tzA / IZZ - DRAG_ROT * rollRate) * dt;
  yawRate   += (tyA / IYY - DRAG_ROT * yawRate) * dt;
  pitch = wrapPi(pitch + pitchRate * dt);
  roll  = wrapPi(roll + rollRate * dt);
  yaw   = wrapPi(yaw + yawRate * dt);

  float[][] R = rotMatrix();
  PVector force = new PVector(R[0][1] * thrust, R[1][1] * thrust, R[2][1] * thrust);
  force.y -= MASS * G;
  PVector rel = PVector.sub(vel, wind);
  force.sub(PVector.mult(rel, DRAG_LIN));
  vel.add(PVector.mult(force, dt / MASS));
  pos.add(PVector.mult(vel, dt));

  // ---------- 4. Земля, посадка, аварія ----------
  if (pos.y <= 0) {
    pos.y = 0;
    if (!landed && !crashed) {
      float impact = -vel.y;
      if (impact > 3.0) crash("Жорстке приземлення: " + nf(impact, 0, 1) + " м/с");
      else if (cos(pitch) * cos(roll) < 0.7) crash("Торкнувся землі з великим нахилом");
    }
    if (vel.y < 0) vel.y = 0;
    landed = true;
    vel.x *= 0.85;
    vel.z *= 0.85;
    if (!crashed) {
      pitch *= 0.8; roll *= 0.8;
      pitchRate = 0; rollRate = 0;
      yawRate *= 0.8;
    }
  } else {
    landed = false;
  }
}

void positionController() {
  PVector fwd = forwardDir(), right = rightDir();
  boolean idle = abs(sPitch) < 0.05 && abs(sRoll) < 0.05;
  PVector vDes;
  if (idle) {
    if (!holdLocked) { holdPos.set(pos.x, 0, pos.z); holdLocked = true; }
    vDes = new PVector(holdPos.x - pos.x, 0, holdPos.z - pos.z);
    vDes.mult(kpPos);
    vDes.limit(3);
  } else {
    holdLocked = false;
    vDes = PVector.add(PVector.mult(fwd, sPitch * MAX_SPEED), PVector.mult(right, sRoll * MAX_SPEED));
  }
  PVector aDes = new PVector(vDes.x - vel.x, 0, vDes.z - vel.z);
  aDes.mult(kpVel);
  aDes.limit(G * tan(MAX_ANGLE));
  desPitch = -atan(aDes.dot(fwd) / G);
  desRoll  = -atan(aDes.dot(right) / G);
}

void crash(String why) {
  crashed = true;
  crashMsg = why;
  roll = (roll >= 0 ? 1 : -1) * radians(75);
  pitch = constrain(pitch, -0.4, 0.4);
  rollRate = pitchRate = yawRate = 0;
}

void recordHistory() {
  hPitch[hIdx] = degrees(pitch);
  hPitchDes[hIdx] = degrees(desPitch);
  hRoll[hIdx] = degrees(roll);
  hRollDes[hIdx] = degrees(desRoll);
  hAlt[hIdx] = pos.y;
  hIdx = (hIdx + 1) % HIST;

  PVector p = new PVector(pos.x * S, -pos.y * S, pos.z * S);
  if (!landed && (trail.isEmpty() || PVector.dist(trail.get(trail.size() - 1), p) > 8)) {
    trail.add(p);
    if (trail.size() > 1500) trail.remove(0);
  }
}

// ================== Камера ==================
void setupCamera() {
  PVector p = new PVector(pos.x * S, -pos.y * S - 0.3 * S, pos.z * S);
  PVector eyeT;
  if (chase) {
    PVector f = forwardDir();
    eyeT = new PVector(p.x - f.x * 3.5 * S, p.y - 1.3 * S, p.z - f.z * 3.5 * S);
  } else {
    float d = camDist * S;
    eyeT = new PVector(p.x + d * cos(camPitch) * sin(camYaw),
                       p.y - d * sin(camPitch),
                       p.z + d * cos(camPitch) * cos(camYaw));
  }
  eyeT.y = min(eyeT.y, -0.2 * S);    // камера не під землею
  if (camEye == null) camEye = eyeT.copy();
  else camEye.lerp(eyeT, chase ? 0.08 : 0.5);
  perspective(PI / 3, (float) width / height, 5, 80000);
  camera(camEye.x, camEye.y, camEye.z, p.x, p.y, p.z, 0, 1, 0);
}

// ================== Сцена ==================
void drawGround() {
  float half = 120 * S;
  noStroke();
  fill(105, 140, 92);
  beginShape(QUADS);
  vertex(-half, 2, -half); vertex(half, 2, -half);
  vertex(half, 2, half);   vertex(-half, 2, half);
  endShape();

  stroke(90, 122, 80);
  strokeWeight(1);
  for (float m = -120; m <= 120; m += 5) {
    line(m * S, 0, -half, m * S, 0, half);
    line(-half, 0, m * S, half, 0, m * S);
  }

  // посадковий майданчик
  noStroke();
  pushMatrix();
  translate(0, -1, 0);
  rotateX(HALF_PI);
  fill(60, 62, 70);
  ellipse(0, 0, 2.0 * S, 2.0 * S);
  fill(240, 200, 60);
  rectMode(CENTER);
  rect(-0.3 * S, 0, 0.12 * S, 0.9 * S);
  rect(0.3 * S, 0, 0.12 * S, 0.9 * S);
  rect(0, 0, 0.6 * S, 0.12 * S);
  rectMode(CORNER);
  popMatrix();
}

void drawBuildings() {
  noStroke();
  for (float[] b : buildings) {
    pushMatrix();
    translate(b[0] * S, -b[4] * S / 2, b[1] * S);
    fill(b[5], b[5], b[5] + 10);
    box(b[2] * S, b[4] * S, b[3] * S);
    popMatrix();
  }
}

void drawShadow() {
  float alt = pos.y;
  float size = (0.7 + alt * 0.05) * S;
  float a = constrain(120 - alt * 6, 15, 120);
  pushMatrix();
  translate(pos.x * S, -2, pos.z * S);
  rotateX(HALF_PI);
  noStroke();
  fill(0, a);
  ellipse(0, 0, size, size);
  popMatrix();
}

void drawTrail() {
  strokeWeight(2);
  for (int i = 1; i < trail.size(); i++) {
    stroke(255, 120, 40, map(i, 0, trail.size(), 20, 220));
    PVector a = trail.get(i - 1), b = trail.get(i);
    line(a.x, a.y, a.z, b.x, b.y, b.z);
  }
}

void drawDrone() {
  float[][] R = rotMatrix();
  pushMatrix();
  translate(pos.x * S, -pos.y * S - 0.06 * S, pos.z * S);
  // перетворення з фізичних осей (Y вгору) в осі Processing (Y вниз)
  applyMatrix( R[0][0], -R[0][1],  R[0][2], 0,
              -R[1][0],  R[1][1], -R[1][2], 0,
               R[2][0], -R[2][1],  R[2][2], 0,
               0, 0, 0, 1);
  noStroke();

  // корпус
  fill(45, 48, 56);
  box(0.16 * S, 0.05 * S, 0.2 * S);
  fill(240, 140, 40);
  pushMatrix(); translate(0, -0.035 * S, -0.03 * S); box(0.1 * S, 0.02 * S, 0.1 * S); popMatrix();
  // камера спереду
  fill(20);
  pushMatrix(); translate(0, 0.01 * S, -0.11 * S); box(0.04 * S, 0.035 * S, 0.03 * S); popMatrix();

  // промені
  fill(60, 63, 72);
  pushMatrix(); rotateY(PI / 4);  box(2 * ARM * S, 0.02 * S, 0.025 * S); popMatrix();
  pushMatrix(); rotateY(-PI / 4); box(2 * ARM * S, 0.02 * S, 0.025 * S); popMatrix();

  for (int i = 0; i < 4; i++) {
    pushMatrix();
    translate(MX[i] * A * S, 0, MZ[i] * A * S);
    fill(30);
    pushMatrix(); translate(0, -0.025 * S, 0); box(0.045 * S, 0.04 * S, 0.045 * S); popMatrix();
    boolean front = MZ[i] < 0;
    // світлодіод: спереду червоний, ззаду зелений
    fill(front ? color(255, 40, 40) : color(40, 255, 80));
    pushMatrix(); translate(0, 0.01 * S, 0); sphere(0.012 * S); popMatrix();

    // гвинт
    translate(0, -0.05 * S, 0);
    float spin = motor[i] / T_MAX;
    fill(front ? color(230, 90, 40, 200) : color(200, 200, 210, 200));
    pushMatrix();
    rotateY(propAngle[i]);
    box(0.24 * S, 0.004 * S, 0.022 * S);
    popMatrix();
    if (spin > 0.05) {
      pushMatrix();
      rotateX(HALF_PI);
      fill(front ? color(230, 90, 40, 40 + spin * 40) : color(220, 220, 230, 40 + spin * 40));
      ellipse(0, 0, 0.24 * S, 0.24 * S);
      popMatrix();
    }
    popMatrix();
  }
  popMatrix();
}

// ================== Інтерфейс ==================
void drawHUD() {
  hint(DISABLE_DEPTH_TEST);
  camera();
  perspective();
  noLights();
  textAlign(LEFT, BASELINE);

  // ---- ліва панель телеметрії ----
  noStroke();
  fill(0, 160);
  rect(12, 12, 330, 452, 8);
  fill(255);
  textSize(18);
  text("Квадрокоптер", 26, 40);
  textSize(14);

  String[] modeNames = {"", "1 — РУЧНИЙ (без стабілізації)", "2 — СТАБІЛІЗАЦІЯ", "3 — УТРИМАННЯ ПОЗИЦІЇ"};
  fill(mode == 1 ? color(255, 120, 90) : mode == 2 ? color(255, 210, 90) : color(120, 220, 130));
  text("Режим: " + modeNames[mode], 26, 64);

  fill(ardActive ? color(120, 220, 130) : color(180));
  text(ardActive ? "Керування: Arduino (" + portName + ")" : "Керування: клавіатура   порт: " + portName, 26, 84);

  float hSpeed = sqrt(vel.x * vel.x + vel.z * vel.z);
  float heading = (360 - degrees(yaw) % 360 + 360) % 360;
  float dist = sqrt(pos.x * pos.x + pos.z * pos.z);
  int y = 114;
  fill(230);
  text("Висота:", 26, y);                  text(nf(pos.y, 0, 2) + " м", 190, y); y += 20;
  text("Вертикальна швидкість:", 26, y);   text(nf(vel.y, 0, 2) + " м/с", 190, y); y += 20;
  text("Горизонтальна швидкість:", 26, y); text(nf(hSpeed, 0, 2) + " м/с", 190, y); y += 20;
  text("Курс:", 26, y);                    text(nf(heading, 0, 0) + "°", 190, y); y += 20;
  text("Відстань від старту:", 26, y);     text(nf(dist, 0, 1) + " м", 190, y); y += 20;
  text("Крен / тангаж:", 26, y);
  text(nf(degrees(roll), 0, 1) + "° / " + nf(degrees(pitch), 0, 1) + "°", 190, y); y += 20;
  if (mode == 1) {
    fill(255, 200, 120);
    text("Газ:", 26, y); text(nf(manualThrottle * 100, 0, 0) + " %  (висіння ≈ 49 %)", 190, y);
  }
  y += 20;
  fill(windOn ? color(140, 200, 255) : color(150));
  text("Вітер:", 26, y);
  text(windOn ? nf(sqrt(wind.x * wind.x + wind.z * wind.z), 0, 1) + " м/с (V — вимкнути)" : "вимкнено (V — увімкнути)", 190, y);
  y += 28;

  fill(255, 210, 90);
  text("PID кута:  Kp " + nf(kpAng, 0, 0) + "   Ki " + nf(kiAng, 0, 0) + "   Kd " + nf(kdAng, 0, 0), 26, y); y += 18;
  float zeta = kdAng / (2 * sqrt(kpAng));
  fill(170);
  text("демпфування ζ = " + nf(zeta, 0, 2) +
       (zeta < 0.4 ? "  (коливання)" : zeta > 1.3 ? "  (повільно)" : "  (добре)"), 26, y);
  y += 28;

  // мотори
  String[] mNames = {"ПП", "ЛП", "ЛЗ", "ПЗ"};
  fill(230);
  text("Мотори (тяга, Н)", 26, y); y += 10;
  for (int i = 0; i < 4; i++) {
    float bx = 26 + i * 76, by = y + 10, bh = 70;
    fill(55);
    rect(bx, by, 50, bh, 4);
    float f = motor[i] / T_MAX;
    fill(lerpColor(color(90, 200, 120), color(255, 90, 60), f));
    rect(bx, by + bh * (1 - f), 50, bh * f, 4);
    fill(230);
    textAlign(CENTER);
    text(mNames[i], bx + 25, by + bh + 16);
    text(nf(motor[i], 0, 1), bx + 25, by - 2 + 0);
    textAlign(LEFT);
  }

  // ---- графіки праворуч ----
  float gx = width - 372, gy = 12;
  fill(0, 160);
  rect(gx, gy, 360, 300, 8);
  drawChart(gx + 12, gy + 26, 336, 76, hPitch, hPitchDes, 40, "Тангаж, ° (жовтий — заданий)");
  drawChart(gx + 12, gy + 124, 336, 76, hRoll, hRollDes, 40, "Крен, ° (жовтий — заданий)");
  drawChart(gx + 12, gy + 222, 336, 66, hAlt, null, -1, "Висота, м");

  // ---- повідомлення ----
  textAlign(CENTER, CENTER);
  if (crashed) {
    fill(0, 170);
    rect(width / 2 - 260, height / 2 - 50, 520, 100, 10);
    fill(255, 90, 80);
    textSize(30);
    text("АВАРІЯ", width / 2, height / 2 - 18);
    textSize(15);
    fill(255);
    text(crashMsg + "   ·   R — почати знову", width / 2, height / 2 + 20);
  } else if (paused) {
    fill(255);
    textSize(28);
    text("ПАУЗА", width / 2, 60);
  } else if (landed && pos.mag() < 0.5 && trail.isEmpty()) {
    fill(0, 140);
    rect(width / 2 - 230, 30, 460, 40, 8);
    fill(255);
    textSize(15);
    text(mode == 1 ? "Тримайте W, доки газ не перевищить 50 %" : "Натисніть і тримайте W, щоб злетіти", width / 2, 50);
  }

  textAlign(LEFT, BASELINE);
  textSize(13);
  fill(0, 140);
  rect(0, height - 30, width, 30);
  fill(235);
  text("W/S газ   A/D поворот   стрілки — нахил   1/2/3 режим   V вітер   C камера (миша — обертати)   R скинути   P пауза   T слід   N порт   [ ] Kp   ; ' Kd",
       12, height - 10);

  hint(ENABLE_DEPTH_TEST);
}

void drawChart(float x, float y, float w, float h, float[] a, float[] b, float range, String label) {
  fill(200);
  textSize(12);
  text(label, x, y - 6);
  fill(30, 32, 40);
  rect(x, y, w, h);

  float lo, hi;
  if (range > 0) { lo = -range; hi = range; }
  else {
    lo = 0; hi = 5;
    for (float v : a) hi = max(hi, v * 1.1);
  }
  stroke(70);
  float zy = map(0, lo, hi, y + h, y);
  line(x, zy, x + w, zy);

  noFill();
  strokeWeight(1.5);
  if (b != null) {
    stroke(255, 210, 90);
    beginShape();
    for (int i = 0; i < HIST; i++) {
      float v = constrain(b[(hIdx + i) % HIST], lo, hi);
      vertex(x + w * i / (HIST - 1), map(v, lo, hi, y + h, y));
    }
    endShape();
  }
  stroke(120, 200, 255);
  beginShape();
  for (int i = 0; i < HIST; i++) {
    float v = constrain(a[(hIdx + i) % HIST], lo, hi);
    vertex(x + w * i / (HIST - 1), map(v, lo, hi, y + h, y));
  }
  endShape();
  noStroke();
  strokeWeight(1);
  fill(150);
  textSize(10);
  text(nf(hi, 0, 0), x + w - 24, y + 11);
  text(nf(lo, 0, 0), x + w - 24, y + h - 3);
}

void exit() {
  if (port != null) port.stop();
  super.exit();
}
