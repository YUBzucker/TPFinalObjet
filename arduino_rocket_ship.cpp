/*
  Simulateur d'atterrissage 2D pour ESP32 (Arduino).

  Branchement :
  - MPU6050 : VCC -> 3V3, GND -> GND, SDA -> GPIO 21, SCL -> GPIO 22.
    L'axe X du module doit suivre l'axe de pivotement gauche/droite voulu.
  - LCD GJD 1602IIC (5 V) : VCC -> 5V/VIN, GND -> GND commun.
    Faire passer SDA/SCL du LCD par un convertisseur I2C bidirectionnel 3.3/5 V;
    le côté 3.3 V rejoint GPIO 21/22 et le MPU6050. Ne pas relier SDA/SCL 5 V
    directement à l'ESP32. Les 10 kΩ sont des résistances de tirage vers 3.3 V,
    pas des résistances en série; ne les ajouter que si les modules n'en ont pas.
  - Afficheur 3461BS-1 : segments A,B,C,D,E,F,G,DP (broches 11,7,4,2,1,10,5,3)
    vers GPIO 4,13,14,16,17,18,19,23, chacun avec une résistance 1 kohm.
    DIG1..DIG4 (broches 12,9,8,6) vers GPIO 26,27,32,33; ajouter 10k de
    chaque DIG vers GND. Masse commune. Afficheur multiplexé, altitude en mètres.
  - Bouton des propulseurs : entre GPIO 25 et GND (entrée INPUT_PULLUP).
    Pour un bouton tactile à 4 pattes, prenez une patte de chaque côté opposé;
    les deux pattes du même côté sont déjà reliées ensemble.
  - Tableau de bord graphique : connectez téléphone/ordinateur au Wi-Fi
    ESP32-Rocket (mot de passe rocket1234), puis ouvrez http://192.168.4.1.
  - Réglages texte optionnels : Moniteur série, 115200 bauds.
    Le LCD utilise LiquidCrystal_I2C (bibliothèque de Frank de Brabander).

  Le roulis vient de l'accéléromètre MPU6050 avec atan2(accY, accZ), comme dans
  l'exemple. À chaque lancement, tenez la commande immobile dans sa position
  neutre de pilotage : cette position devient le zéro d'angle relatif.
  Commandes avant le lancement :
    gravite=1.62
    montee=8
    descente=8
    lateral=8
    carburant=100
    altitude=120
    seuil=2
    freinage=0.4
    poussee=5
    consommation=2
    limite_x=500
    limite_y=500
    start
  En vol, pilotez avec le bouton des propulseurs et le tableau de bord physique.
  La mission se termine au contact du sol ou au franchissement d'une limite.
  Les vitesses sont en m/s, les accélérations en m/s², l'altitude et les
  limites en mètres. Le carburant est une quantité arbitraire consommée
  au débit configuré par seconde.
*/

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "rocket_dashboard.h"

namespace {

constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t THRUSTER_BUTTON_PIN = 25;
constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;
constexpr char WIFI_SSID[] = "ESP32-Rocket";
constexpr char WIFI_PASSWORD[] = "rocket1234";
constexpr uint8_t LCD_COLUMNS = 16;
constexpr uint8_t LCD_ROWS = 2;
// Adresse I2C du backpack LCD.
constexpr uint8_t LCD_I2C_ADDRESS = 0x3F;
// Bare 3461BS-1: segments are active LOW; direct common-anode digit selects are HIGH.
constexpr uint8_t HEIGHT_SEGMENT_PINS[8] = {4, 13, 14, 16, 17, 18, 19, 23};
constexpr uint8_t HEIGHT_DIGIT_PINS[4] = {26, 27, 32, 33};

constexpr uint32_t PHYSICS_STEP_US = 20000;   // 50 mises à jour/s
constexpr uint32_t ATTITUDE_STEP_US = 10000;  // 100 lectures/s
constexpr uint32_t DASHBOARD_STEP_MS = 250;   // 4 rafraîchissements/s
constexpr float DEG_TO_RAD_F = 0.01745329252f;
constexpr float RAD_TO_DEG_F = 57.29577951f;
constexpr float MAX_TILT_DEG = 70.0f;
constexpr uint8_t BUTTON_PRESSED_LEVEL = LOW;

struct MissionConfig {
  float gravity = 1.62f;
  float maxAscentSpeed = 8.0f;
  float maxDescentSpeed = 8.0f;
  float maxLateralSpeed = 8.0f;
  float fuel = 100.0f;
  float startAltitude = 120.0f;
  float landingSpeedLimit = 2.0f;
  float lateralBraking = 0.4f;
  float thrustAcceleration = 5.0f;
  float fuelUsePerSecond = 2.0f;
  float horizontalLimit = 500.0f;
  float verticalLimit = 500.0f;
};

struct ShipState {
  float x = 0.0f;
  float y = 0.0f;
  float vx = 0.0f;
  float vy = 0.0f;
  float fuel = 0.0f;
  float targetX = 0.0f;
};

struct AccelVector {
  float x;
  float y;
  float z;
};

enum class MissionOutcome : uint8_t {
  None,
  InProgress,
  Success,
  Failure,
  Abandoned
};

struct MissionRecord {
  uint32_t number = 0;
  MissionOutcome outcome = MissionOutcome::None;
  float targetX = 0.0f;
  float finalX = 0.0f;
  float score = 0.0f;
  uint32_t elapsedMs = 0;
  MissionConfig settings;
};

struct FlightPoint {
  float x;
  float y;
};

constexpr uint8_t MAX_MISSION_HISTORY = 10;
constexpr uint16_t MAX_TRAJECTORY_POINTS = 512;
constexpr uint32_t TRAJECTORY_SAMPLE_MS = 200;

MissionConfig config;
ShipState ship;
WebServer server(80);
LiquidCrystal_I2C physicalLcd(LCD_I2C_ADDRESS, LCD_COLUMNS, LCD_ROWS);
bool sensorReady = false;
bool missionActive = false;
bool hasMission = false;
bool physicalLcdReady = false;
bool buttonPressed = false;
int buttonRawLevel = HIGH;
String lastResult = "En attente du lancement";
MissionOutcome currentOutcome = MissionOutcome::None;
MissionConfig activeConfig;
MissionRecord missionHistory[MAX_MISSION_HISTORY];
FlightPoint missionTrajectory[MAX_TRAJECTORY_POINTS];
uint16_t missionTrajectoryCount = 0;
uint32_t lastTrajectorySampleMs = 0;
uint8_t missionHistoryCount = 0;
uint32_t missionHistoryRevision = 0;
uint32_t missionId = 0;
uint32_t missionStartedAtMs = 0;
uint32_t missionElapsedMs = 0;
uint32_t lastPhysicalLcdMs = 0;
uint8_t heightDigitIndex = 0;
uint32_t lastHeightDisplayUs = 0;
uint32_t physicalLcdBootMessageAtMs = 0;
float rollDegrees = 0.0f;
float rollZeroDegrees = 0.0f;
uint32_t lastAttitudeUs = 0;
uint32_t lastPhysicsUs = 0;
uint32_t lastDashboardMs = 0;
String serialLine;

bool writeMpuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readMpuRegisters(uint8_t firstRegister, uint8_t *destination, uint8_t length) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(firstRegister);
  if (Wire.endTransmission(false) != 0) return false;

  const uint8_t received = Wire.requestFrom(MPU_ADDR, length,
                                            static_cast<uint8_t>(true));
  if (received != length) {
    while (Wire.available()) Wire.read();
    return false;
  }

  for (uint8_t i = 0; i < length; ++i) destination[i] = Wire.read();
  return true;
}

bool readAccelVector(AccelVector &acceleration) {
  uint8_t bytes[6];
  // Lit ACCEL_X/Y/Z à partir de 0x3B, exactement comme l'exemple fourni.
  if (!readMpuRegisters(0x3B, bytes, sizeof(bytes))) return false;
  const int16_t rawAccX = static_cast<int16_t>((bytes[0] << 8) | bytes[1]);
  const int16_t rawAccY = static_cast<int16_t>((bytes[2] << 8) | bytes[3]);
  const int16_t rawAccZ = static_cast<int16_t>((bytes[4] << 8) | bytes[5]);
  acceleration.x = rawAccX / 16384.0f;
  acceleration.y = rawAccY / 16384.0f;
  acceleration.z = rawAccZ / 16384.0f;
  return true;
}

float rollFromAcceleration(const AccelVector &acceleration) {
  return atan2f(acceleration.y, acceleration.z) * RAD_TO_DEG_F;
}

bool initializeMpu() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  // Le PCF8574 du LCD 1602IIC partage le bus et fonctionne à 100 kHz.
  Wire.setClock(100000);
  delay(100);

  // Réveil, filtre passe-bas et accéléromètre ±2g.
  if (!writeMpuRegister(0x6B, 0x00)) return false;
  delay(100);
  if (!writeMpuRegister(0x1A, 0x03)) return false;
  if (!writeMpuRegister(0x1C, 0x00)) return false;
  // PWR_MGMT_2 : mise en veille des trois axes gyro, inutilisés par l'exemple.
  if (!writeMpuRegister(0x6C, 0x07)) return false;

  AccelVector acceleration;
  return readAccelVector(acceleration);
}

void calibrateMpu() {
  Serial.println(F("Lecture MPU6050 : gardez le module immobile..."));
  constexpr uint16_t SAMPLE_COUNT = 300;
  double angleTotal = 0.0;
  uint16_t validSamples = 0;

  for (uint16_t i = 0; i < SAMPLE_COUNT; ++i) {
    AccelVector acceleration;
    if (readAccelVector(acceleration)) {
      angleTotal += rollFromAcceleration(acceleration);
      ++validSamples;
    }
    delay(5);
  }

  if (validSamples == 0) {
    sensorReady = false;
    Serial.println(F("Erreur : lecture du MPU6050 impossible."));
    return;
  }

  rollZeroDegrees = static_cast<float>(angleTotal / validSamples);
  rollDegrees = 0.0f;
  lastAttitudeUs = micros();
  Serial.println(F("MPU6050 prêt; le roulis est calculé avec atan2(accY, accZ)."));
}

bool captureControllerNeutral() {
  Serial.println(F("Placez la commande en position neutre verticale et gardez-la immobile..."));
  constexpr uint16_t SAMPLE_COUNT = 80;
  double angleTotal = 0.0;
  uint16_t validSamples = 0;

  for (uint16_t i = 0; i < SAMPLE_COUNT; ++i) {
    AccelVector acceleration;
    if (readAccelVector(acceleration)) {
      angleTotal += rollFromAcceleration(acceleration);
      ++validSamples;
    }
    delay(5);
  }

  if (validSamples < SAMPLE_COUNT * 3 / 4) {
    Serial.println(F("Étalonnage de la position neutre impossible : lecture MPU6050 instable."));
    return false;
  }

  rollZeroDegrees = static_cast<float>(angleTotal / validSamples);
  rollDegrees = 0.0f;
  lastAttitudeUs = micros();
  Serial.println(F("Zéro d'angle capturé. Le roulis relatif suit atan2(accY, accZ)."));
  return true;
}

void updateAttitude(uint32_t nowUs) {
  if (!sensorReady || static_cast<uint32_t>(nowUs - lastAttitudeUs) < ATTITUDE_STEP_US) {
    return;
  }

  lastAttitudeUs = nowUs;

  AccelVector acceleration;
  if (!readAccelVector(acceleration)) return;
  float angleDifference = rollFromAcceleration(acceleration) - rollZeroDegrees;
  if (angleDifference > 180.0f) angleDifference -= 360.0f;
  else if (angleDifference < -180.0f) angleDifference += 360.0f;
  rollDegrees = angleDifference;
  rollDegrees = constrain(rollDegrees, -MAX_TILT_DEG, MAX_TILT_DEG);
}

void writePhysicalLine(uint8_t row, const char *text) {
  physicalLcd.setCursor(0, row);
  bool padding = false;
  for (uint8_t column = 0; column < LCD_COLUMNS; ++column) {
    char character = padding ? ' ' : text[column];
    if (character == '\0') {
      padding = true;
      character = ' ';
    }
    // write() emits one LCD character; print(uint8_t) would print its number.
    physicalLcd.write(static_cast<uint8_t>(character));
  }
}

void initializeHeightDisplay() {
  for (uint8_t i = 0; i < 4; ++i) {
    digitalWrite(HEIGHT_DIGIT_PINS[i], LOW);
    pinMode(HEIGHT_DIGIT_PINS[i], OUTPUT);
  }
  for (uint8_t i = 0; i < 8; ++i) {
    digitalWrite(HEIGHT_SEGMENT_PINS[i], HIGH);
    pinMode(HEIGHT_SEGMENT_PINS[i], OUTPUT);
  }
}

void updateHeightDisplay(uint32_t nowUs) {
  if (static_cast<uint32_t>(nowUs - lastHeightDisplayUs) < 1000) return;
  lastHeightDisplayUs = nowUs;

  // Common-anode digit: select one digit HIGH; segment pins sink current when LOW.
  // Height is shown in whole metres.
  static const uint8_t DIGIT_MASKS[10] = {
      0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
  for (uint8_t i = 0; i < 4; ++i) digitalWrite(HEIGHT_DIGIT_PINS[i], LOW);

  float shownHeight = missionActive || hasMission ? ship.y : config.startAltitude;
  uint16_t height = static_cast<uint16_t>(constrain(lroundf(fmaxf(0.0f, shownHeight)), 0L, 9999L));
  uint8_t digits[4] = {
      static_cast<uint8_t>((height / 1000) % 10),
      static_cast<uint8_t>((height / 100) % 10),
      static_cast<uint8_t>((height / 10) % 10),
      static_cast<uint8_t>(height % 10)};
  uint8_t digit = heightDigitIndex;
  uint8_t mask = (height < 1000 && digit == 0) ? 0 : DIGIT_MASKS[digits[digit]];
  for (uint8_t segment = 0; segment < 8; ++segment) {
    const bool illuminated = segment < 7 && (mask & (1U << segment));
    digitalWrite(HEIGHT_SEGMENT_PINS[segment], illuminated ? LOW : HIGH);
  }
  digitalWrite(HEIGHT_DIGIT_PINS[digit], HIGH);
  heightDigitIndex = (heightDigitIndex + 1) % 4;
}

void formatTinySigned(char *out, float value) {
  out[0] = value < 0.0f ? '-' : '+';
  if (!isfinite(value) || fabsf(value) >= 9.5f) out[1] = '!';
  else out[1] = static_cast<char>('0' + static_cast<int>(floorf(fabsf(value) + 0.5f)));
  out[2] = '\0';
}

void drawRocketMap(float x, float y, float targetX, float xLimit, float yLimit) {
  uint8_t filled[8], targetGlyph[8], rocketGlyph[8], overlapGlyph[8];
  for (uint8_t row = 0; row < 8; ++row) {
    filled[row] = 0x1F;
    targetGlyph[row] = 0x1F;
    rocketGlyph[row] = 0x1F;
    overlapGlyph[row] = 0x1F;
  }
  const float safeXLimit = fmaxf(1.0f, xLimit);
  const float halfView = safeXLimit / 1.875f;  // 1.5x zoom plus another 25%.
  const float viewLeft = x - halfView;
  constexpr int MAP_PIXEL_COLUMNS = LCD_COLUMNS * 5;
  // Shift the rocket marker one pixel right so its left-tilt pixel stays visible.
  const int rocketPixelX = constrain(static_cast<int>(
      ((x - viewLeft) * (MAP_PIXEL_COLUMNS - 1) / (2.0f * halfView)) + 0.5f) + 1,
      0, MAP_PIXEL_COLUMNS - 1);
  // If the target is outside the zoomed view, clamp its marker to the nearest edge.
  const int targetPixelX = constrain(static_cast<int>(
      ((targetX - viewLeft) * (MAP_PIXEL_COLUMNS - 1) / (2.0f * halfView)) + 0.5f),
      0, MAP_PIXEL_COLUMNS - 1);
  const int rocketColumn = rocketPixelX / 5;
  const int rocketLocalX = rocketPixelX % 5;
  const int targetColumn = targetPixelX / 5;
  const int targetLocalX = targetPixelX % 5;
  const float safeYLimit = fmaxf(1.0f, yLimit);
  const int rocketLocalY = constrain(7 - static_cast<int>(y * 7.0f / safeYLimit), 0, 7);
  const int targetLocalY = 7;  // The target is on the ground at y=0.

  // All pixels are lit; dark pixels cut out the target dot and rocket marker.
  targetGlyph[targetLocalY] &= static_cast<uint8_t>(~(1U << (4 - targetLocalX)));
  overlapGlyph[targetLocalY] &= static_cast<uint8_t>(~(1U << (4 - targetLocalX)));
  rocketGlyph[rocketLocalY] &= static_cast<uint8_t>(~(1U << (4 - rocketLocalX)));
  overlapGlyph[rocketLocalY] &= static_cast<uint8_t>(~(1U << (4 - rocketLocalX)));
  const int dx = rollDegrees > 12.0f ? 1 : rollDegrees < -12.0f ? -1 : 0;
  const int noseX = constrain(rocketLocalX + dx, 0, 4);
  const int noseY = constrain(rocketLocalY - 1, 0, 7);
  rocketGlyph[noseY] &= static_cast<uint8_t>(~(1U << (4 - noseX)));
  overlapGlyph[noseY] &= static_cast<uint8_t>(~(1U << (4 - noseX)));

  physicalLcd.createChar(0, filled);
  physicalLcd.createChar(1, targetGlyph);
  physicalLcd.createChar(2, rocketGlyph);
  physicalLcd.createChar(3, overlapGlyph);
  physicalLcd.setCursor(0, 1);
  for (uint8_t column = 0; column < LCD_COLUMNS; ++column) {
    uint8_t glyph = 0;
    const bool atTarget = column == targetColumn;
    const bool atRocket = column == rocketColumn;
    if (atTarget && atRocket) glyph = 3;
    else if (atTarget) glyph = 1;
    else if (atRocket) glyph = 2;
    physicalLcd.write(glyph);
  }
}

void initializePhysicalDashboard() {
  Wire.beginTransmission(LCD_I2C_ADDRESS);
  physicalLcdReady = Wire.endTransmission() == 0;
  if (!physicalLcdReady) {
    Serial.printf("LCD GJD 1602IIC absent à 0x%02X. Essayez 0x3F si le scan la trouve.\n",
                  LCD_I2C_ADDRESS);
    return;
  }
  physicalLcd.init();
  physicalLcd.backlight();
  physicalLcd.clear();
  Serial.printf("LCD GJD 1602IIC détecté à l'adresse 0x%02X.\n", LCD_I2C_ADDRESS);
  physicalLcdBootMessageAtMs = millis();
  writePhysicalLine(0, "F=FUEL X/Y=SPEED");
  writePhysicalLine(1, "G=DS S=SPD B=EDG");
}

void updatePhysicalDashboard(uint32_t nowMs) {
  if (!physicalLcdReady || nowMs - physicalLcdBootMessageAtMs < 2500 ||
      nowMs - lastPhysicalLcdMs < 250) return;
  lastPhysicalLcdMs = nowMs;

  char line1[17] = {};
  char line2[17] = {};
  if (!sensorReady) {
    snprintf(line1, sizeof(line1), "SENSOR ERROR");
    snprintf(line2, sizeof(line2), "CHECK MPU6050");
  } else if (missionActive) {
    const float xMargin = fmaxf(10.0f, activeConfig.horizontalLimit * 0.10f);
    const float yMargin = fmaxf(10.0f, activeConfig.verticalLimit * 0.10f);
    const float horizontalEdge = fmaxf(0.0f, activeConfig.horizontalLimit - fabsf(ship.x));
    const float verticalEdge = fmaxf(0.0f, activeConfig.verticalLimit - ship.y);
    const bool nearBoundary = horizontalEdge <= xMargin || verticalEdge <= yMargin;
    const bool dangerousApproach = ship.y <= fmaxf(5.0f, activeConfig.startAltitude * 0.15f) &&
                                   ship.vy < -activeConfig.landingSpeedLimit;
    const bool highSpeed =
        fabsf(ship.vx) >= activeConfig.maxLateralSpeed * 0.80f ||
        (ship.vy < 0.0f && fabsf(ship.vy) >= activeConfig.maxDescentSpeed * 0.80f) ||
        (ship.vy > 0.0f && ship.vy >= activeConfig.maxAscentSpeed * 0.80f);
    const char alertCode = nearBoundary ? 'B' : dangerousApproach ? 'G' : highSpeed ? 'S' : '-';
    float alertValue = 0.0f;
    if (alertCode == 'G') {
      alertValue = fabsf(ship.vy);
    } else if (alertCode == 'S') {
      alertValue = fmaxf(fabsf(ship.vx), fabsf(ship.vy));
    } else if (alertCode == 'B') {
      alertValue = fminf(horizontalEdge, verticalEdge);
    }
    const unsigned int alertNumber = static_cast<unsigned int>(
        constrain(lroundf(fmaxf(0.0f, alertValue)), 0L, 99L));
    char speedX[3], speedY[3];
    formatTinySigned(speedX, ship.vx);
    formatTinySigned(speedY, ship.vy);
    const float fuelPercent = activeConfig.fuel > 0.0f
                                  ? 100.0f * ship.fuel / activeConfig.fuel
                                  : 0.0f;
    char alertText[4] = {};
    if (alertCode == '-') snprintf(alertText, sizeof(alertText), "OK");
    else snprintf(alertText, sizeof(alertText), "%c%02u", alertCode, alertNumber);
    snprintf(line1, sizeof(line1), "F%03.0f X%s Y%s %s", fuelPercent, speedX, speedY,
             alertText);
    writePhysicalLine(0, line1);
    drawRocketMap(ship.x, ship.y, ship.targetX,
                  activeConfig.horizontalLimit, activeConfig.verticalLimit);
    return;
  } else if (hasMission) {
    switch (currentOutcome) {
      case MissionOutcome::Success: snprintf(line1, sizeof(line1), "LANDING SUCCESS"); break;
      case MissionOutcome::Failure: snprintf(line1, sizeof(line1), "MISSION FAILED"); break;
      case MissionOutcome::Abandoned: snprintf(line1, sizeof(line1), "MISSION ABORTED"); break;
      default: snprintf(line1, sizeof(line1), "MISSION ENDED"); break;
    }
    snprintf(line2, sizeof(line2), "DETAILS ON WEB");
  } else {
    snprintf(line1, sizeof(line1), "MISSION READY");
    snprintf(line2, sizeof(line2), "H:%3.0fm F:%3.0f%%",
             config.startAltitude, config.fuel > 0.0f ? 100.0f : 0.0f);
  }

  writePhysicalLine(0, line1);
  writePhysicalLine(1, line2);
}

void printConfiguration() {
  Serial.println(F("\nConfiguration de mission (envoyer clé=valeur, puis start) :"));
  Serial.printf("gravite=%.2f m/s^2 | montee=%.1f m/s | descente=%.1f m/s | lateral=%.1f m/s\n",
                config.gravity, config.maxAscentSpeed, config.maxDescentSpeed,
                config.maxLateralSpeed);
  Serial.printf("carburant=%.1f | altitude=%.1f m | seuil=%.1f m/s | freinage=%.2f m/s^2\n",
                config.fuel, config.startAltitude, config.landingSpeedLimit,
                config.lateralBraking);
  Serial.printf("poussee=%.1f m/s^2 | consommation=%.1f/s | limite_x=%.1f m | limite_y=%.1f m\n",
                config.thrustAcceleration, config.fuelUsePerSecond,
                config.horizontalLimit, config.verticalLimit);
  Serial.println(F("Clés : gravite, montee, descente, lateral, carburant, altitude, seuil, freinage, poussee, consommation, limite_x, limite_y"));
  Serial.println(F("En vol : maintenir GPIO 25 pour les propulseurs; la mission se termine au sol ou aux limites."));
}

const char *outcomeName(MissionOutcome outcome) {
  switch (outcome) {
    case MissionOutcome::InProgress: return "En cours";
    case MissionOutcome::Success: return "Succès";
    case MissionOutcome::Failure: return "Échec";
    case MissionOutcome::Abandoned: return "Abandon";
    default: return "Aucune";
  }
}

void recordMissionPoint() {
  if (missionTrajectoryCount == MAX_TRAJECTORY_POINTS) {
    uint16_t compactedCount = 0;
    for (uint16_t i = 0; i < missionTrajectoryCount; i += 2) {
      missionTrajectory[compactedCount++] = missionTrajectory[i];
    }
    missionTrajectoryCount = compactedCount;
  }
  missionTrajectory[missionTrajectoryCount++] = {ship.x, ship.y};
}

void endMission(const char *reason, MissionOutcome outcome) {
  if (!missionActive) return;
  recordMissionPoint();
  missionActive = false;
  currentOutcome = outcome;
  lastResult = reason;
  missionElapsedMs = millis() - missionStartedAtMs;

  if (missionHistoryCount < MAX_MISSION_HISTORY) ++missionHistoryCount;
  for (int i = static_cast<int>(missionHistoryCount) - 1; i > 0; --i) {
    missionHistory[i] = missionHistory[i - 1];
  }
  missionHistory[0].number = missionId;
  missionHistory[0].outcome = outcome;
  missionHistory[0].targetX = ship.targetX;
  missionHistory[0].finalX = ship.x;
  missionHistory[0].score = fabsf(ship.x - ship.targetX);
  missionHistory[0].elapsedMs = missionElapsedMs;
  missionHistory[0].settings = activeConfig;
  ++missionHistoryRevision;

  Serial.printf("\nMISSION TERMINÉE : %s\n", reason);
  Serial.printf("Position finale : x=%.2f m, y=%.2f m | vitesse : vx=%.2f, vy=%.2f m/s\n",
                ship.x, ship.y, ship.vx, ship.vy);
  Serial.printf("Score (distance horizontale à la cible) : %.2f m\n",
                fabsf(ship.x - ship.targetX));
  printConfiguration();
}

void launchMission() {
  if (!sensorReady) {
    lastResult = "MPU6050 indisponible";
    Serial.println(F("Lancement impossible : vérifiez le câblage du MPU6050."));
    return;
  }
  if (config.startAltitude <= 0.0f || config.startAltitude >= config.verticalLimit ||
      config.horizontalLimit <= 0.0f || config.verticalLimit <= 0.0f) {
    lastResult = "Configuration invalide";
    Serial.println(F("Configuration invalide : vérifiez altitude et limites de zone."));
    return;
  }
  if (!captureControllerNeutral()) {
    lastResult = "Étalonnage de la commande impossible";
    return;
  }

  ship = ShipState{};
  missionTrajectoryCount = 0;
  lastTrajectorySampleMs = millis();
  activeConfig = config;
  hasMission = true;
  ++missionId;
  currentOutcome = MissionOutcome::InProgress;
  missionStartedAtMs = millis();
  missionElapsedMs = 0;
  ship.y = config.startAltitude;
  ship.fuel = config.fuel;
  const float targetRange = config.horizontalLimit * 0.40f;
  ship.targetX = random(-static_cast<long>(targetRange * 100.0f),
                        static_cast<long>(targetRange * 100.0f) + 1) / 100.0f;
  recordMissionPoint();
  missionActive = true;
  lastResult = "Mission en cours";
  rollDegrees = 0.0f;
  lastPhysicsUs = micros();
  lastDashboardMs = 0;

  Serial.println(F("\nMISSION LANCÉE. La gravité agit dès maintenant."));
  Serial.printf("Cible au sol : x=%.2f m | bouton propulseurs : GPIO %u\n",
                ship.targetX, THRUSTER_BUTTON_PIN);
}

bool setConfigValue(const String &key, float value) {
  if (key == "gravite" && value > 0.0f) config.gravity = value;
  else if (key == "montee" && value > 0.0f) config.maxAscentSpeed = value;
  else if (key == "descente" && value > 0.0f) config.maxDescentSpeed = value;
  else if (key == "lateral" && value > 0.0f) config.maxLateralSpeed = value;
  else if (key == "carburant" && value >= 0.0f) config.fuel = value;
  else if (key == "altitude" && value > 0.0f) config.startAltitude = value;
  else if (key == "seuil" && value > 0.0f) config.landingSpeedLimit = value;
  else if (key == "freinage" && value >= 0.0f) config.lateralBraking = value;
  else if (key == "poussee" && value > 0.0f) config.thrustAcceleration = value;
  else if (key == "consommation" && value > 0.0f) config.fuelUsePerSecond = value;
  else if (key == "limite_x" && value > 0.0f) config.horizontalLimit = value;
  else if (key == "limite_y" && value > 0.0f) config.verticalLimit = value;
  else return false;
  return true;
}

void processCommand(String command) {
  command.trim();
  command.toLowerCase();
  if (command.length() == 0) return;

  if (missionActive) {
    Serial.println(F("Mission en cours : utilisez GPIO 25 et le tableau de bord physique; fin au sol ou aux limites."));
    return;
  }

  if (command == "start" || command == "lancer") {
    launchMission();
    return;
  }
  if (command == "?" || command == "aide") {
    printConfiguration();
    return;
  }

  const int separator = command.indexOf('=');
  if (separator > 0) {
    String key = command.substring(0, separator);
    key.trim();
    String valueText = command.substring(separator + 1);
    valueText.trim();
    if (valueText.length() == 0) {
      Serial.println(F("Valeur manquante."));
      return;
    }
    const float value = valueText.toFloat();
    if (setConfigValue(key, value)) {
      Serial.printf("Réglage mis à jour : %s=%.2f\n", key.c_str(), value);
    } else {
      Serial.println(F("Clé ou valeur invalide. Envoyez aide pour la liste des réglages."));
    }
    return;
  }

  Serial.println(F("Commande inconnue. Réglez clé=valeur, envoyez start ou aide."));
}

void pollSerial() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        processCommand(serialLine);
        serialLine = "";
      }
    } else if (serialLine.length() < 100) {
      serialLine += c;
    }
  }
}

void updateMission(float dt) {
  const float previousX = ship.x;
  const float previousY = ship.y;
  const float previousVx = ship.vx;
  const float previousVy = ship.vy;

  buttonPressed = buttonRawLevel == BUTTON_PRESSED_LEVEL;
  const bool thrusting = buttonPressed && ship.fuel > 0.0f;
  float accelerationX = 0.0f;
  float accelerationY = -config.gravity;

  if (thrusting) {
    const float rollRadians = rollDegrees * DEG_TO_RAD_F;
    accelerationX += config.thrustAcceleration * sinf(rollRadians);
    accelerationY += config.thrustAcceleration * cosf(rollRadians);
    ship.fuel = fmaxf(0.0f, ship.fuel - config.fuelUsePerSecond * dt);
  }

  ship.vx += accelerationX * dt;
  ship.vy += accelerationY * dt;

  // Le freinage latéral ramène graduellement la vitesse horizontale vers zéro.
  if (ship.vx > 0.0f) ship.vx = fmaxf(0.0f, ship.vx - config.lateralBraking * dt);
  else if (ship.vx < 0.0f) ship.vx = fminf(0.0f, ship.vx + config.lateralBraking * dt);

  ship.vx = constrain(ship.vx, -config.maxLateralSpeed, config.maxLateralSpeed);
  ship.vy = constrain(ship.vy, -config.maxDescentSpeed, config.maxAscentSpeed);
  ship.x += ship.vx * dt;
  ship.y += ship.vy * dt;

  const uint32_t sampleNowMs = millis();
  if (sampleNowMs - lastTrajectorySampleMs >= TRAJECTORY_SAMPLE_MS) {
    recordMissionPoint();
    lastTrajectorySampleMs = sampleNowMs;
  }

  if (ship.x < -config.horizontalLimit || ship.x > config.horizontalLimit) {
    endMission("Échec : limite horizontale dépassée.", MissionOutcome::Failure);
    return;
  }
  if (ship.y > config.verticalLimit) {
    endMission("Échec : limite verticale dépassée.", MissionOutcome::Failure);
    return;
  }

  if (ship.y <= 0.0f) {
    // Interpole l'instant du contact avec le sol pour une estimation plus juste.
    const float denominator = previousY - ship.y;
    const float fraction = denominator > 0.0f ? constrain(previousY / denominator, 0.0f, 1.0f) : 1.0f;
    ship.x = previousX + (ship.x - previousX) * fraction;
    ship.vx = previousVx + (ship.vx - previousVx) * fraction;
    ship.vy = previousVy + (ship.vy - previousVy) * fraction;
    ship.y = 0.0f;

    const float impactSpeed = sqrtf(ship.vx * ship.vx + ship.vy * ship.vy);
    if (impactSpeed <= config.landingSpeedLimit) {
      endMission("Atterrissage réussi.", MissionOutcome::Success);
    } else {
      endMission("Échec : vitesse d'impact excessive.", MissionOutcome::Failure);
    }
  }
}

void printDashboard(uint32_t nowMs) {
  if (nowMs - lastDashboardMs < DASHBOARD_STEP_MS) return;
  lastDashboardMs = nowMs;
  const char *buttonState = buttonPressed ? "APPUYE" : "libre";
  const char *electricalState = buttonRawLevel == LOW ? "LOW" : "HIGH";
  if (!missionActive) {
    Serial.printf("TEST | MPU6050=%s | delta axe X=%6.1f deg | bouton GPIO %u=%s (pin %s)\n",
                  sensorReady ? "OK" : "ABSENT", rollDegrees,
                  THRUSTER_BUTTON_PIN, buttonState, electricalState);
    return;
  }

  const bool thrusting = buttonPressed && ship.fuel > 0.0f;
  Serial.printf("x=%7.1f/cible %7.1f m | y=%6.1f m | vx=%6.2f vy=%6.2f m/s | delta X=%6.1f deg | bouton=%s (pin %s) | poussée=%s | carburant=%6.1f\n",
                ship.x, ship.targetX, ship.y, ship.vx, ship.vy, rollDegrees,
                buttonState, electricalState, thrusting ? "ON " : "OFF", ship.fuel);
}



void appendConfigJson(String &json, const MissionConfig &c) {
  json += "{\"gravity\":" + String(c.gravity, 2);
  json += ",\"up\":" + String(c.maxAscentSpeed, 2);
  json += ",\"down\":" + String(c.maxDescentSpeed, 2);
  json += ",\"side\":" + String(c.maxLateralSpeed, 2);
  json += ",\"fuel\":" + String(c.fuel, 2);
  json += ",\"altitude\":" + String(c.startAltitude, 2);
  json += ",\"landing\":" + String(c.landingSpeedLimit, 2);
  json += ",\"drag\":" + String(c.lateralBraking, 2);
  json += ",\"thrust\":" + String(c.thrustAcceleration, 2);
  json += ",\"burn\":" + String(c.fuelUsePerSecond, 2);
  json += ",\"xlimit\":" + String(c.horizontalLimit, 2);
  json += ",\"ylimit\":" + String(c.verticalLimit, 2) + "}";
}

void sendNoCache(int code, const char *contentType, const String &body) {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.send(code, contentType, body);
}

void sendMissionState() {
  const MissionConfig &shownConfig = hasMission ? activeConfig : config;
  const uint32_t elapsed = missionActive ? millis() - missionStartedAtMs : missionElapsedMs;
  String json;
  json.reserve(1100);
  json = "{\"active\":";
  json += missionActive ? "true" : "false";
  json += ",\"hasMission\":";
  json += hasMission ? "true" : "false";
  json += ",\"status\":\"";
  json += hasMission ? lastResult : String("Aucune mission lancée");
  json += "\",\"outcome\":\"";
  json += outcomeName(currentOutcome);
  json += "\",\"missionId\":" + String(missionId);
  json += ",\"historyRevision\":" + String(missionHistoryRevision);
  json += ",\"elapsedMs\":" + String(elapsed);
  json += ",\"sensorReady\":";
  json += sensorReady ? "true" : "false";
  json += ",\"thrusting\":";
  json += (buttonPressed && ship.fuel > 0.0f) ? "true" : "false";
  json += ",\"x\":" + String(ship.x, 2);
  json += ",\"y\":" + String(ship.y, 2);
  json += ",\"vx\":" + String(ship.vx, 2);
  json += ",\"vy\":" + String(ship.vy, 2);
  json += ",\"target\":" + String(ship.targetX, 2);
  json += ",\"score\":" + String(fabsf(ship.x - ship.targetX), 2);
  json += ",\"roll\":" + String(rollDegrees, 1);
  json += ",\"fuel\":" + String(ship.fuel, 1);
  json += ",\"fuelCapacity\":" + String(hasMission ? activeConfig.fuel : config.fuel, 1);
  json += ",\"limits\":{\"x\":" + String(shownConfig.horizontalLimit, 2);
  json += ",\"y\":" + String(shownConfig.verticalLimit, 2) + "}";
  json += ",\"config\":";
  appendConfigJson(json, config);
  json += ",\"missionConfig\":";
  appendConfigJson(json, shownConfig);
  json += "}";
  sendNoCache(200, "application/json; charset=utf-8", json);
}

void sendMissionTrajectory() {
  String json;
  json.reserve(14000);
  json = "{\"missionId\":" + String(missionId) + ",\"points\":[";
  for (uint16_t i = 0; i < missionTrajectoryCount; ++i) {
    if (i) json += ",";
    json += "{\"x\":" + String(missionTrajectory[i].x, 2);
    json += ",\"y\":" + String(missionTrajectory[i].y, 2) + "}";
  }
  json += "]}";
  sendNoCache(200, "application/json; charset=utf-8", json);
}

void sendMissionHistory() {
  String json;
  json.reserve(1800);
  json = "{\"revision\":" + String(missionHistoryRevision) + ",\"items\":[";
  for (uint8_t i = 0; i < missionHistoryCount; ++i) {
    if (i) json += ",";
    const MissionRecord &record = missionHistory[i];
    json += "{\"number\":" + String(record.number);
    json += ",\"result\":\"" + String(outcomeName(record.outcome)) + "\"";
    json += ",\"score\":" + String(record.score, 2);
    json += ",\"target\":" + String(record.targetX, 2);
    json += ",\"finalX\":" + String(record.finalX, 2);
    json += ",\"elapsedMs\":" + String(record.elapsedMs) + "}";
  }
  json += "]}";
  sendNoCache(200, "application/json; charset=utf-8", json);
}

bool applyWebSetting(const char *argumentName, const char *configName) {
  if (!server.hasArg(argumentName)) return true;
  String valueText = server.arg(argumentName);
  valueText.trim();
  if (valueText.length() == 0) return false;
  return setConfigValue(String(configName), valueText.toFloat());
}

void configureDashboard() {
  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    server.send_P(200, "text/html; charset=utf-8", DASHBOARD_HTML);
  });
  server.on("/state", HTTP_GET, sendMissionState);
  server.on("/trajectory", HTTP_GET, sendMissionTrajectory);
  server.on("/history", HTTP_GET, sendMissionHistory);
  server.on("/config", HTTP_POST, []() {
    if (missionActive) {
      server.send(409, "text/plain; charset=utf-8", "Configuration impossible pendant le vol.");
      return;
    }
    const MissionConfig previous = config;
    const bool valid =
        applyWebSetting("gravity", "gravite") &&
        applyWebSetting("up", "montee") &&
        applyWebSetting("down", "descente") &&
        applyWebSetting("side", "lateral") &&
        applyWebSetting("fuel", "carburant") &&
        applyWebSetting("altitude", "altitude") &&
        applyWebSetting("landing", "seuil") &&
        applyWebSetting("drag", "freinage") &&
        applyWebSetting("thrust", "poussee") &&
        applyWebSetting("burn", "consommation") &&
        applyWebSetting("xlimit", "limite_x") &&
        applyWebSetting("ylimit", "limite_y");
    if (!valid) {
      config = previous;
      server.send(400, "text/plain; charset=utf-8", "Valeurs de configuration invalides.");
      return;
    }
    server.send(200, "text/plain; charset=utf-8", "Configuration enregistrée.");
  });
  server.on("/launch", HTTP_POST, []() {
    if (missionActive) {
      server.send(409, "text/plain; charset=utf-8", "Une mission est déjà en cours.");
      return;
    }
    launchMission();
    server.send(sensorReady && missionActive ? 200 : 400, "text/plain; charset=utf-8",
                sensorReady && missionActive ? "Mission lancée." : lastResult);
  });
  server.on("/abort", HTTP_POST, []() {
    if (missionActive) {
      endMission("Abandon demandée depuis le tableau de bord.", MissionOutcome::Abandoned);
    }
    sendNoCache(200, "text/plain; charset=utf-8", lastResult);
  });
  server.onNotFound([]() { server.send(404, "text/plain; charset=utf-8", "Page introuvable."); });
  server.begin();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(THRUSTER_BUTTON_PIN, INPUT_PULLUP);
  randomSeed(esp_random());

  WiFi.mode(WIFI_AP);
  if (WiFi.softAP(WIFI_SSID, WIFI_PASSWORD)) {
    configureDashboard();
    Serial.printf("Tableau de bord : connectez-vous à %s (mot de passe %s), puis ouvrez http://%s\n",
                  WIFI_SSID, WIFI_PASSWORD, WiFi.softAPIP().toString().c_str());
  } else {
    Serial.println(F("Impossible de démarrer le point d'accès Wi-Fi."));
  }

  Serial.println(F("Simulateur d'atterrissage 2D — ESP32"));
  Serial.println(F("Initialisation du MPU6050 sur SDA=21, SCL=22..."));
  sensorReady = initializeMpu();
  initializePhysicalDashboard();
  initializeHeightDisplay();
  if (sensorReady) {
    calibrateMpu();
  } else {
    Serial.println(F("MPU6050 non détecté. Vérifiez alimentation, masse et bus I2C."));
  }
  printConfiguration();
}

void loop() {
  server.handleClient();
  pollSerial();

  const uint32_t nowMs = millis();
  buttonRawLevel = digitalRead(THRUSTER_BUTTON_PIN);
  buttonPressed = buttonRawLevel == BUTTON_PRESSED_LEVEL;

  const uint32_t nowUs = micros();
  updateAttitude(nowUs);

  if (missionActive && static_cast<uint32_t>(nowUs - lastPhysicsUs) >= PHYSICS_STEP_US) {
    const float dt = (nowUs - lastPhysicsUs) * 0.000001f;
    lastPhysicsUs = nowUs;
    updateMission(dt);
  }

  printDashboard(nowMs);
  updatePhysicalDashboard(nowMs);
  updateHeightDisplay(micros());
}
