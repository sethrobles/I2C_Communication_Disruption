// BNO085 + UNO R4 — 10-second collection with statistics (memory optimized)

#include <Wire.h>
#include <SparkFun_BNO080_Arduino_Library.h>

BNO080 imu;

#define BNO085_I2C_ADDR 0x4B
#define COLLECTION_TIME_MS 10000
#define REPORT_MS 20
#define STALL_MS 300
#define NO_DATA_MS 400

#ifndef PIN_WIRE_SDA
  #define PIN_WIRE_SDA SDA
#endif
#ifndef PIN_WIRE_SCL
  #define PIN_WIRE_SCL SCL
#endif

const int PIN_IMU_RST = -1;
const int PIN_IMU_INT = -1;

// Compact stats using float instead of double to save RAM
struct Stats {
  uint16_t n;  // sample count (uint16 saves space)
  float sum, sum_sq, mn, mx;
  
  void init() { n = 0; sum = sum_sq = mn = mx = 0; }
  
  void add(float v) {
    if (n == 0) { mn = mx = v; }
    else {
      if (v < mn) mn = v;
      if (v > mx) mx = v;
    }
    sum += v;
    sum_sq += v * v;
    n++;
  }
  
  float mean() { return n ? sum / n : 0; }
  float stddev() {
    if (n < 2) return 0;
    float m = mean();
    float var = (sum_sq / n) - (m * m);
    return sqrt(var > 0 ? var : 0);
  }
};

// 9 stat trackers instead of massive struct
Stats s_yaw, s_pitch, s_roll, s_ax, s_ay, s_az, s_gx, s_gy, s_gz;

uint16_t i2c_wr = 0, i2c_rd = 0, missed = 0, stalls = 0;
uint32_t lastPkt = 0, startMs = 0;
bool started = false, hdr = false;

uint32_t est_missed(uint32_t dt, uint16_t per) {
  if (dt <= per + 2) return 0;
  uint32_t n = (dt + per/2) / per;
  return (n > 0) ? (n - 1) : 0;
}

void i2c_recover(uint8_t scl, uint8_t sda) {
  pinMode(scl, INPUT_PULLUP);
  pinMode(sda, INPUT_PULLUP);
  delayMicroseconds(5);
  for (int i = 0; i < 9 && digitalRead(sda) == LOW; ++i) {
    pinMode(scl, OUTPUT); digitalWrite(scl, LOW); delayMicroseconds(5);
    pinMode(scl, INPUT_PULLUP); delayMicroseconds(5);
  }
  pinMode(sda, OUTPUT); digitalWrite(sda, LOW); delayMicroseconds(5);
  pinMode(scl, INPUT_PULLUP); delayMicroseconds(5);
  pinMode(sda, INPUT_PULLUP); delayMicroseconds(5);
}

void imu_enable() {
  imu.enableRotationVector(REPORT_MS); i2c_wr++;
  imu.enableAccelerometer(REPORT_MS); i2c_wr++;
  imu.enableGyro(REPORT_MS); i2c_wr++;
}

bool imu_reinit() {
  if (PIN_IMU_RST >= 0) {
    pinMode(PIN_IMU_RST, OUTPUT);
    digitalWrite(PIN_IMU_RST, LOW); delay(10);
    digitalWrite(PIN_IMU_RST, HIGH); delay(10);
  }
  Wire.end();
  Wire.begin();
  Wire.setClock(100000);
  if (!imu.begin(BNO085_I2C_ADDR, Wire)) {
    i2c_wr++;
    if (!imu.begin(0x4A, Wire)) { i2c_wr++; return false; }
  }
  i2c_wr++;
  imu_enable();
  return true;
}

void printStats() {
  Serial.println(F("\n\n===== 10-SEC SUMMARY ====="));
  
  Serial.println(F("\n--- I2C COMM ---"));
  Serial.print(F("Writes (host->IMU): ")); Serial.println(i2c_wr);
  Serial.print(F("  Config msgs: ~4\n  Polls: ")); Serial.println(i2c_wr - 4);
  Serial.print(F("Reads (IMU->host): ")); Serial.println(i2c_rd);
  Serial.print(F("  Data pkts: ")); Serial.println(s_yaw.n);
  Serial.print(F("  Other reads: ")); Serial.println(i2c_rd - s_yaw.n);
  Serial.print(F("Total I2C: ")); Serial.println(i2c_wr + i2c_rd);
  Serial.print(F("Missed pkts: ")); Serial.println(missed);
  Serial.print(F("Stalls: ")); Serial.println(stalls);
  
  if (s_yaw.n == 0) {
    Serial.println(F("\nERROR: No data!"));
    return;
  }
  
  Serial.println(F("\n--- DATA METRICS ---"));
  Serial.print(F("Samples: ")); Serial.println(s_yaw.n);
  float actual_rate = s_yaw.n / 10.0;
  Serial.print(F("Rate: ")); Serial.print(actual_rate, 2); Serial.println(F(" Hz"));
  Serial.print(F("Target rate: 50 Hz (20ms period)\n"));
  Serial.print(F("Rate accuracy: ")); Serial.print((actual_rate / 50.0) * 100, 1); Serial.println(F("% of target"));
  uint16_t expected = s_yaw.n + missed;
  float efficiency = expected > 0 ? (s_yaw.n * 100.0 / expected) : 100.0;
  Serial.print(F("Data capture: ")); Serial.print(efficiency, 1); 
  Serial.print(F("% (")); Serial.print(s_yaw.n); Serial.print(F("/")); Serial.print(expected); Serial.println(F(" expected)"));
  
  // Helper macro to save flash space
  #define PS(name, s) \
    Serial.println(F("\n" name ":")); \
    Serial.print(F("  Mean: ")); Serial.print(s.mean(), 3); \
    Serial.print(F(" ± ")); Serial.println(s.stddev(), 3); \
    Serial.print(F("  Range: [")); Serial.print(s.mn, 3); \
    Serial.print(F(", ")); Serial.print(s.mx, 3); Serial.println(']');
  
  Serial.println(F("\n--- ORIENTATION (deg) ---"));
  PS("Yaw", s_yaw)
  PS("Pitch", s_pitch)
  PS("Roll", s_roll)
  
  Serial.println(F("\n--- ACCEL (m/s²) ---"));
  PS("X", s_ax)
  PS("Y", s_ay)
  PS("Z", s_az)
  
  // Serial.println(F("\n--- GYRO (rad/s) ---"));
  // PS("X", s_gx)
  // PS("Y", s_gy)
  // PS("Z", s_gz)
  
  Serial.println(F("\n==========================\n"));
  #undef PS
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  // Init all stats
  s_yaw.init(); s_pitch.init(); s_roll.init();
  s_ax.init(); s_ay.init(); s_az.init();
  s_gx.init(); s_gy.init(); s_gz.init();

  Wire.begin();
  Wire.setClock(100000);

  Serial.println(F("Init BNO085..."));
  if (!imu.begin(BNO085_I2C_ADDR, Wire)) {
    i2c_wr++;
    Serial.println(F("Not at 0x4B, trying 0x4A..."));
    if (!imu.begin(0x4A, Wire)) {
      i2c_wr++;
      Serial.println(F("ERROR: BNO085 not found!"));
      while (1) delay(1000);
    }
  }
  i2c_wr++;
  imu_enable();
  
  Serial.println(F("Starting 10-sec collection...\n"));
}

void loop() {
  uint32_t now = millis();
  
  if (!started) {
    started = true;
    startMs = now;
  }
  
  if (now - startMs >= COLLECTION_TIME_MS) {
    printStats();
    Serial.println(F("Done. Reset to repeat."));
    while (1) delay(1000);
  }
  
  i2c_wr++;
  bool hasData = imu.dataAvailable();
  
  if (hasData) {
    i2c_rd++;
    
    if (lastPkt) {
      uint32_t dt = now - lastPkt;
      missed += est_missed(dt, REPORT_MS);
      if (dt > STALL_MS) stalls++;
    }
    lastPkt = now;

    float yaw = imu.getYaw() * 180.0 / PI;
    float pitch = imu.getPitch() * 180.0 / PI;
    float roll = imu.getRoll() * 180.0 / PI;
    float ax = imu.getAccelX();
    float ay = imu.getAccelY();
    float az = imu.getAccelZ();
    float gx = imu.getGyroX();
    float gy = imu.getGyroY();
    float gz = imu.getGyroZ();

    s_yaw.add(yaw); s_pitch.add(pitch); s_roll.add(roll);
    s_ax.add(ax); s_ay.add(ay); s_az.add(az);
    s_gx.add(gx); s_gy.add(gy); s_gz.add(gz);

    if (!hdr) {
      Serial.println(F("t_ms,yaw,pitch,roll,ax,ay,az,gx,gy,gz"));
      hdr = true;
    }

    Serial.print(now); Serial.print(',');
    Serial.print(yaw, 3); Serial.print(',');
    Serial.print(pitch, 3); Serial.print(',');
    Serial.print(roll, 3); Serial.print(',');
    Serial.print(ax, 4); Serial.print(',');
    Serial.print(ay, 4); Serial.print(',');
    Serial.print(az, 4); Serial.print(',');
    Serial.print(gx, 4); Serial.print(',');
    Serial.print(gy, 4); Serial.print(',');
    Serial.println(gz, 4);
  }

  if (lastPkt && (now - lastPkt > NO_DATA_MS)) {
    Serial.println(F("#watchdog: recover"));
    i2c_recover(PIN_WIRE_SCL, PIN_WIRE_SDA);
    if (!imu_reinit()) {
      Serial.println(F("#reinit fail"));
    } else {
      Serial.println(F("#reinit OK"));
      lastPkt = millis();
    }
  }

  delay(1);
}