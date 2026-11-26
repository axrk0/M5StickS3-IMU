#include <M5Unified.h>
#include <MadgwickAHRS.h>

Madgwick filter;
const float RATE = 100.0f;            // filter update rate (Hz)
const uint32_t PERIOD_US = 1000000 / RATE;
float gbx = 0, gby = 0, gbz = 0;      // gyro bias
uint32_t lastUs;
int sendDiv = 0;

void calibrateGyro() {
  M5.Display.fillScreen(BLACK);
  M5.Display.setCursor(5, 5);
  M5.Display.println("Calibrating...\nkeep still");
  float sx = 0, sy = 0, sz = 0;
  int n = 0;
  while (n < 300) {
    if (M5.Imu.update()) {
      auto d = M5.Imu.getImuData();
      sx += d.gyro.x; sy += d.gyro.y; sz += d.gyro.z;
      n++;
    }
    delay(3);
  }
  gbx = sx / n; gby = sy / n; gbz = sz / n;
  M5.Display.fillScreen(BLACK);
  M5.Display.setCursor(5, 5);
  M5.Display.println("Streaming\nBtnA = recalibrate");
}

void setup() {
  M5.begin();
  Serial.begin(115200);
  M5.Display.setRotation(1);
  M5.Display.setTextSize(2);
  calibrateGyro();
  filter.begin(RATE);
  lastUs = micros();
}

void loop() {
  M5.update();
  if (M5.BtnA.wasPressed()) calibrateGyro();

  uint32_t now = micros();
  if (now - lastUs < PERIOD_US) return;
  lastUs += PERIOD_US;

  M5.Imu.update();
  auto d = M5.Imu.getImuData();
  // gyro in deg/s, accel in g
  filter.updateIMU(d.gyro.x - gbx, d.gyro.y - gby, d.gyro.z - gbz,
                   d.accel.x, d.accel.y, d.accel.z);

    if (++sendDiv >= 2) {               // send at 50 Hz
    sendDiv = 0;

    // gravity direction in device frame (in g), from the filter's orientation
    float r = filter.getRollRadians();
    float p = filter.getPitchRadians();
    float gx = -sinf(p);
    float gy =  sinf(r) * cosf(p);
    float gz =  cosf(r) * cosf(p);

    // linear acceleration = measured - gravity
    float lx = d.accel.x - gx;
    float ly = d.accel.y - gy;
    float lz = d.accel.z - gz;

    Serial.printf("%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                  filter.getRoll(), filter.getPitch(), filter.getYaw(),
                  d.accel.x, d.accel.y, d.accel.z,
                  lx, ly, lz);
  }
}