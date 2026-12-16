#include <M5Unified.h>
#include <M5HatMiniJoyC.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFi.h>
#include <math.h>

// ================= KONFIGURASI PIN & WI-FI =================
#define MiniJoyC_SDA 0
#define MiniJoyC_SCL 26

const char* WIFI_SSID = "Ramabot";
const char* WIFI_PASS = "RamabotXavier";

// Koreksi Arah Sumbu Joystick (Diselaraskan dengan Fisik & REP-103 Robot Utama)
const bool INVERT_STEER = true;   // True: dorong kanan (+mappedX) -> -angular_speed (putar kanan / CW)
const bool INVERT_DRIVE = false;  // False: dorong maju (+mappedY) -> titik UI naik & +linear_speed (maju)
const int  JOY_DEADZONE = 12;

// MAC Address Tujuan: M5Stack Core Grey Base Utama
uint8_t stackAddress[] = {0xA4, 0xCF, 0x12, 0x6D, 0x91, 0x50};
esp_now_peer_info_t peerInfo;

M5HatMiniJoyC joyc;
M5Canvas canvas(&M5.Display); // Buffer Portrait 135x240 anti-kedip

// ================= STRUKTUR DATA ESP-NOW (IDENTIK DENGAN Config_2.h) =================
typedef struct struct_joy_msg {
  uint8_t header;            // 0xAB
  int8_t  linear_speed;      // -100 s/d 100
  int8_t  angular_speed;     // -100 s/d 100 (+ = putar kiri CCW, - = putar kanan CW)
  bool    btn_estop;
  bool    btn_test_straight; // Dikunci false (fitur uji 40 RPM dinonaktifkan)
  bool    btn_reset_pose;
  int8_t  snap_turn;         // -1: Putar kanan 90 deg, +1: Putar kiri 90 deg
} struct_joy_msg;
struct_joy_msg outMsg = {0xAB, 0, 0, false, false, false, 0};

typedef struct struct_telemetry {
  float   targetL;
  float   targetR;
  float   rpmL;
  float   rpmR;
  float   pwmL;
  float   pwmR;
  float   headingDeg;
  float   targetHeading;
  float   yawPidOut;
  float   odoX;
  float   odoY;
  float   odoTheta;
  long    pulseL;
  long    pulseR;
  bool    headingLock;
  bool    motorRunning;
  bool    eStop;
  uint8_t ip3;
  uint8_t ip4;
} struct_telemetry;
struct_telemetry inData;

// ================= STATE LOKAL =================
volatile bool hasTelemetry = false;
unsigned long lastRecvTime = 0;
int page = 0;
bool eStopToggle = false;
bool lastJoyBtn  = false;
int8_t uiStickX  = 0;
int8_t uiStickY  = 0;

// Palet Warna Portrait HUD
const uint16_t COL_BG      = 0x0841;
const uint16_t COL_PANEL   = 0x10A2;
const uint16_t COL_BORDER  = 0x3186;
const uint16_t COL_HEADER  = 0x18E3;
const uint16_t COL_CYAN    = 0x3DFB;
const uint16_t COL_GREEN   = 0x2689;
const uint16_t COL_YELLOW  = 0xFE60;
const uint16_t COL_RED     = 0xF8A2;
const uint16_t COL_ORANGE  = 0xFC60;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
#else
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
#endif
  if (len == sizeof(struct_telemetry)) {
    memcpy(&inData, incomingData, sizeof(inData));
    hasTelemetry = true;
    lastRecvTime = millis();
  }
}

// ================= KOMPAS MINI + PENANDA "F" (FRONT) =================
void drawCompassWidget(int cx, int cy, int r, float angleDeg, bool online) {
  canvas.fillCircle(cx, cy, r, COL_BG);
  canvas.drawCircle(cx, cy, r, online ? COL_CYAN : COL_BORDER);
  canvas.fillCircle(cx, cy, 2, WHITE);

  // Putar fisik ke kiri (CCW) menghasilkan angleDeg positif (REP-103) ->
  // gunakan -sinf(rad) agar jarum bergerak ke KIRI (-X layar)
  float rad = angleDeg * DEG_TO_RAD;
  int xt = cx - (int)((r - 6) * sinf(rad));
  int yt = cy - (int)((r - 6) * cosf(rad));
  int xf = cx - (int)((r + 6) * sinf(rad));
  int yf = cy - (int)((r + 6) * cosf(rad));

  canvas.drawLine(cx, cy, xt, yt, online ? COL_GREEN : LIGHTGREY);
  canvas.fillCircle(xt, yt, 2, COL_RED);

  canvas.setTextSize(1);
  canvas.setTextColor(COL_YELLOW, COL_PANEL);
  canvas.setCursor(xf - 2, yf - 3);
  canvas.print("F");
}

// ================= RADAR POSISI JOYSTICK =================
void drawJoystickRadar(int x, int y, int size, int8_t sx, int8_t sy, bool eStop) {
  canvas.fillRect(x, y, size, size, COL_BG);
  canvas.drawRect(x, y, size, size, COL_BORDER);

  int midX = x + size / 2;
  int midY = y + size / 2;
  canvas.drawFastHLine(x + 2, midY, size - 4, 0x2124);
  canvas.drawFastVLine(midX, y + 2, size - 4, 0x2124);

  int range = (size / 2) - 4;
  int dotX = midX + (int)((sx / 100.0f) * range);
  int dotY = midY - (int)((sy / 100.0f) * range);

  uint16_t dotCol = eStop ? COL_RED : ((sx == 0 && sy == 0) ? COL_CYAN : COL_GREEN);
  canvas.fillCircle(dotX, dotY, 3, dotCol);
}

// ================= BAR TENAGA MOTOR (PWM) =================
void drawPwmBar(int x, int y, int w, int h, float pwmVal, const char* label) {
  canvas.setTextSize(1);
  canvas.setTextColor(LIGHTGREY, COL_PANEL);
  canvas.setCursor(x, y + 1);
  canvas.print(label);

  int bx = x + 12;
  int bw = w - 12;
  canvas.fillRect(bx, y, bw, h, COL_BG);
  canvas.drawRect(bx, y, bw, h, COL_BORDER);

  int mid = bx + bw / 2;
  canvas.drawFastVLine(mid, y, h, WHITE);

  float norm = constrain(pwmVal / 255.0f, -1.0f, 1.0f);
  int barLen = (int)(fabsf(norm) * (bw / 2 - 2));
  if (barLen > 0) {
    uint16_t col = (norm >= 0) ? COL_GREEN : COL_YELLOW;
    if (norm >= 0) canvas.fillRect(mid + 1, y + 2, barLen, h - 4, col);
    else           canvas.fillRect(mid - barLen, y + 2, barLen, h - 4, col);
  }
}

// ================= RENDER PORTRAIT HUD (135 x 240) =================
void renderPortraitHUD() {
  bool isOnline = hasTelemetry && (millis() - lastRecvTime <= 1000);
  canvas.fillSprite(COL_BG);

  // 1. TOP STATUS HEADER (y = 0..20)
  canvas.fillRect(0, 0, 135, 20, COL_HEADER);
  uint16_t badgeCol = COL_ORANGE;
  const char* badgeTxt = "CARI";
  uint16_t badgeTxtCol = BLACK;

  if (isOnline) {
    if (inData.eStop || eStopToggle) {
      badgeCol = COL_RED; badgeTxt = "E-STOP"; badgeTxtCol = WHITE;
    } else {
      badgeCol = COL_GREEN; badgeTxt = "ONLINE"; badgeTxtCol = BLACK;
    }
  }
  canvas.fillRoundRect(3, 3, 48, 14, 3, badgeCol);
  canvas.setTextSize(1);
  canvas.setTextColor(badgeTxtCol, badgeCol);
  canvas.setCursor(8, 6);
  canvas.print(badgeTxt);

  canvas.setTextColor(WHITE, COL_HEADER);
  canvas.setCursor(56, 6);
  canvas.printf("Ch:%d", (int)WiFi.channel());

  canvas.setTextColor(COL_CYAN, COL_HEADER);
  canvas.setCursor(110, 6);
  canvas.printf("%d/3", page + 1);

  // 2. PANEL VISUAL: KOMPAS (KIRI) & RADAR STICK (KANAN) (y = 24..102)
  canvas.fillRoundRect(3, 24, 63, 78, 5, COL_PANEL);
  canvas.drawRoundRect(3, 24, 63, 78, 5, COL_BORDER);
  drawCompassWidget(34, 63, 20, isOnline ? inData.headingDeg : 0.0f, isOnline);

  canvas.fillRoundRect(69, 24, 63, 78, 5, COL_PANEL);
  canvas.drawRoundRect(69, 24, 63, 78, 5, COL_BORDER);
  drawJoystickRadar(77, 31, 47, uiStickX, uiStickY, (inData.eStop || eStopToggle));
  canvas.setTextSize(1);
  canvas.setTextColor(LIGHTGREY, COL_PANEL);
  canvas.setCursor(74, 86);
  canvas.printf("%+4d,%+4d", uiStickX, uiStickY);

  // 3. PANEL DATA TELEMETRI & PID (y = 106..204)
  canvas.fillRoundRect(3, 106, 129, 98, 5, COL_PANEL);
  canvas.drawRoundRect(3, 106, 129, 98, 5, COL_BORDER);

  if (!isOnline) {
    canvas.setTextSize(2);
    canvas.setTextColor(COL_ORANGE, COL_PANEL);
    canvas.setCursor(12, 132);
    canvas.println("MENCARI");
    canvas.setCursor(12, 154);
    canvas.println("ROBOT...");
  } else if (page == 0) {
    // HALAMAN 1: HEADING, PID OUTPUT & PWM GAUGE
    canvas.setTextSize(1);
    canvas.setTextColor(LIGHTGREY, COL_PANEL);
    canvas.setCursor(9, 111);
    canvas.print("HEADING");

    uint16_t lCol = inData.headingLock ? COL_GREEN : 0x4208;
    canvas.fillRoundRect(86, 110, 40, 11, 2, lCol);
    canvas.setTextColor(inData.headingLock ? BLACK : WHITE, lCol);
    canvas.setCursor(90, 112);
    canvas.print(inData.headingLock ? "PID:ON" : "FREE");

    canvas.setTextSize(2);
    canvas.setTextColor(COL_CYAN, COL_PANEL);
    canvas.setCursor(9, 124);
    canvas.printf("%+5.1f", inData.headingDeg);
    canvas.write(248);

    canvas.setTextSize(1);
    canvas.setTextColor(COL_YELLOW, COL_PANEL);
    canvas.setCursor(9, 145);
    canvas.printf("PID:%+5.1f TGT:%+.0f", inData.yawPidOut, inData.targetHeading);

    canvas.setTextColor(WHITE, COL_PANEL);
    canvas.setCursor(9, 158);
    canvas.printf("PWM %+4.0f / %+4.0f", inData.pwmL, inData.pwmR);

    drawPwmBar(9, 171, 117, 10, inData.pwmL, "L");
    drawPwmBar(9, 185, 117, 10, inData.pwmR, "R");
  } else if (page == 1) {
    // HALAMAN 2: ODOMETRI 2D
    canvas.setTextSize(1);
    canvas.setTextColor(COL_CYAN, COL_PANEL);
    canvas.setCursor(9, 112);
    canvas.print("ODOMETRI 2D (IMU)");

    canvas.setTextSize(2);
    canvas.setTextColor(COL_GREEN, COL_PANEL);
    canvas.setCursor(9, 130);
    canvas.printf("X:%+5.2fm", inData.odoX);

    canvas.setCursor(9, 154);
    canvas.printf("Y:%+5.2fm", inData.odoY);

    canvas.setTextSize(1);
    canvas.setTextColor(COL_YELLOW, COL_PANEL);
    canvas.setCursor(9, 182);
    canvas.printf("Yaw: %+6.1f deg", inData.odoTheta * RAD_TO_DEG);
  } else {
    // HALAMAN 3: TELEMETRI RPM RODA & STATUS ROBOT
    canvas.setTextSize(1);
    canvas.setTextColor(COL_CYAN, COL_PANEL);
    canvas.setCursor(9, 112);
    canvas.print("TELEMETRI RPM ROBOT");

    canvas.setTextColor(WHITE, COL_PANEL);
    canvas.setCursor(9, 128);
    canvas.printf("Tgt RPM : %+.0f / %+.0f", inData.targetL, inData.targetR);
    canvas.setCursor(9, 142);
    canvas.printf("Act RPM : %+.1f / %+.1f", inData.rpmL, inData.rpmR);
    canvas.setCursor(9, 156);
    canvas.printf("Ticks   : %ld / %ld", inData.pulseL, inData.pulseR);

    canvas.setTextColor(COL_YELLOW, COL_PANEL);
    canvas.setCursor(9, 172);
    canvas.printf("Target  : %+5.1f deg", inData.targetHeading);
    canvas.setTextColor(LIGHTGREY, COL_PANEL);
    canvas.setCursor(9, 186);
    canvas.printf("IP Robot: ...%u.%u", inData.ip3, inData.ip4);
  }

  // 4. BOTTOM FOOTER GUIDE (y = 208..240)
  canvas.fillRect(0, 208, 135, 32, COL_HEADER);
  canvas.setTextSize(1);
  canvas.setTextColor(LIGHTGREY, COL_HEADER);
  canvas.setCursor(5, 212);
  canvas.print("M5:Reset Pose");
  canvas.setCursor(5, 225);
  canvas.print("Side:Hal | Joy:E-Stop");

  canvas.pushSprite(0, 0);
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);

  // Orientasi PORTRAIT (135 x 240) dengan Hat Mini JoyC di atas
  M5.Display.setRotation(0);
  canvas.createSprite(135, 240);

  while (!joyc.begin(&Wire, MiniJoyC_ADDR, MiniJoyC_SDA, MiniJoyC_SCL, 100000UL)) {
    canvas.fillSprite(COL_BG);
    canvas.setTextSize(1);
    canvas.setTextColor(COL_RED, COL_BG);
    canvas.setCursor(12, 100);
    canvas.println("Pasang Mini JoyC!");
    canvas.pushSprite(0, 0);
    delay(500);
  }
  joyc.setLEDColor(0x0066FF);

  canvas.fillSprite(COL_BG);
  canvas.setTextSize(1);
  canvas.setTextColor(COL_CYAN, COL_BG);
  canvas.setCursor(16, 102);
  canvas.println("Sync Wi-Fi Ch...");
  canvas.pushSprite(0, 0);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 5000) {
    delay(200);
  }

  esp_now_init();
  esp_now_register_recv_cb(OnDataRecv);

  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, stackAddress, 6);
  peerInfo.channel = 0;
  peerInfo.ifidx   = WIFI_IF_STA;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
}

void loop() {
  M5.update();

  // Sumbu asli sesuai layout Hat Mini JoyC (POS_X = Kiri-Kanan, POS_Y = Depan-Belakang)
  int8_t rawX = joyc.getPOSValue(POS_X, _8bit);
  int8_t rawY = joyc.getPOSValue(POS_Y, _8bit);
  bool joyBtn = joyc.getButtonStatus();

  if (abs(rawX) < JOY_DEADZONE) rawX = 0;
  if (abs(rawY) < JOY_DEADZONE) rawY = 0;

  int8_t mappedY = constrain(map(rawY, -127, 127, -100, 100), -100, 100);
  int8_t mappedX = constrain(map(rawX, -127, 127, -100, 100), -100, 100);
  if (INVERT_DRIVE) mappedY = -mappedY;

  // Radar HUD mengikuti arah fisik stik (Atas = +Y, Kanan = +X)
  uiStickY = mappedY;
  uiStickX = mappedX;

  // Kirim perintah kinematika REP-103 ke M5Stack Core Grey (+angular = CCW/kiri, -angular = CW/kanan)
  outMsg.linear_speed  = mappedY;
  outMsg.angular_speed = INVERT_STEER ? -mappedX : mappedX;

  // Klik Tengah Joystick -> Toggle E-STOP
  if (joyBtn && !lastJoyBtn) {
    eStopToggle = !eStopToggle;
  }
  lastJoyBtn = joyBtn;
  outMsg.btn_estop = eStopToggle;

  // Tombol M5 (BtnA): Hanya untuk Reset Pose (single-shot saat ditekan, tanpa mode tahan 40 RPM)
  outMsg.btn_reset_pose    = M5.BtnA.wasPressed();
  outMsg.btn_test_straight = false;

  // Tombol Samping (BtnB) -> Ganti Halaman Portrait HUD
  if (M5.BtnB.wasPressed()) {
    page = (page + 1) % 3;
  }

  static unsigned long lastSend = 0;
  if (millis() - lastSend >= 40) {
    lastSend = millis();
    esp_now_send(stackAddress, (uint8_t *)&outMsg, sizeof(outMsg));
  }

  static unsigned long lastUi = 0;
  if (millis() - lastUi >= 50) {
    lastUi = millis();

    bool isOnline = hasTelemetry && (millis() - lastRecvTime <= 1000);
    if (!isOnline) {
      joyc.setLEDColor(0xFF8800);
    } else if (inData.eStop || eStopToggle) {
      joyc.setLEDColor(0xFF0000);
    } else if (inData.headingLock) {
      joyc.setLEDColor(0x00FF00);
    } else {
      joyc.setLEDColor(0x0066FF);
    }

    renderPortraitHUD();
  }

  delay(10);
}