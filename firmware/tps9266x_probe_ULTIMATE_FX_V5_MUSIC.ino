/*
 * tps9266x_probe.ino  -  ESP32-C3 SuperMini + SN65HVD230
 * Công cụ dò & gửi lệnh cho chip LED matrix TI TPS9266x qua bus "UART trên dây CAN".
 *
 * ĐẤU NỐI
 *   ESP32-C3 GPIO4 (TX) -> SN65HVD230 CTX
 *   ESP32-C3 GPIO5 (RX) <- SN65HVD230 CRX
 *   ESP32-C3 3.3 / G    -> SN65HVD230 3V3 / GND
 *   SN65HVD230 CANH -> chân 4 board đèn, CANL -> chân 3, GND -> chân 1
 *   Board đèn: chân 2 = +5V, chân 7(+)/8(-) = nguồn CC chuỗi hàng trên
 *
 * Arduino IDE: board "ESP32C3 Dev Module", bật "USB CDC On Boot: Enabled".
 * Serial Monitor 115200, chọn "Newline".
 *
 * LỆNH (gõ trong Serial Monitor):
 *   help                 in danh sách lệnh
 *   baud 500000          đổi baud bus (mặc định 500000)
 *   raw 8D B0 55 05      gửi đúng các byte này (không thêm CRC)
 *   crc 8D B0 55 05      gửi các byte này + CRC-16-IBM (LSB trước)
 *   rd <id> <reg> [n]    đọc n byte (1/2/5/10/15) từ thanh ghi reg của chip id (0-7)
 *   wr <id> <reg> <b..>  ghi 1/2/5/10/15 byte vào thanh ghi reg của chip id
 *   scan                 thử đọc mọi id 0-7 ở nhiều baud, in chip nào trả lời (khung TPS92661)
 *   scan2                dò kiểu TPS92662 (khung suy từ diễn đàn TI), in mọi byte trả về
 *   scan3                dò mù: mọi byte đầu x 64 địa chỉ x 6 baud (vài phút)
 *   map [addr reg]       lập bảng byte đầu -> số byte trả về (mặc định addr 20, reg 80)
 *   dump 20              đọc toàn bộ 256 thanh ghi của chip 0x20 (chip kia: dump 61)
 *   led 20 5 1023        LED số 5 của chip 0x20 sáng 100% (0 = tắt, độ sáng 0-1023)
 *   all 20 512           cả 12 LED của chip 0x20 sáng 50%
 *   chase2 20            chạy đèn qua lại từng LED (chip 0x20 = hàng chân 7/8)
 *   breathe 20           sáng tắt dần cả hàng
 *   fx kitt [61]         hiệu ứng: welcome goodbye kitt adb wave sparkle heart show (mặc định chip 20)
 *   eye 20               hiệu ứng liếc mắt trái/phải (boost: con ngươi tối; buck: con ngươi sáng + chớp)
 *   r 20 80 1            đọc n byte (n hex: 1,2,3,4,C,10,20) từ thanh ghi
 *   w 20 80 C0           ghi 1/2/3/4/12/16/32 byte vào thanh ghi (kiểu TPS92662)
 *   on <id> / off <id>   bật hết / tắt hết 12 LED (theo map TPS92661, xem ghi chú)
 *   chase <id>           chạy từng LED một (Ctrl: gõ bất kỳ để dừng)
 *   reset                giữ bus ở mức dominant ~30 bit để reset bộ UART của chip
 *   sniff                chỉ nghe bus và in mọi byte (gõ bất kỳ để thoát)
 *
 * GHI CHÚ QUAN TRỌNG
 *   Khung lệnh, CRC và địa chỉ thanh ghi ở đây lấy từ datasheet CÔNG KHAI của
 *   TPS92661-Q1 (cùng họ). Datasheet công khai của TPS92662 không có phần giao thức,
 *   nên có thể TPS92662 dùng khung/thanh ghi khác. Chạy "scan" trước: nếu chip
 *   trả lời đúng CRC thì giao thức khớp; nếu im lặng thì cần full datasheet
 *   TPS92662 hoặc bắt gói từ ECU zin bằng lệnh "sniff".
 */

#include <Arduino.h>
#include <math.h>

struct Win { float c, w; };   // cửa sổ tối ADB (PHẢI đặt trước mọi hàm/lớp để Arduino tự sinh prototype không lỗi)

// =================== BLE (Nordic UART Service) + USB dùng chung "Serial" ===================
// Cần thư viện NimBLE-Arduino 2.x (Library Manager: "NimBLE-Arduino" của h2zero).
// Mọi Serial.print/read trong sketch tự chạy đồng thời qua USB và BLE nhờ #define ở cuối khối này.
#include <NimBLEDevice.h>
#include <WiFi.h>              // OTA: nạp firmware qua WiFi (có sẵn trong core ESP32)
#include <WebServer.h>
#include <Update.h>
static decltype(Serial) &USBS = Serial;
static const char *NUS_SVC = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const char *NUS_RX  = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";   // điện thoại -> ESP
static const char *NUS_TX  = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";   // ESP -> điện thoại (notify)

class TeeStream : public Stream {
 public:
  using Print::write;
  void begin(unsigned long b) { USBS.begin(b); }
  void bleAttach(NimBLEServer *s, NimBLECharacteristic *t) { srv = s; txc = t; }
  void bleMtu(uint16_t m) { chunk = m > 23 ? m - 3 : 20; if (chunk > 180) chunk = 180; }
  void rxPush(const uint8_t *d, size_t n) {
    for (size_t i = 0; i < n; ++i) { uint16_t nx = (rh + 1) % RXN; if (nx == rt) break; rb[rh] = d[i]; rh = nx; }
  }
  int available() override { pump(); return USBS.available() + (int)((rh + RXN - rt) % RXN); }
  int read() override {
    if (USBS.available()) return USBS.read();
    if (rh == rt) return -1;
    uint8_t c = rb[rt]; rt = (rt + 1) % RXN; return c;
  }
  int peek() override { if (USBS.available()) return USBS.peek(); return rh == rt ? -1 : rb[rt]; }
  void flush() override { USBS.flush(); }
  size_t write(uint8_t c) override { USBS.write(c); txPush(&c, 1); return 1; }
  size_t write(const uint8_t *b, size_t n) override { USBS.write(b, n); txPush(b, n); return n; }
  // Không còn ai kết nối (đóng tab, mất sóng) mà ESP không tự quảng bá lại thì app không thấy thiết bị nữa,
  // phải tắt bật nguồn. Kiểm tra mỗi 1 giây và bật lại quảng bá nếu đang tắt.
  void bleKeepAlive() {
    static uint32_t lastChk = 0;
    uint32_t now = millis();
    if (now - lastChk < 1000) return;
    lastChk = now;
    if (!srv || srv->getConnectedCount() > 0) return;
    chunk = 20;                                   // client mới sẽ thương lượng MTU lại
    NimBLEAdvertising *a = NimBLEDevice::getAdvertising();
    if (a && !a->isAdvertising()) a->start();
  }
  void pump() {                                   // đẩy dữ liệu chờ gửi sang BLE (gọi mỗi lần available())
    bleKeepAlive();
    if (!txc || !srv || tt == th) return;
    if (srv->getConnectedCount() == 0) { tt = th; return; }
    uint32_t now = millis(); if (now - lastTx < 8) return;
    uint8_t buf[180]; size_t n = 0; uint16_t i = tt;
    while (i != th && n < chunk) { buf[n++] = tb[i]; i = (i + 1) % TXN; }
    if (txc->notify(buf, n)) tt = i;              // gửi lỗi thì giữ lại, lần sau gửi tiếp
    lastTx = now;
  }
 private:
  void txPush(const uint8_t *d, size_t n) {
    if (!srv || srv->getConnectedCount() == 0) return;
    for (size_t i = 0; i < n; ++i) { uint16_t nx = (th + 1) % TXN; if (nx == tt) break; tb[th] = d[i]; th = nx; }
  }
  static const uint16_t RXN = 512, TXN = 4096;
  uint8_t rb[RXN], tb[TXN];
  volatile uint16_t rh = 0, rt = 0, th = 0, tt = 0;
  uint16_t chunk = 20;
  uint32_t lastTx = 0;
  NimBLEServer *srv = nullptr;
  NimBLECharacteristic *txc = nullptr;
};
static TeeStream TeeSerial;

class BleRxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    const NimBLEAttValue &v = c->getValue();
    TeeSerial.rxPush(v.data(), v.size());
  }
};
class BleSrvCb : public NimBLEServerCallbacks {
  void onMTUChange(uint16_t mtu, NimBLEConnInfo &) { TeeSerial.bleMtu(mtu); }   // cố ý không có override
};

static void bleStart() {
  NimBLEDevice::init("TPS9266x-LED");
  NimBLEDevice::setMTU(247);
  NimBLEServer *s = NimBLEDevice::createServer();
  s->setCallbacks(new BleSrvCb());
  NimBLEService *svc = s->createService(NUS_SVC);
  NimBLECharacteristic *tx = svc->createCharacteristic(NUS_TX, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *rx = svc->createCharacteristic(NUS_RX, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(new BleRxCb());
  svc->start();
  TeeSerial.bleAttach(s, tx);
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  // UUID 128-bit (18 byte) + flags đã chiếm 21/31 byte, tên 12 ký tự không còn chỗ trong gói quảng bá,
  // nên Chrome hiện "Thiết bị không xác định". Đặt UUID ở gói quảng bá, tên ở gói scan response.
  NimBLEAdvertisementData advData, scanData;
  advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  advData.addServiceUUID(NimBLEUUID(NUS_SVC));
  scanData.setName("TPS9266x-LED");
  adv->setAdvertisementData(advData);
  adv->setScanResponseData(scanData);
  adv->enableScanResponse(true);
  adv->start();
}
#define Serial TeeSerial        // từ đây mọi "Serial" trong sketch = USB + BLE
// ===============================================================================================

// =================== OTA: nạp firmware không dây qua WiFi ===================
// Lệnh "ota [matkhau]" -> ESP phát WiFi "LED-OTA" (mật khẩu mặc định ledmatrix, >= 8 ký tự).
// Điện thoại vào WiFi đó, mở http://192.168.4.1 , chọn file .bin, bấm Nạp. Xong ESP tự khởi động lại.
// "ota off" tắt WiFi. Không ai nạp thì WiFi tự tắt sau 10 phút. Chạy hiệu ứng thì gõ "stop" trước khi nạp.
// LƯU Ý: Tools -> Partition Scheme phải có OTA, ví dụ "Minimal SPIFFS (1.9MB APP with OTA)".
static WebServer *otaSrv = nullptr;
static uint32_t otaStartMs = 0;
static bool otaBusy = false;
static const char OTA_PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>LED OTA</title>
<style>body{font-family:sans-serif;background:#111;color:#eee;padding:20px;max-width:480px;margin:auto}
button{width:100%;padding:14px;font-size:18px;margin-top:12px;background:#2a7;color:#fff;border:0;border-radius:8px}
progress{width:100%;height:22px;margin-top:12px}input{margin-top:12px;width:100%}</style></head><body>
<h2>Nạp firmware đèn ma trận</h2><input type="file" id="f" accept=".bin">
<button onclick="go()">Nạp</button><progress id="p" max="100" value="0"></progress><p id="s"></p>
<script>function go(){var f=document.getElementById('f').files[0];if(!f){alert('Chọn file .bin');return}
var x=new XMLHttpRequest(),d=new FormData();d.append('fw',f,f.name);
x.upload.onprogress=function(e){if(e.lengthComputable){var v=Math.round(e.loaded*100/e.total);
document.getElementById('p').value=v;document.getElementById('s').textContent='Đang nạp '+v+'%'}};
x.onload=function(){document.getElementById('s').textContent=x.responseText};
x.onerror=function(){document.getElementById('s').textContent='Mất kết nối (nếu đã 100% thì có thể ESP đang khởi động lại)'};
x.open('POST','/update');x.send(d)}</script></body></html>)HTML";

static void otaStop() {
  if (!otaSrv) return;
  otaSrv->stop();
  delete otaSrv;
  otaSrv = nullptr;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  otaBusy = false;
  Serial.println("[OTA] đã tắt WiFi");
}

static void otaStart(const char *pass) {
  if (otaSrv) { Serial.println("[OTA] đang bật sẵn: WiFi LED-OTA -> http://192.168.4.1"); return; }
  if (!pass || strlen(pass) < 8) pass = "ledmatrix";
  WiFi.mode(WIFI_AP);
  // Kênh 1, phát công khai, tối đa 2 máy kết nối.
  if (!WiFi.softAP("LED-OTA", pass, 1, 0, 2)) { Serial.println("[OTA] lỗi bật WiFi"); WiFi.mode(WIFI_OFF); return; }
  // ESP32-C3 SuperMini: anten trên board kém, phát công suất tối đa thì sóng méo -> điện thoại không thấy mạng.
  // Hạ xuống 8.5 dBm là cách sửa phổ biến (vẫn đủ cho vài mét).
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  otaSrv = new WebServer(80);
  otaSrv->on("/", HTTP_GET, [] { otaSrv->send_P(200, "text/html", OTA_PAGE); });
  otaSrv->on("/update", HTTP_POST,
    [] {   // chạy sau khi nhận hết file
      const bool ok = !Update.hasError();
      otaSrv->sendHeader("Connection", "close");
      otaSrv->send(200, "text/plain; charset=utf-8", ok ? "Nạp OK - ESP đang khởi động lại" : "Nạp LỖI - xem log, chưa đổi firmware");
      otaBusy = false;
      if (ok) { Serial.println("[OTA] khởi động lại..."); delay(800); ESP.restart(); }
    },
    [] {   // nhận từng khúc file
      HTTPUpload &u = otaSrv->upload();
      if (u.status == UPLOAD_FILE_START) {
        otaBusy = true;
        Serial.printf("[OTA] bắt đầu nhận %s\n", u.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
      } else if (u.status == UPLOAD_FILE_WRITE) {
        if (Update.write(u.buf, u.currentSize) != u.currentSize) Update.printError(Serial);
      } else if (u.status == UPLOAD_FILE_END) {
        if (Update.end(true)) Serial.printf("[OTA] nhận xong %u byte\n", (unsigned)u.totalSize);
        else Update.printError(Serial);
      } else if (u.status == UPLOAD_FILE_ABORTED) {
        Update.abort();
        otaBusy = false;
        Serial.println("[OTA] bị hủy giữa chừng, firmware cũ vẫn giữ nguyên");
      }
    });
  otaSrv->begin();
  otaStartMs = millis();
  Serial.printf("[OTA] WiFi: LED-OTA  mật khẩu: %s  ->  mở http://192.168.4.1\n", pass);
}

static void otaLoop() {
  if (!otaSrv) return;
  otaSrv->handleClient();
  if (!otaBusy && millis() - otaStartMs > 600000UL) { Serial.println("[OTA] hết 10 phút"); otaStop(); }
}
// ===============================================================================================

void thermalCheck();          // khai báo trước (dùng trong hiệu ứng)

static const int PIN_TX = 4;
static const int PIN_RX = 5;
static uint32_t busBaud = 500000;   // thạch anh 8 MHz / 16 = 500 kbps (đoán)

HardwareSerial Bus(1);
size_t lastEcho = 0;   // số byte echo nhận lại (kiểm tra dây RX)

// ---------- CRC-16-IBM (poly 0xA001 reflected, init 0) ----------
uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t c = 0;
  while (n--) {
    c ^= *d++;
    for (int i = 0; i < 8; i++) c = (c & 1) ? (c >> 1) ^ 0xA001 : (c >> 1);
  }
  return c;
}
uint8_t rev8(uint8_t b) {
  b = (b & 0xF0) >> 4 | (b & 0x0F) << 4;
  b = (b & 0xCC) >> 2 | (b & 0x33) << 2;
  return (b & 0xAA) >> 1 | (b & 0x55) << 1;
}

void busBegin() {
  Bus.end();
  Bus.setRxBufferSize(512);
  Bus.begin(busBaud, SERIAL_8N1, PIN_RX, PIN_TX);
}

void printHex(const char *tag, const uint8_t *d, size_t n) {
  Serial.print(tag);
  for (size_t i = 0; i < n; i++) Serial.printf("%02X ", d[i]);
  Serial.println();
}

// Gửi khung, bỏ phần echo do transceiver dội lại, trả về số byte trả lời thật.
size_t transact(const uint8_t *tx, size_t txn, uint8_t *rx, size_t rxmax, uint32_t waitUs) {
  while (Bus.available()) Bus.read();
  Bus.write(tx, txn);
  Bus.flush();
  // đọc echo
  uint32_t t0 = micros();
  // echo phải khớp đúng từng byte đã gửi; byte rác lẫn vào thì bỏ
  size_t echo = 0;
  while (echo < txn && micros() - t0 < 5000) {
    if (Bus.available()) {
      uint8_t b = Bus.read();
      if (b == tx[echo]) echo++;
      else echo = (b == tx[0]) ? 1 : 0;
    }
  }
  lastEcho = echo;
  if (echo < txn) return 0;          // echo hỏng -> không tin byte nào sau đó
  // đọc trả lời
  size_t n = 0;
  t0 = micros();
  while (micros() - t0 < waitUs && n < rxmax) {
    if (Bus.available()) { rx[n++] = Bus.read(); t0 = micros(); }
  }
  return n;
}

// ---------- Khung kiểu TPS92661 ----------
int lenCode(int n) {            // số byte -> mã 3 bit / 4 bit
  switch (n) { case 1: return 0; case 2: return 1; case 5: return 2;
               case 10: return 3; case 15: return 4; default: return -1; }
}

bool writeReg(uint8_t id, uint8_t reg, const uint8_t *data, int n) {
  int lc = lenCode(n);
  if (lc < 0 || id > 7) return false;
  uint8_t f[20];
  f[0] = 0x80 | (lc << 3) | id;
  f[1] = reg;
  memcpy(&f[2], data, n);
  uint16_t c = crc16(f, n + 2);
  f[n + 2] = c & 0xFF; f[n + 3] = c >> 8;
  uint8_t rx[32];
  transact(f, n + 4, rx, sizeof rx, 500);
  return true;
}

// Trả về số byte data hợp lệ (CRC đúng), -1 nếu không trả lời, -2 nếu sai CRC.
int readReg(uint8_t id, uint8_t reg, uint8_t *out, int n, bool verbose) {
  int lc = lenCode(n);
  if (lc < 0 || id > 7) return -1;
  uint8_t f[4];
  f[0] = 0x80 | ((8 + lc) << 3) | id;
  f[1] = reg;
  uint16_t c = crc16(f, 2);
  f[2] = c & 0xFF; f[3] = c >> 8;
  uint8_t rx[32];
  size_t got = transact(f, 4, rx, sizeof rx, 3000);
  if (got == 0) { if (verbose) Serial.println("  (không có trả lời)"); return -1; }
  if (verbose) printHex("  RX: ", rx, got);
  if ((int)got < n + 3) return -2;
  uint16_t cc = crc16(rx, n + 1);
  bool ok = rev8(rx[n + 1]) == (cc & 0xFF) && rev8(rx[n + 2]) == (cc >> 8);
  bool okPlain = rx[n + 1] == (cc & 0xFF) && rx[n + 2] == (cc >> 8);
  if (!ok && !okPlain) { if (verbose) Serial.println("  CRC sai"); return -2; }
  memcpy(out, &rx[1], n);
  return n;
}

// ---------- Tiện ích ----------
void busResetPulse() {
  Bus.end();
  pinMode(PIN_TX, OUTPUT);
  digitalWrite(PIN_TX, LOW);                       // dominant
  delayMicroseconds(max<uint32_t>(30, 30000000UL / busBaud));
  digitalWrite(PIN_TX, HIGH);
  delayMicroseconds(50);
  busBegin();
}

void setAll(uint8_t id, bool on) {
  // LEDxON = 0, LEDxOFF = 1023 (sáng 100%), rồi ENON/ENOFF
  uint8_t zeros[15] = {0};
  writeReg(id, 0x00, zeros, 15);                   // LED1..12 ON = 0
  uint8_t offv[15];
  for (int i = 0; i < 15; i++) offv[i] = 0xFF;     // OFF = 1023
  writeReg(id, 0x20, offv, 15);
  uint8_t en[2] = { (uint8_t)(on ? 0xFF : 0x00), (uint8_t)(on ? 0x0F : 0x00) };
  writeReg(id, 0xB0, en, 2);                       // ENON
  writeReg(id, 0xB2, en, 2);                       // ENOFF
}

void chase(uint8_t id) {
  uint8_t zeros[15] = {0}, offv[15];
  for (int i = 0; i < 15; i++) offv[i] = 0xFF;
  writeReg(id, 0x00, zeros, 15);
  writeReg(id, 0x20, offv, 15);
  Serial.println("Chase... gõ bất kỳ để dừng");
  int led = 0;
  while (!Serial.available()) {
    uint16_t mask = 1u << led;
    uint8_t en[2] = { (uint8_t)(mask & 0xFF), (uint8_t)(mask >> 8) };
    writeReg(id, 0xB0, en, 2);
    writeReg(id, 0xB2, en, 2);
    Serial.printf("  LED%d\n", led + 1);
    led = (led + 1) % 12;
    delay(400);
  }
  while (Serial.available()) Serial.read();
}

void scan() {
  const uint32_t bauds[] = {500000, 1000000, 250000, 400000, 800000, 125000};
  uint32_t saved = busBaud;
  bool found = false;
  for (uint32_t b : bauds) {
    busBaud = b; busBegin(); busResetPulse();
    for (uint8_t id = 0; id < 8; id++) {
      uint8_t v;
      int r = readReg(id, 0xE2, &v, 1, false);     // CERRCNT
      if (r == 1) {
        Serial.printf("  >>> TRẢ LỜI: baud=%lu id=%u CERRCNT=0x%02X\n", (unsigned long)b, id, v);
        found = true; saved = b;
      } else if (r == -2) {
        Serial.printf("  ?   baud=%lu id=%u có byte về nhưng CRC sai\n", (unsigned long)b, id);
      }
    }
  }
  busBaud = saved; busBegin();
  if (!found) Serial.println("Không chip nào trả lời đúng CRC. Xem ghi chú đầu file.");
}


// ---------- Dò kiểu TPS92662 (suy từ các khung trên diễn đàn TI E2E) ----------
// Byte địa chỉ có 2 bit parity kiểu LIN: 0x3F->0xBF, 0x20->0x20, 0x21->0x61.
uint8_t pid6(uint8_t id) {
  id &= 0x3F;
  uint8_t b[6]; for (int i = 0; i < 6; i++) b[i] = (id >> i) & 1;
  uint8_t p0 = b[0] ^ b[1] ^ b[2] ^ b[4];
  uint8_t p1 = !(b[1] ^ b[3] ^ b[4] ^ b[5]);
  return id | (p0 << 6) | (p1 << 7);
}

void scan2() {
  const uint32_t bauds[] = {500000, 1000000, 250000};
  uint32_t saved = busBaud;
  int hits = 0;
  for (uint32_t b : bauds) {
    busBaud = b; busBegin(); busResetPulse();
    for (uint8_t id = 0; id < 0x3F; id++) {
      uint8_t f[5] = {0x4B, pid6(id), 0x80, 0, 0};      // đọc 1 byte SYSCFG (0x80)
      uint16_t c = crc16(f, 3); f[3] = c & 0xFF; f[4] = c >> 8;
      uint8_t rx[32];
      size_t g = transact(f, 5, rx, sizeof rx, 3000);
      if (g) {
        Serial.printf("  >>> baud=%lu id=%u (0x%02X) RX: ", (unsigned long)b, id, f[1]);
        for (size_t i = 0; i < g; i++) Serial.printf("%02X ", rx[i]);
        Serial.println();
        hits++;
      }
    }
    Serial.printf("baud %lu xong, echo=%u/5 byte\n", (unsigned long)b, (unsigned)lastEcho);
  }
  busBaud = saved; busBegin();
  if (!hits) Serial.println("scan2: không có byte trả lời nào.");
}

// ---------- Dò mù: mọi byte đầu x mọi địa chỉ x nhiều baud ----------
// Trước mỗi khung gửi "break" (>=12 bit thấp) để chip reset bộ nhận khung.
void brk() {
  Bus.flush();
  Bus.updateBaudRate(busBaud / 2);
  Bus.write((uint8_t)0x00);                 // 9 bit thấp ở baud/2 = 18 bit thấp
  Bus.flush();
  Bus.updateBaudRate(busBaud);
  // chờ echo của byte break (đọc sai baud) về hết rồi mới xóa
  delayMicroseconds(30000000UL / busBaud + 100);
  while (Bus.available()) Bus.read();
}

bool userAbort() {
  if (Serial.available()) { while (Serial.available()) Serial.read(); return true; }
  return false;
}

void scan3() {
  const uint32_t bauds[] = {500000, 1000000, 250000, 400000, 800000, 125000};
  uint32_t saved = busBaud;
  int hits = 0;
  Serial.println("scan3: mất vài phút. Gõ bất kỳ + GỬI để dừng.");
  for (uint32_t b : bauds) {
    busBaud = b; busBegin(); busResetPulse();
    Serial.printf("-- baud %lu --\n", (unsigned long)b);
    // Kiểu A: [init][addr có parity][reg 0x80][CRC]
    for (int init = 0; init < 256; init++) {
      if (userAbort()) goto done;
      for (uint8_t id = 0; id < 0x40; id++) {
        uint8_t f[5] = {(uint8_t)init, pid6(id), 0x80, 0, 0};
        uint16_t c = crc16(f, 3); f[3] = c & 0xFF; f[4] = c >> 8;
        brk();
        uint8_t rx[32];
        size_t g = transact(f, 5, rx, sizeof rx, 600);
        if (g) {
          hits++;
          Serial.printf("  >>> A baud=%lu TX: %02X %02X %02X %02X %02X  RX: ",
                        (unsigned long)b, f[0], f[1], f[2], f[3], f[4]);
          for (size_t i = 0; i < g; i++) Serial.printf("%02X ", rx[i]);
          Serial.println();
        }
      }
      if ((init & 0x3F) == 0x3F) Serial.printf("   init 0x%02X.. xong\n", init);
    }
    // Kiểu B: [init][reg][CRC] (id nằm trong init, như TPS92661)
    for (int init = 0; init < 256; init++) {
      for (uint8_t reg : {(uint8_t)0x80, (uint8_t)0xE2, (uint8_t)0x00}) {
        uint8_t f[4] = {(uint8_t)init, reg, 0, 0};
        uint16_t c = crc16(f, 2); f[2] = c & 0xFF; f[3] = c >> 8;
        brk();
        uint8_t rx[32];
        size_t g = transact(f, 4, rx, sizeof rx, 600);
        if (g) {
          hits++;
          Serial.printf("  >>> B baud=%lu TX: %02X %02X %02X %02X  RX: ",
                        (unsigned long)b, f[0], f[1], f[2], f[3]);
          for (size_t i = 0; i < g; i++) Serial.printf("%02X ", rx[i]);
          Serial.println();
        }
      }
    }
  }
done:
  busBaud = saved; busBegin();
  Serial.printf("scan3 xong, %d lần có byte trả về. echo cuối=%u\n", hits, (unsigned)lastEcho);
  Serial.println("Nên rút 5V board đèn 5s rồi cắm lại để xóa thanh ghi bị ghi linh tinh.");
}

// ---------- Lập bảng: byte đầu -> số byte data trả về (CRC đúng) ----------
// Khung trả lời đã xác nhận: [data...][CRC16 LSB trước], CRC tính trên data.
int rawRead(uint8_t init, uint8_t addr, uint8_t reg, uint8_t *data, int max) {
  uint8_t f[5] = {init, addr, reg, 0, 0};
  uint16_t c = crc16(f, 3); f[3] = c & 0xFF; f[4] = c >> 8;
  brk();
  uint8_t rx[64];
  size_t g = transact(f, 5, rx, sizeof rx, 600);
  if (g < 3) return g ? -2 : -1;
  uint16_t cc = crc16(rx, g - 2);
  if (rx[g - 2] != (cc & 0xFF) || rx[g - 1] != (cc >> 8)) return -2;
  int n = g - 2; if (n > max) n = max;
  memcpy(data, rx, n);
  return g - 2;
}

char lenChar(int n) {
  if (n == -1) return '.';
  if (n == -2) return 'x';
  if (n < 10) return '0' + n;
  if (n < 36) return 'A' + (n - 10);   // A=10 ... G=16 ... W=32
  return '?';
}

void mapInit(uint8_t addr, uint8_t reg) {
  uint32_t saved = busBaud;
  busBaud = 500000; busBegin(); busResetPulse();
  Serial.printf("MAP addr=%02X reg=%02X  (.=im, x=CRC sai, so=byte data, A=10 G=16 W=32)\n", addr, reg);
  Serial.println("    0123456789ABCDEF");
  uint8_t d[64];
  for (int hi = 0; hi < 16; hi++) {
    char line[24];
    snprintf(line, sizeof line, "%X_: ", hi);
    String row(line);
    for (int lo = 0; lo < 16; lo++) row += lenChar(rawRead((hi << 4) | lo, addr, reg, d, sizeof d));
    Serial.println(row);
  }
  busBaud = saved; busBegin();
}

// ---------- Giao thức TPS92662 (đã giải từ thực nghiệm) ----------
// Byte lệnh là mã Hamming(8,4) mở rộng. Đọc: n byte -> mã; ghi = mã đọc XOR 0xCC.
//   n:     1    2    3    4    12   16   32
//   đọc:  4B   CC   D2   55   E1   66   78
//   ghi:  87   00   1E   99   2D   AA   B4
// Khung gửi:  [lệnh][địa chỉ][thanh ghi][data...][CRC lo][CRC hi]
// Trả lời:    [data...][CRC lo][CRC hi]   (CRC-16-IBM, init 0)
// Địa chỉ chip trên board: 0x20 và 0x61. Broadcast: 0xBF.
const uint8_t LENS[7]  = {1, 2, 3, 4, 12, 16, 32};
const uint8_t RDCMD[7] = {0x4B, 0xCC, 0xD2, 0x55, 0xE1, 0x66, 0x78};

int lenIdx(int n) { for (int i = 0; i < 7; i++) if (LENS[i] == n) return i; return -1; }

int r662(uint8_t addr, uint8_t reg, uint8_t *out, int n) {
  int i = lenIdx(n); if (i < 0) return -3;
  return rawRead(RDCMD[i], addr, reg, out, n);
}

bool w662(uint8_t addr, uint8_t reg, const uint8_t *data, int n) {
  int i = lenIdx(n); if (i < 0) return false;
  uint8_t f[40];
  f[0] = RDCMD[i] ^ 0xCC; f[1] = addr; f[2] = reg;
  memcpy(&f[3], data, n);
  uint16_t c = crc16(f, n + 3);
  f[n + 3] = c & 0xFF; f[n + 4] = c >> 8;
  brk();
  uint8_t rx[64];
  // Chờ trả lời sau ghi chỉ 200 µs (trước 1000 µs): khi ACK tắt chip không trả lời nên trước đây mỗi lệnh ghi
  // tốn trọn 1 ms chờ, ~10 ms mỗi khung 2 chip. Chip trả lời (nếu có) bắt đầu trong vài chục µs nên 200 µs vẫn đủ.
  size_t g = transact(f, n + 5, rx, sizeof rx, 200);
  if (g) printHex("  (trả lời sau ghi) ", rx, g);
  return true;
}

// Thử lần lượt từng bit SYSCFG (0x80), mỗi bit giữ 3 giây để nhìn đèn,
// in lại SYSCFG + bảng 0x40 (4 byte đầu) để xem giá trị có "chạy" không.
void bitsTest(uint8_t addr) {
  const uint8_t vals[] = {0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80};
  Serial.printf("BITS chip %02X: moi buoc 3s, NHIN DEN. Go bat ky + GUI de dung\n", addr);
  for (uint8_t v : vals) {
    if (userAbort()) break;
    w662(addr, 0x80, &v, 1);
    delay(300);
    uint8_t sc = 0, a[4] = {0}, b[4] = {0};
    r662(addr, 0x80, &sc, 1);
    r662(addr, 0x40, a, 4);
    delay(2500);
    r662(addr, 0x40, b, 4);
    Serial.printf("  SYSCFG=%02X doc=%02X  0x40: %02X %02X %02X %02X -> %02X %02X %02X %02X\n",
                  v, sc, a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]);
  }
  uint8_t z = 0; w662(addr, 0x80, &z, 1);
  Serial.println("BITS xong, SYSCFG tra ve 00");
}

void syncTry() {
  const uint8_t codes[] = {0x33, 0xFF};
  for (uint8_t c : codes) {
    uint8_t f1[4] = {c, 0xBF, 0, 0};
    uint16_t k = crc16(f1, 2); f1[2] = k & 0xFF; f1[3] = k >> 8;
    brk(); uint8_t rx[32]; transact(f1, 4, rx, sizeof rx, 1000);
    delay(1500);
    uint8_t f2[3] = {c, 0, 0};
    k = crc16(f2, 1); f2[1] = k & 0xFF; f2[2] = k >> 8;
    brk(); transact(f2, 3, rx, sizeof rx, 1000);
    Serial.printf("  da gui lenh dac biet %02X (2 kieu), nhin den\n", c);
    delay(1500);
  }
}

// ---------- Điều khiển LED (đã xác nhận: WIDTH ở 0x10, PHASE ở 0x00) ----------
// Mỗi khối 16 byte = 4 nhóm x [lo LED a][lo LED b][lo LED c][2 bit cao của a,b,c]
// Chip 0x20 -> chuỗi chân 7/8 (hàng trên), chip 0x61 -> chuỗi chân 5/6.
uint16_t widthShadow[2][12];
int chipIdx(uint8_t addr) { return addr == 0x61 ? 1 : 0; }

void packBlock(const uint16_t *v, uint8_t *out) {
  for (int g = 0; g < 4; g++) {
    uint8_t hi = 0;
    for (int k = 0; k < 3; k++) {
      uint16_t x = v[g * 3 + k] & 0x3FF;
      out[g * 4 + k] = x & 0xFF;
      hi |= (x >> 8) << (k * 2);
    }
    out[g * 4 + 3] = hi;
  }
}

// ---- Bảo vệ nhiệt: hệ số giảm sáng áp lên mọi lần ghi WIDTH (0x10) ----
float thermScale = 1.0f;
bool wbForceFull[2] = {false, false};
uint32_t widthChangeMs = 0;             // lần cuối WIDTH thật sự đổi (dùng để chỉ tin bit lỗi khi hình đứng yên)   // đặt true để lần writeBlock kế tiếp ghi đủ cả khối (vd. chip vừa reset)
void writeBlock(uint8_t addr, uint8_t reg, const uint16_t *v) {
  uint8_t b[16];
  if (reg == 0x10 && thermScale < 0.999f) {
    uint16_t sv[12];
    for (int i = 0; i < 12; i++) sv[i] = (uint16_t)(v[i] * thermScale);
    packBlock(sv, b);
  } else packBlock(v, b);
  // 12 byte đầu: lệnh ghi 12 byte. 4 byte cuối (LED 10-12): ghi lẻ từng byte bằng lệnh 1 byte.
  // Đã kiểm chứng thực tế: lệnh ghi 4 byte KHÔNG ăn -> đèn "chột" 3 LED cuối.
  // Bỏ qua phần không đổi so với lần ghi trước (chỉ cho WIDTH 0x10), nhưng cứ 500 ms ghi lại đủ cả khối
  // để nếu chip vừa reset (mất 5V thoáng qua) thì vẫn được nạp lại ngay.
  static uint8_t lastB[2][16];
  static uint32_t lastFull[2] = {0, 0};
  static bool haveLast[2] = {false, false};
  const int ci = chipIdx(addr);
  const uint32_t nowMs = millis();
  const bool cache = (reg == 0x10);
  const bool full = !cache || !haveLast[ci] || wbForceFull[ci] || nowMs - lastFull[ci] > 500;
  wbForceFull[ci] = false;
  if (full || memcmp(b, lastB[ci], 12)) w662(addr, reg, b, 12);
  for (int i = 12; i < 16; i++) if (full || b[i] != lastB[ci][i]) w662(addr, reg + i, &b[i], 1);
  if (cache) {
    if (!haveLast[ci] || memcmp(b, lastB[ci], 16)) widthChangeMs = nowMs;
    memcpy(lastB[ci], b, 16);
    haveLast[ci] = true;
    if (full) lastFull[ci] = nowMs;
  }
}

// Đảo thứ tự đánh số LED (LED 1 ở đầu kia của hàng). Lệnh: flip 20
bool flipped[2] = {true, false};   // chip 20: LED 1 ở đầu gần (đã kiểm tra thực tế)
int physIdx(uint8_t addr, int n) { return flipped[chipIdx(addr)] ? 12 - n : n - 1; }

// AN TOÀN với nguồn BOOST: boost không hạ áp xuống dưới áp vào. Nếu quá ít LED sáng,
// áp chuỗi tụt dưới áp vào -> dòng chạy thẳng không giới hạn -> nóng/cháy.
// Luôn giữ ít nhất minOn LED sáng 100%. Dùng nguồn buck (DPS/RD) thì gõ "minon 0".
int minOn = 6;
// mirror = 1: chip 20 và 61 luôn cùng mẫu sáng (bắt buộc khi 2 dãy mắc song song chung 1 nguồn)
bool mirror = false;

bool applyWidths(uint8_t addr) {
  int full = 0;
  for (int i = 0; i < 12; i++) if (widthShadow[chipIdx(addr)][i] >= 1023) full++;
  if (full < minOn) {
    Serial.printf("TU CHOI: chip 0x%02X chi %d/12 LED WIDTH=1023, can >= %d (bao ve nguon boost).\n",
                  addr, full, minOn);
    Serial.print("[APPLYDIAG] WIDTH:");
    for (int i = 0; i < 12; ++i) Serial.printf(" %u", widthShadow[chipIdx(addr)][i]);
    Serial.println();
    return false;
  }
  writeBlock(addr, 0x10, widthShadow[chipIdx(addr)]);
  if (mirror) {                                   // 2 dãy chung 1 nguồn: luôn giống hệt nhau
    // chép theo thứ tự LED LOGIC (đã tính flip của từng chip), không chép theo vị trí switch,
    // vì 2 chip có thể đánh số switch ngược chiều nhau trên board
    int me = chipIdx(addr), o = 1 - me;
    uint8_t oAddr = o ? 0x61 : 0x20;
    for (int n = 1; n <= 12; n++) widthShadow[o][physIdx(oAddr, n)] = widthShadow[me][physIdx(addr, n)];
    writeBlock(oAddr, 0x10, widthShadow[o]);
  }
  return true;
}

void setPhaseZero(uint8_t addr) { uint16_t z[12] = {0}; writeBlock(addr, 0x00, z); }

void setAllLeds(uint8_t addr, uint16_t w) {
  uint16_t bak[12]; memcpy(bak, widthShadow[chipIdx(addr)], sizeof bak);
  for (int i = 0; i < 12; i++) widthShadow[chipIdx(addr)][i] = w;
  if (!applyWidths(addr)) memcpy(widthShadow[chipIdx(addr)], bak, sizeof bak);
}


void setLed(uint8_t addr, int n, uint16_t w) {
  if (n < 1 || n > 12) return;
  n = physIdx(addr, n) + 1;
  uint16_t old = widthShadow[chipIdx(addr)][n - 1];
  widthShadow[chipIdx(addr)][n - 1] = w;
  if (!applyWidths(addr)) widthShadow[chipIdx(addr)][n - 1] = old;
}

void chase662(uint8_t addr) {
  Serial.println("Chase: go bat ky + GUI de dung");
  setPhaseZero(addr);
  int n = 0, dir = 1;
  while (!userAbort()) {
    // "đốm tối" chạy qua lại: 1 LED tắt, 11 LED sáng (giống đèn ma trận né xe ngược chiều)
    int p = physIdx(addr, n + 1);
    for (int i = 0; i < 12; i++) widthShadow[chipIdx(addr)][i] = (i == p) ? 0 : 1023;
    if (!applyWidths(addr)) break;
    Serial.printf("  LED %d\n", n + 1);
    n += dir;
    if (n == 11 || n == 0) dir = -dir;
    delay(250);
  }
  setAllLeds(addr, 1023);
}

void breathe662(uint8_t addr) {
  if (minOn > 0) { Serial.println("breathe chi dung voi nguon buck (go 'minon 0' truoc)."); return; }
  Serial.println("Breathe: go bat ky + GUI de dung");
  setPhaseZero(addr);
  int v = 0, d = 16;
  while (!userAbort()) {
    setAllLeds(addr, v);
    v += d;
    if (v >= 1023) { v = 1023; d = -d; }
    if (v <= 0)    { v = 0;    d = -d; }
    delay(20);
  }
  setAllLeds(addr, 1023);
}

// ---------- Hiệu ứng "liếc mắt" ----------
// Một "con ngươi" rộng ~3 LED trượt mượt trái/phải, dừng lại như đang nhìn.
//  - minon > 0 (nguồn boost): con ngươi TỐI trên nền sáng (luôn >= 7 LED sáng 100%).
//  - minon = 0 (nguồn buck):  con ngươi SÁNG trên nền mờ, có thêm chớp mắt.
static bool eyeDraw(uint8_t addr, float pos, float open) {
  const uint16_t dim = 120;                    // độ sáng nền khi dùng buck
  uint16_t logical[12];
  for (int i = 0; i < 12; i++) {
    float d = fabsf(i - pos);
    float k = d < 1.2f ? 1.0f : (d < 2.4f ? (2.4f - d) / 1.2f : 0.0f);   // viền mềm
    float v = (minOn > 0) ? 1023.0f * (1.0f - k)
                          : (dim + (1023.0f - dim) * k) * open;
    logical[i] = (uint16_t)v;
  }
  for (int n = 1; n <= 12; n++) widthShadow[chipIdx(addr)][physIdx(addr, n)] = logical[n - 1];
  return applyWidths(addr);
}

static bool eyeMove(uint8_t addr, float &pos, float to, int ms) {
  float from = pos;
  int steps = ms / 15; if (steps < 1) steps = 1;
  for (int s = 1; s <= steps; s++) {
    float t = (float)s / steps;
    t = t * t * (3 - 2 * t);                    // smoothstep: nhanh giữa, chậm 2 đầu
    pos = from + (to - from) * t;
    if (!eyeDraw(addr, pos, 1.0f)) return false;
    if (Serial.available()) return false;
    delay(15);
  }
  return true;
}

static bool eyeHold(int ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)ms) { if (Serial.available()) return false; delay(10); }
  return true;
}

static bool eyeBlink(uint8_t addr, float pos) {
  if (minOn > 0) return true;                   // boost: không chớp được (sẽ tắt hết LED)
  for (int s = 10; s >= 0; s--) { eyeDraw(addr, pos, s / 10.0f); delay(12); }
  delay(60);
  for (int s = 0; s <= 10; s++) { eyeDraw(addr, pos, s / 10.0f); delay(12); }
  return !Serial.available();
}

void eye662(uint8_t addr) {
  Serial.printf("Eye (%s): go bat ky + GUI de dung\n", minOn > 0 ? "con ngươi tối - boost" : "con ngươi sáng - buck");
  setPhaseZero(addr);
  float pos = 5.5f;
  const float L = 1.5f, C = 5.5f, R = 9.5f;
  bool ok = eyeDraw(addr, pos, 1.0f);
  while (ok) {
    ok = eyeHold(900 + random(600))
      && eyeMove(addr, pos, L, 260) && eyeHold(700 + random(700))
      && eyeMove(addr, pos, C, 300) && eyeHold(500 + random(500))
      && eyeMove(addr, pos, R, 260) && eyeHold(700 + random(700))
      && eyeMove(addr, pos, C, 300)
      && (random(3) ? true : eyeBlink(addr, pos))
      && eyeHold(400)
      // liếc nhanh 2 lần sang một bên rồi về
      && eyeMove(addr, pos, random(2) ? L : R, 200) && eyeHold(350)
      && eyeMove(addr, pos, C, 220);
  }
  while (Serial.available()) Serial.read();
  setAllLeds(addr, 1023);
}

// thermOn được định nghĩa ở phần quản lý nhiệt phía dưới.
extern bool thermOn;

// ---------- FX runtime settings ----------
// fxSpeedPercent: 100 = tốc độ mặc định; 50 = chậm một nửa; 200 = nhanh gấp đôi.
// fxBrightnessPercent chỉ giảm độ sáng hiệu ứng khi buck (minOn=0). Với boost,
// các LED tối thiểu phải sáng 100% vẫn được giữ nguyên để không phá điều kiện minOn.
static int fxSpeedPercent = 100;
static int fxBrightnessPercent = 100;
static int fxLoopCount = 2;

static int fxScaledDelay(int ms) {
  if (ms < 1) ms = 1;
  int v = (ms * 100) / constrain(fxSpeedPercent, 25, 300);
  return v < 1 ? 1 : v;
}

static void fx2PrintStatus();
static bool fxDrawBoth(const float *left, const float *right, bool invLeft, bool invRight);  // khai báo trước: musicFrame dùng trước định nghĩa
static bool fxAbortRequested = false;
static char fxLiveLine[48];
static uint8_t fxLiveLen = 0;

// Nhận lệnh live trong FX. Chấp nhận LF, CR, CRLF và cả app không gửi newline
// (tự chốt dòng sau 80 ms im lặng). Tránh lỗi khác biệt Line ending giữa terminal.
static bool fxPollControls() {
  static bool skipNextLF = false;
  static uint32_t lastRxMs = 0;

  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' && skipNextLF) { skipNextLF = false; continue; }
    if (ch == '\r' || ch == '\n') {
      skipNextLF = (ch == '\r');
      fxLiveLine[fxLiveLen] = 0;
      if (fxLiveLen == 0) fxAbortRequested = true; // Enter trống = dừng
      else {
        char *arg = strchr(fxLiveLine, ' ');
        if (arg) { *arg++ = 0; while (*arg == ' ') ++arg; }
        if (!strcmp(fxLiveLine, "stop")) fxAbortRequested = true;
        else if (!strcmp(fxLiveLine, "speed") && arg && *arg) {
          fxSpeedPercent = constrain(atoi(arg), 25, 300);
          Serial.printf("[FX live] speed=%d%%\n", fxSpeedPercent);
        } else if (!strcmp(fxLiveLine, "bright") && arg && *arg) {
          fxBrightnessPercent = constrain(atoi(arg), 5, 100);
          Serial.printf("[FX live] bright=%d%%\n", fxBrightnessPercent);
          if (minOn > 0) Serial.println("[FX] boost: pixel minOn van giu 100%.");
        } else if (!strcmp(fxLiveLine, "loops") && arg && *arg) {
          fxLoopCount = constrain(atoi(arg), 1, 10);
          Serial.printf("[FX live] loops=%d (ap dung tu chu ky tiep theo)\n", fxLoopCount);
        } else if (!strcmp(fxLiveLine, "status")) fx2PrintStatus();
        else Serial.println("[FX] lenh live: speed N | bright N | loops N | status | stop");
      }
      fxLiveLen = 0;
      lastRxMs = 0;
      if (fxAbortRequested) return true;
    } else {
      skipNextLF = false;
      if (fxLiveLen < sizeof(fxLiveLine) - 1) fxLiveLine[fxLiveLen++] = ch;
      lastRxMs = millis();
    }
  }

  // Một số Serial Monitor gửi text nhưng không gửi ký tự kết thúc dòng.
  if (fxLiveLen && lastRxMs && millis() - lastRxMs >= 80) {
    fxLiveLine[fxLiveLen] = 0;
    char *arg = strchr(fxLiveLine, ' ');
    if (arg) { *arg++ = 0; while (*arg == ' ') ++arg; }
    if (!strcmp(fxLiveLine, "stop")) fxAbortRequested = true;
    else if (!strcmp(fxLiveLine, "speed") && arg && *arg) {
      fxSpeedPercent = constrain(atoi(arg), 25, 300);
      Serial.printf("[FX live] speed=%d%%\n", fxSpeedPercent);
    } else if (!strcmp(fxLiveLine, "bright") && arg && *arg) {
      fxBrightnessPercent = constrain(atoi(arg), 5, 100);
      Serial.printf("[FX live] bright=%d%%\n", fxBrightnessPercent);
      if (minOn > 0) Serial.println("[FX] boost: pixel minOn van giu 100%.");
    } else if (!strcmp(fxLiveLine, "loops") && arg && *arg) {
      fxLoopCount = constrain(atoi(arg), 1, 10);
      Serial.printf("[FX live] loops=%d (ap dung tu chu ky tiep theo)\n", fxLoopCount);
    } else if (!strcmp(fxLiveLine, "status")) fx2PrintStatus();
    else Serial.println("[FX] lenh live: speed N | bright N | loops N | status | stop");
    fxLiveLen = 0;
    lastRxMs = 0;
  }
  return fxAbortRequested;
}

// =================== BỘ HIỆU ỨNG ===================
// Mỗi hiệu ứng vẽ k[i] (0..1) theo thứ tự LED logic (sau flip).
//  - buck (minon 0): k = độ sáng thật, nền 0.
//  - boost (minon>0): hiệu ứng dạng "chấm sáng" (inv=true) được đảo thành chấm tối trên nền sáng;
//    mọi hiệu ứng đều bị ép >= minOn LED sáng 100% để bảo vệ nguồn boost.
static bool fxDraw(uint8_t addr, const float *k, bool inv) {
  float v[12];
  for (int i = 0; i < 12; i++) {
    float x = k[i] < 0 ? 0 : (k[i] > 1 ? 1 : k[i]);
    v[i] = (minOn > 0 && inv) ? 1.0f - x : x;
  }
  if (minOn > 0) {                       // ép đủ LED sáng 100% để bảo vệ nguồn boost
    int full = 0; for (int i = 0; i < 12; i++) if (v[i] >= 0.999f) full++;
    while (full < minOn) {
      int best = -1; for (int i = 0; i < 12; i++) if (v[i] < 0.999f && (best < 0 || v[i] > v[best])) best = i;
      v[best] = 1.0f; full++;
    }
  }
  const float brightness = constrain(fxBrightnessPercent, 5, 100) / 100.0f;
  for (int n = 1; n <= 12; n++) {
    float x = v[n - 1];
    if (minOn == 0 || x < 0.999f) x *= brightness;
    // Keep the minOn threshold consistent with applyWidths(): any channel
    // classified as full by v[] (>= 0.999) must encode to exactly 1023.
    // Otherwise gamma conversion can turn e.g. 0.9995 into 1021 and cause
    // fullV >= minOn but fullShadow < minOn.
    uint16_t width = (x >= 0.999f) ? 1023u : (uint16_t)(x * x * 1023.0f);
    widthShadow[chipIdx(addr)][physIdx(addr, n)] = width; // gamma ~2
  }
  bool ok = applyWidths(addr);
  if (!ok) {
    int fullV = 0, fullShadow = 0;
    for (int i = 0; i < 12; ++i) {
      if (v[i] >= 0.999f) ++fullV;
      if (widthShadow[chipIdx(addr)][i] >= 1023) ++fullShadow;
    }
    Serial.printf("[FXDIAG] addr=0x%02X inv=%u minOn=%d bright=%d thermScale=%u%% fullV=%d fullShadow=%d\n",
                  addr, inv ? 1 : 0, minOn, fxBrightnessPercent,
                  (unsigned)(thermScale * 100.0f), fullV, fullShadow);
    Serial.print("[FXDIAG] WIDTH:");
    for (int i = 0; i < 12; ++i) Serial.printf(" %u", widthShadow[chipIdx(addr)][i]);
    Serial.println();
  }
  return ok;
}

// =================== MUSIC VISUALIZER V5 ===================
// Nhận 4 dải điều khiển 0..255 từ giao diện BLE:
// music <bass> <mid> <treble> <beat> [mode 0-3]   (0 = quét ngược chiều, 1 = chớp, 2 = chạy, 3 = vẽ VU)
// Renderer tạo chuyển động trực tiếp trên ESP, không gửi lệnh all riêng lẻ.
// fxDraw() vẫn giữ flip, minOn, thermScale và kiểm tra WIDTH hiện có.
// ---- Music V6: thêm 3 kiểu vẽ trên dải 24 LED (chip 20 = LED 0..11, chip 61 = LED 12..23) ----
//   mode 1 = Chớp : cả hai chip bật sáng theo nhịp trống rồi tắt nhanh về nền
//   mode 2 = Chạy : đầu sáng chạy qua lại 24 LED, đuôi mờ dần; bass/mid làm nhanh, nhịp trống đảo chiều
//   mode 3 = Vẽ   : thanh VU mọc từ chỗ nối hai chip ra hai đầu, có chấm đỉnh rơi xuống
// Vẫn đi qua fxDrawBoth() -> fxDraw(): giữ flip, minOn, thermScale, fxBrightness như cũ.
static float musicS[24];
static float musicPos = 0, musicDir = 1, musicPeak = 0, musicFlash = 0;
static uint32_t musicLastMs = 0, musicFlipMs = 0;
static uint8_t musicLastMode = 0;

static void musicDot(float *s, float p, float v) {        // vẽ điểm sáng nội suy giữa 2 LED
  int i = (int)floorf(p); float f = p - i;
  if (i >= 0 && i < 24) s[i] = fmaxf(s[i], v * (1.0f - f));
  if (i + 1 >= 0 && i + 1 < 24) s[i + 1] = fmaxf(s[i + 1], v * f);
}
// Nền mờ hơi nghiêng về giữa: khi boost ép minOn LED sáng 100% thì các LED gần chỗ nối được chọn, đối xứng hai bên.
// 0.03 cũ qua gamma (x²) chỉ còn ~1/1023 = tắt hẳn. 0.13 -> WIDTH ~17-20, thấy rõ là nền mờ.
static float musicFloor(int i) { return 0.13f + 0.02f * (1.0f - fabsf(i - 11.5f) / 11.5f); }
// Giới hạn chớp toàn dải <= 3 lần/giây (chớp 3-30 Hz có thể gây khó chịu / co giật ở người nhạy cảm ánh sáng).
static const uint32_t MUSIC_FLASH_GAP_MS = 334;
static uint32_t musicFlashMs = 0;

static bool musicStripFrame(uint8_t bass, uint8_t mid, uint8_t treble, uint8_t beat, uint8_t mode) {
  const float b = bass / 255.0f, m = mid / 255.0f, h = treble / 255.0f, hit = beat / 255.0f;
  const uint32_t now = millis();
  float dt = (now - musicLastMs) * 0.001f;
  musicLastMs = now;
  if (dt > 0.25f) dt = 0.08f;                              // lần đầu / sau khi nghỉ lâu
  if (dt < 0.005f) dt = 0.005f;
  if (mode != musicLastMode) {                             // đổi kiểu: xoá trạng thái cũ
    memset(musicS, 0, sizeof musicS);
    musicPos = 0; musicDir = 1; musicPeak = 0; musicFlash = 0; musicLastMode = mode;
  }

  if (mode == 1) {                                         // ---- CHỚP ----
    musicFlash = fmaxf(musicFlash - dt * 12.0f, 0.0f);     // tắt trong ~80 ms
    if (hit > 0.25f && now - musicFlashMs >= MUSIC_FLASH_GAP_MS) { musicFlash = 1.0f; musicFlashMs = now; }
    const float lvl = fmaxf(musicFloor(0) + 0.12f * b, musicFlash);
    for (int i = 0; i < 24; ++i) musicS[i] = lvl;
    if (minOn > 0) {                                       // boost: lõi minOn LED giữa mỗi chip luôn 100%, phần còn lại mới chớp
      const int n = minOn > 12 ? 12 : minOn, st = (12 - n) / 2;
      for (int c = 0; c < 2; ++c)
        for (int i = 0; i < n; ++i) musicS[c * 12 + st + i] = 1.0f;
    }
  } else if (mode == 2) {                                  // ---- CHẠY ----
    const float keep = expf(-7.5f * dt);                   // đuôi mờ theo thời gian thật, không phụ thuộc fps
    for (int i = 0; i < 24; ++i) musicS[i] = fmaxf(musicS[i] * keep, musicFloor(i));
    if (hit > 0.25f && now - musicFlipMs > 250) { musicDir = -musicDir; musicFlipMs = now; }
    const float spd = 6.0f + 24.0f * m + 16.0f * b;        // LED mỗi giây
    const int n = (int)(spd * dt / 0.5f) + 1;              // đóng dấu mỗi <= 0.5 LED để vệt liền
    const float sub = spd * dt / n;
    for (int j = 0; j < n; ++j) {
      musicPos += musicDir * sub;
      if (musicPos >= 23.0f) { musicPos = 23.0f; musicDir = -1.0f; }
      if (musicPos <= 0.0f)  { musicPos = 0.0f;  musicDir = 1.0f; }
      musicDot(musicS, musicPos, 1.0f);
    }
    if (hit > 0.25f) { musicDot(musicS, musicPos - 1.0f, 0.8f); musicDot(musicS, musicPos + 1.0f, 0.8f); }
  } else if (mode == 5) {                                  // ---- LASER ----
    // Tia mảnh, nét, nền tối như máy quét laser: mỗi hàng 1 tia quét hình sin (hàng dưới ngược pha nên 2 tia cắt chéo),
    // đuôi sao chổi ~150 ms, nền tối hẳn (không có nền mờ) cho tương phản cao.
    // Tia đi qua mọi LED nằm giữa 2 khung (không nhảy cóc) nên quét nhanh vẫn liền nét.
    // Nhịp trống: bắn "quạt tia" từ giữa ra 2 mép. Treble: tia chớp nhỏ nhấp nháy.
    const float keep = expf(-dt / 0.15f);
    for (int i = 0; i < 24; ++i) musicS[i] *= keep;
    // Tốc độ quét: nhạc nhẹ quét chậm (~0.15 vòng/s), nhạc mạnh nhanh; lọc mượt để không giật khi nhạc đổi đột ngột.
    static float lzW = 1.0f;
    const float wTarget = 0.9f + 8.0f * m + 6.0f * b;         // rad/s
    lzW += (wTarget - lzW) * (1.0f - expf(-dt / 0.35f));
    const float w = lzW;
    const float p0 = musicPos;                               // musicPos = pha quét
    musicPos += w * dt;
    if (musicPos > 6.2831853f) musicPos -= 6.2831853f;
    const float span = musicPos >= p0 ? musicPos - p0 : musicPos + 6.2831853f - p0;
    const int steps = 1 + (int)(span / 0.12f);               // đóng dấu dày để tia liền
    for (int j = 1; j <= steps; ++j) {
      const float ph = p0 + span * j / steps;
      const float fade = 0.55f + 0.45f * j / steps;          // dấu cũ trong khung mờ hơn = vệt mờ dần
      musicDot(musicS,      5.5f + 5.5f * sinf(ph), fade);               // hàng trên
      musicDot(musicS + 12, 5.5f + 5.5f * sinf(ph + 3.1415927f), fade);  // hàng dưới, ngược pha
    }
    // quạt tia: tối đa 6 hạt bay từ giữa ra mép
    static float lzPos[6]; static float lzVel[6]; static bool lzOn[6];
    if (hit > 0.25f && now - musicFlashMs >= MUSIC_FLASH_GAP_MS) {
      musicFlashMs = now;
      const float v[3] = {18.0f, 26.0f, 36.0f};              // 3 tia mỗi phía, tốc độ khác nhau -> xòe quạt
      for (int k = 0; k < 6; ++k) { lzOn[k] = true; lzPos[k] = 5.5f; lzVel[k] = (k < 3 ? -1.0f : 1.0f) * v[k % 3]; }
    }
    for (int k = 0; k < 6; ++k) {
      if (!lzOn[k]) continue;
      const float a = lzPos[k];
      lzPos[k] += lzVel[k] * dt;
      if (lzPos[k] < -0.5f || lzPos[k] > 11.5f) { lzOn[k] = false; continue; }
      const int n = 1 + (int)(fabsf(lzPos[k] - a) / 0.5f);
      for (int j = 1; j <= n; ++j) {
        const float q = a + (lzPos[k] - a) * j / n;
        musicDot(musicS, q, 1.0f); musicDot(musicS + 12, q, 1.0f);
      }
    }
    if (h > 0.35f && random(100) < (int)(h * 60)) {          // lấp lánh treble
      const int k = random(24);
      musicS[k] = fmaxf(musicS[k], 0.5f + 0.5f * h);
    }
  } else if (mode == 4) {                                  // ---- PHÂN VAI (theo từng hàng 12 LED, 2 hàng giống nhau) ----
    // bass: vầng sáng giữa hàng, rộng theo bass · mid: cặp chấm chạy từ giữa ra hai mép
    // treble: lấp lánh ở 3 LED mỗi mép · beat: giữa hàng lóe sáng (giới hạn <= 3 lần/giây)
    // Bật nhanh, tắt dần ~250 ms. Vẽ theo hàng nên mirror 1 hay 0 nhìn đều đúng.
    const float keep = expf(-dt / 0.25f);
    float row[12];
    for (int i = 0; i < 12; ++i) row[i] = fmaxf(musicS[i] * keep, musicFloor(i));
    const float w = 0.6f + 3.4f * b;                         // nửa bề rộng vầng bass (LED)
    for (int i = 0; i < 12; ++i) {
      const float d = fabsf(i - 5.5f);
      if (d < w) row[i] = fmaxf(row[i], (0.35f + 0.65f * b) * (1.0f - 0.5f * d / w));
    }
    musicPos += (2.0f + 14.0f * m) * dt;                     // LED/giây, từ giữa ra mép rồi quay lại giữa
    if (musicPos > 5.5f) musicPos -= 5.5f;
    if (m > 0.08f) { musicDot(row, 5.5f + musicPos, 0.5f + 0.5f * m); musicDot(row, 5.5f - musicPos, 0.5f + 0.5f * m); }
    if (h > 0.15f) {
      const int k = random(3), k2 = 11 - random(3);          // 1 LED ngẫu nhiên ở mỗi mép
      row[k] = fmaxf(row[k], 0.4f + 0.6f * h);
      row[k2] = fmaxf(row[k2], 0.4f + 0.6f * h);
    }
    if (hit > 0.25f && now - musicFlashMs >= MUSIC_FLASH_GAP_MS) {
      musicFlashMs = now;
      for (int i = 3; i <= 8; ++i) row[i] = 1.0f;
    }
    for (int i = 0; i < 12; ++i) { musicS[i] = row[i]; musicS[12 + i] = row[i]; }
  } else {                                                 // ---- VẼ (VU từ giữa) ----
    float e = 0.55f * b + 0.30f * m + 0.15f * h + 0.35f * hit;
    e = fminf(1.0f, e * 1.3f);
    const float len = e * 12.0f;                           // số LED mỗi bên
    musicPeak = fmaxf(len, musicPeak - 7.0f * dt);
    for (int i = 0; i < 24; ++i) {
      const float d = fabsf(i - 11.5f) - 0.5f;             // 0 = hai LED sát chỗ nối, 11 = hai đầu
      float v = fminf(1.0f, fmaxf(0.0f, len - d)) * (1.0f - 0.30f * d / 11.0f);
      if (musicPeak > 0.5f && fabsf(d - musicPeak) < 0.6f) v = 1.0f;   // chấm đỉnh
      musicS[i] = fmaxf(v, musicFloor(i));
    }
  }

  const bool ok = fxDrawBoth(musicS, musicS + 12, false, false);
  thermalCheck();
  return ok;
}

static bool musicFrame(uint8_t bass, uint8_t mid, uint8_t treble, uint8_t beat, uint8_t mode) {
  if (mode != 0) return musicStripFrame(bass, mid, treble, beat, mode);
  musicLastMode = 0;
  const float b = bass / 255.0f;
  const float m = mid / 255.0f;
  const float h = treble / 255.0f;
  const float hit = beat / 255.0f;
  const float t = millis() * 0.001f;
  float left[12], right[12];

  for (int i = 0; i < 12; ++i) {
    // Hai cụm quét ngược chiều; bass làm vệt rộng hơn, mid điều khiển tốc độ.
    const float speed = 0.65f + 1.25f * m + 0.35f * b;
    const float phaseL = t * speed;
    const float phaseR = -t * speed + 0.7f;
    const float pL = 5.5f + 5.15f * sinf(phaseL);
    const float pR = 5.5f + 5.15f * sinf(phaseR);
    const float width = 1.15f + 1.65f * b;
    const float dL = fabsf((float)i - pL);
    const float dR = fabsf((float)i - pR);
    const float barL = expf(-(dL * dL) / (width * width));
    const float barR = expf(-(dR * dR) / (width * width));

    // Treble tạo gợn nhỏ; beat tạo cú nhấn sáng tức thời quanh vệt chạy.
    const float sparkle = 0.5f + 0.5f * sinf(t * (8.0f + 18.0f * h) + i * 1.7f);
    const float beatL = hit * expf(-(dL * dL) / 5.0f);
    const float beatR = hit * expf(-(dR * dR) / 5.0f);

    left[i]  = musicFloor(i) + barL * (0.30f + 0.48f * b + 0.18f * m)
                       + h * sparkle * 0.20f + beatL * 0.45f;
    right[i] = musicFloor(12 + i) + barR * (0.30f + 0.48f * b + 0.18f * m)
                       + h * (1.0f - sparkle) * 0.20f + beatR * 0.45f;

    if (left[i] > 1.0f) left[i] = 1.0f;
    if (right[i] > 1.0f) right[i] = 1.0f;
  }

  const bool ok = fxDrawBoth(left, right, false, false);
  thermalCheck();
  return ok;
}

static bool fxWait(int ms) {
  uint32_t t = millis(); uint32_t waitMs = (uint32_t)fxScaledDelay(ms);
  while (millis() - t < waitMs) { if (fxPollControls()) return false; delay(2); }
  thermalCheck(); return true;
}
static float bump(float i, float c, float w) { float d = fabsf(i - c); return d >= w ? 0 : 1 - d / w; }

// ---------- FX MIX cho CẢ HAI chip (0x20 + 0x61) ----------
// Giữ nguyên bộ vẽ hiện có: fxDraw() vẫn áp dụng flip, minOn và thermScale.
// Mỗi frame ghi lần lượt hai chip; không thay đổi giao thức/địa chỉ thanh ghi.
static bool fxDrawBoth(const float *left, const float *right, bool invLeft, bool invRight) {
  // mirror=1 nghĩa là hai chuỗi phải cùng mẫu (ví dụ dùng chung nguồn boost).
  // Khi đó chỉ vẽ chip 20; applyWidths() tự đồng bộ sang chip 61.
  if (mirror) {
    // Hai dãy buộc giống nhau: gộp nửa phải vào nửa trái (lấy max) để hiệu ứng dải 24 LED
    // (music mode 2/3, quét ngược chiều...) không bị mất nửa phải.
    if (invLeft != invRight) return fxDraw(0x20, left, invLeft);
    float merged[12];
    for (int i = 0; i < 12; ++i) merged[i] = fmaxf(left[i], right[i]);
    return fxDraw(0x20, merged, invLeft);
  }
  if (!fxDraw(0x20, left, invLeft)) return false;
  if (!fxDraw(0x61, right, invRight)) return false;
  return true;
}

static bool fxWaitBoth(int ms) {
  uint32_t t0 = millis();
  uint32_t waitMs = (uint32_t)fxScaledDelay(ms);
  while (millis() - t0 < waitMs) {
    if (fxPollControls()) return false;
    thermalCheck();
    delay(2);
  }
  return true;
}

// 1) Matrix startup: hai hàng bung sáng từ tâm ra, sau đó sweep đối pha.
static bool fx2Startup() {
  float a[12], b[12];
  for (int s = 0; s <= 30; ++s) {
    float radius = (s / 30.0f) * 6.5f;
    for (int i = 0; i < 12; ++i) a[i] = b[i] = (fabsf(i - 5.5f) <= radius) ? 1.0f : 0.0f;
    if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(24)) return false;
  }
  for (int s = 0; s <= 44; ++s) {
    float c = -2.0f + s * 0.36f;
    for (int i = 0; i < 12; ++i) {
      a[i] = 1.0f - bump(i, c, 2.0f) * 0.85f;
      b[i] = 1.0f - bump(i, 11.0f - c, 2.0f) * 0.85f;
    }
    if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(18)) return false;
  }
  for (int i = 0; i < 12; ++i) a[i] = b[i] = 1.0f;
  return fxDrawBoth(a, b, false, false) && fxWaitBoth(500);
}

// 2) Dual scanner: điểm quét ở hai chip chạy ngược chiều, đuôi mờ.
static bool fx2Dual(int cycles) {
  float ta[12] = {0}, tb[12] = {0}, a[12], b[12];
  float p = 0.0f;
  int dir = 1;
  for (int f = 0; f < cycles * 44; ++f) {
    for (int i = 0; i < 12; ++i) { ta[i] *= 0.72f; tb[i] *= 0.72f; }
    int ia = (int)(p + 0.5f);
    int ib = 11 - ia;
    if (ia < 0) ia = 0;
    if (ia > 11) ia = 11;
    if (ib < 0) ib = 0;
    if (ib > 11) ib = 11;
    ta[ia] = 1.0f; tb[ib] = 1.0f;
    for (int i = 0; i < 12; ++i) { a[i] = ta[i]; b[i] = tb[i]; }
    // Bright scanner on dark background. Keep inv=false; inv=true makes
    // fxDraw() invert the pattern into a dark notch on a bright background
    // whenever minOn boost protection is enabled.
    if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(26)) return false;
    p += dir * 0.5f;
    if (p >= 11.0f) { p = 11.0f; dir = -1; }
    if (p <= 0.0f) { p = 0.0f; dir = 1; }
  }
  return true;
}

// 3) Meteor: vệt sáng chạy xuyên hai hàng, hàng thứ hai trễ pha.
static bool fx2Meteor(int durationMs) {
  float a[12], b[12];
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)durationMs) {
    float t = (millis() - t0) * 0.010f;
    float ca = fmodf(t, 16.0f) - 2.0f;
    float cb = fmodf(t + 5.0f, 16.0f) - 2.0f;
    for (int i = 0; i < 12; ++i) {
      a[i] = bump(i, ca, 3.4f);
      b[i] = bump(i, cb, 3.4f);
    }
    if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(22)) return false;
  }
  return true;
}

// 4) Double pulse: hai nhịp sáng nhanh, hai chip lệch pha nhẹ.
static bool fx2Pulse(int rounds) {
  float a[12], b[12];
  for (int r = 0; r < rounds; ++r) {
    for (int s = 0; s <= 18; ++s) {
      float v = s / 18.0f;
      for (int i = 0; i < 12; ++i) {
        float edge = 0.72f + 0.28f * (1.0f - fabsf(i - 5.5f) / 8.0f);
        a[i] = v * edge;
        b[i] = (s < 4 ? 0.0f : ((s - 4) / 14.0f)) * edge;
      }
      if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(14)) return false;
    }
    for (int s = 18; s >= 0; --s) {
      float v = s / 18.0f;
      for (int i = 0; i < 12; ++i) a[i] = b[i] = v;
      if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(12)) return false;
    }
    if (!fxWaitBoth(180)) return false;
    for (int s = 0; s <= 18; ++s) {
      float v = s / 18.0f;
      for (int i = 0; i < 12; ++i) a[i] = b[i] = v;
      if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(12)) return false;
    }
    for (int s = 18; s >= 0; --s) {
      float v = s / 18.0f;
      for (int i = 0; i < 12; ++i) a[i] = b[i] = v;
      if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(12)) return false;
    }
    if (!fxWaitBoth(420)) return false;
  }
  return true;
}

// 5) Cross: vùng tối/điểm nhấn giao nhau giữa hai hàng.
static bool fx2Cross(int cycles) {
  float a[12], b[12];
  for (int s = 0; s < cycles * 48; ++s) {
    float p = fmodf(s * 0.25f, 22.0f);
    float ca = p <= 11.0f ? p : 22.0f - p;
    float cb = 11.0f - ca;
    for (int i = 0; i < 12; ++i) {
      a[i] = bump(i, ca, 2.8f);
      b[i] = bump(i, cb, 2.8f);
    }
    if (!fxDrawBoth(a, b, true, true) || !fxWaitBoth(24)) return false;
  }
  return true;
}

// 6) Theater: từng cặp LED bật lần lượt, hai chip lệch pha để tạo chiều sâu.
static bool fx2Theater(int cycles) {
  float a[12], b[12];
  for (int c = 0; c < cycles; ++c) {
    for (int step = 0; step < 12; ++step) {
      for (int i = 0; i < 12; ++i) {
        a[i] = (i == step || i == ((step + 1) % 12)) ? 1.0f : 0.0f;
        int j = (step + 6) % 12;
        b[i] = (i == j || i == ((j + 1) % 12)) ? 1.0f : 0.0f;
      }
      if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(65)) return false;
    }
  }
  return true;
}

// 7) Twin Wave: hai sóng sin lệch pha 180 độ.
static bool fx2Wave(int durationMs) {
  float a[12], b[12];
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)durationMs) {
    float t = (millis() - t0) * 0.006f;
    for (int i = 0; i < 12; ++i) {
      a[i] = 0.12f + 0.88f * (0.5f + 0.5f * sinf(i * 0.62f - t));
      b[i] = 0.12f + 0.88f * (0.5f + 0.5f * sinf(i * 0.62f - t + 3.14159f));
    }
    if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(24)) return false;
  }
  return true;
}

// 8) Center Sweep: hai dải sáng quét từ tâm ra ngoài rồi quay về.
static bool fx2CenterSweep(int cycles) {
  float a[12], b[12];
  for (int f = 0; f < cycles * 48; ++f) {
    int phase = f % 24;
    float radius = (phase <= 12 ? phase : 24 - phase) * 0.55f;
    for (int i = 0; i < 12; ++i) {
      float d = fabsf(i - 5.5f);
      a[i] = 1.0f - bump(d, radius, 1.8f) * 0.9f;
      b[i] = 1.0f - bump(d, 5.5f - radius, 1.8f) * 0.9f;
    }
    if (!fxDrawBoth(a, b, false, false) || !fxWaitBoth(25)) return false;
  }
  return true;
}

// =================== FX2 MỚI: comet / bounce / heart / fire / ripple / cradle / domino / rpm ===================
// Coi 2 chip là MỘT dải 24 LED: LED 0..11 = chip 0x20, LED 12..23 = chip 0x61.
// (đảo chiều từng chip bằng "flip <chip>"). Khi mirror=1 chỉ chip 0x20 được vẽ -> dùng "mirror 0" để thấy đủ 24 LED.
// Tất cả đều là "chấm sáng trên nền tối" (inv=false), đi qua fxDraw() nên vẫn tuân minOn/thermScale/bright.
static bool fx2DrawStrip(const float *s) { return fxDrawBoth(s, s + 12, false, false); }
static float fx2Gauss(float t, float c, float w) { float d = (t - c) / w; return expf(-d * d); }
static void fx2Dot(float *s, float p, float v) {        // vẽ điểm sáng nội suy giữa 2 LED
  int i0 = (int)floorf(p); float f = p - i0;
  if (i0 >= 0 && i0 < 24) s[i0] = fmaxf(s[i0], v * (1.0f - f));
  if (i0 + 1 >= 0 && i0 + 1 < 24) s[i0 + 1] = fmaxf(s[i0 + 1], v * f);
}

// 1) Comet: đầu sáng + đuôi mờ dần kiểu mũ, chạy suốt 24 LED, chậm lại ở hai đầu.
static bool fx2Comet(int durationMs) {
  float s[24] = {0}, p = 0, dir = 1;
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)durationMs) {
    for (int i = 0; i < 24; ++i) s[i] *= 0.80f;
    fx2Dot(s, p, 1.0f);
    if (!fx2DrawStrip(s) || !fxWaitBoth(16)) return false;
    float edge = fminf(p, 23.0f - p);
    p += dir * (0.25f + 0.55f * fminf(edge / 6.0f, 1.0f));
    if (p >= 23.0f) { p = 23.0f; dir = -1; }
    if (p <= 0.0f)  { p = 0.0f;  dir = 1; }
  }
  return true;
}

// 2) Bouncing ball: rơi từ LED 0 xuống LED 23 có trọng lực, nảy giảm dần rồi nằm im.
static bool fx2Bounce(int rounds) {
  float s[24];
  for (int r = 0; r < rounds; ++r) {
    memset(s, 0, sizeof s);
    float x = 0, v = 0; int rest = 0;
    for (int f = 0; f < 700 && rest < 14; ++f) {
      v += 0.035f; x += v;
      if (x >= 23.0f) {
        x = 23.0f; v = -v * 0.74f;
        if (fabsf(v) < 0.14f) v = 0;
        else { s[22] = fmaxf(s[22], 0.55f); s[21] = fmaxf(s[21], 0.25f); }   // tia lửa khi chạm đất
      }
      if (x >= 22.99f && v == 0) ++rest;
      for (int i = 0; i < 24; ++i) s[i] *= 0.55f;
      fx2Dot(s, x, 1.0f);
      if (!fx2DrawStrip(s) || !fxWaitBoth(16)) return false;
    }
    if (!fxWaitBoth(350)) return false;
  }
  return true;
}

// 3) Heartbeat lub-dub: hai nhịp đập rồi nghỉ, sáng tỏa từ tâm (giữa 2 chip) ra hai đầu.
static bool fx2Heart(int beats) {
  float s[24];
  for (int b = 0; b < beats; ++b) {
    for (int t = 0; t < 1000; t += 20) {
      float env = fmaxf(fx2Gauss(t, 90, 45), 0.75f * fx2Gauss(t, 310, 55));
      for (int i = 0; i < 24; ++i) {
        float d = fabsf(i - 11.5f) / 11.5f;
        s[i] = 0.04f + fminf(1.0f, fmaxf(0.0f, env * 1.5f - d * 0.6f));
      }
      if (!fx2DrawStrip(s) || !fxWaitBoth(20)) return false;
    }
  }
  return true;
}

// 4) Fire flicker: mỗi LED tự nhấp nháy ngẫu nhiên, lọc mượt + hòa lan sang LED bên cạnh.
static bool fx2Fire(int durationMs) {
  float h[24], t[24], s[24];
  for (int i = 0; i < 24; ++i) h[i] = 0.3f;
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)durationMs) {
    for (int i = 0; i < 24; ++i) {
      t[i] = 0.15f + 0.85f * (random(1000) / 1000.0f);
      if (random(12) == 0) t[i] = 1.0f;
    }
    for (int i = 0; i < 24; ++i) {
      float l = t[i > 0 ? i - 1 : i], r = t[i < 23 ? i + 1 : i];
      h[i] += ((2 * t[i] + l + r) * 0.25f - h[i]) * 0.30f;
      s[i] = fminf(1.0f, h[i] * 1.25f);   // bù do lọc làm đỉnh thấp
    }
    if (!fx2DrawStrip(s) || !fxWaitBoth(28)) return false;
  }
  return true;
}

// 5) Ripple: gợn sóng lan từ tâm ra hai đầu, vòng sau mờ hơn.
static bool fx2Ripple(int durationMs) {
  float s[24];
  uint32_t t0 = millis(); int f = 0;
  while (millis() - t0 < (uint32_t)durationMs) {
    float t = f++ * 0.028f;
    for (int i = 0; i < 24; ++i) {
      float d = fabsf(i - 11.5f), v = 0;
      for (int j = 0; j < 4; ++j) {
        float age = fmodf(t + j * 0.55f, 2.2f);
        float r = age * 6.0f;
        v += bump(d, r, 1.6f) * fmaxf(0.0f, 1.0f - r / 12.5f);
      }
      s[i] = v;
    }
    if (!fx2DrawStrip(s) || !fxWaitBoth(28)) return false;
  }
  return true;
}

// 6) Newton's cradle: 6 "bi" nằm giữa dải, bi đầu bay ra rồi quay lại, đập bi cuối bay ngược lại.
static bool fx2Cradle(int cycles) {
  const float PI_ = 3.14159265f, A = 8.0f;
  float s[24], tr[24] = {0};
  for (int c = 0; c < cycles; ++c) {
    for (int f = 0; f < 120; ++f) {
      float ph = f * PI_ / 60.0f;
      bool left = ph < PI_;
      float d = A * sinf(left ? ph : ph - PI_);
      float pos = left ? (9.0f - d) : (14.0f + d);
      for (int i = 0; i < 24; ++i) { s[i] = (i >= 9 && i <= 14) ? 0.40f : 0.0f; tr[i] *= 0.60f; }
      fx2Dot(tr, pos, 1.0f);
      for (int i = 0; i < 24; ++i) s[i] = fmaxf(s[i], tr[i]);
      if (!fx2DrawStrip(s) || !fxWaitBoth(20)) return false;
    }
  }
  return true;
}

// 7) Domino: đổ lần lượt từ LED 0 đến 23, rồi dựng ngược lại.
static bool fx2Domino(int rounds) {
  float s[24];
  for (int r = 0; r < rounds; ++r) {
    for (int dir = 0; dir < 2; ++dir) {
      for (float front = -2.0f; front <= 25.0f; front += 0.5f) {
        for (int i = 0; i < 24; ++i) {
          float pos = dir == 0 ? (float)i : (float)(23 - i);
          float fall = fminf(1.0f, fmaxf(0.0f, front - pos));
          float from = dir == 0 ? 0.60f : 0.08f, to = dir == 0 ? 0.08f : 0.60f;
          s[i] = from + (to - from) * fall + bump(pos, front, 1.4f) * 0.4f;
        }
        if (!fx2DrawStrip(s) || !fxWaitBoth(32)) return false;
      }
      if (!fxWaitBoth(250)) return false;
    }
  }
  return true;
}

// 8) Rpm: vòng tua đầy dần, chạm redline thì chớp, nhả ga về cầm chừng; vòng chẵn chỉ lên 17/24.
static bool fx2Rpm(int revs) {
  float s[24];
  for (int r = 0; r < revs; ++r) {
    const float peak = (r % 2 == 0) ? 24.0f : 17.0f;
    for (int f = 0; f <= 70; ++f) {
      float level = 3.0f + (peak - 3.0f) * powf(f / 70.0f, 1.7f);
      for (int i = 0; i < 24; ++i) s[i] = fminf(1.0f, fmaxf(0.0f, level - i));
      if (!fx2DrawStrip(s) || !fxWaitBoth(20)) return false;
    }
    if (peak >= 24.0f) {
      for (int k = 0; k < 6; ++k) {
        for (int i = 0; i < 24; ++i) s[i] = (k % 2 == 0) ? 0.0f : 1.0f;
        if (!fx2DrawStrip(s) || !fxWaitBoth(60)) return false;
      }
    }
    for (int f = 0; f <= 40; ++f) {
      float level = 3.0f + (peak - 3.0f) * expf(-f / 9.0f);
      for (int i = 0; i < 24; ++i) s[i] = fminf(1.0f, fmaxf(0.0f, level - i));
      if (!fx2DrawStrip(s) || !fxWaitBoth(22)) return false;
    }
    if (!fxWaitBoth(400)) return false;
  }
  return true;
}

// Spectacle: chạy lần lượt cả 8 hiệu ứng mới.
static bool fx2Spectacle() {
  return fx2Comet(3500) && fx2Bounce(2) && fx2Heart(4) && fx2Fire(4000)
      && fx2Ripple(4500) && fx2Cradle(2) && fx2Domino(1) && fx2Rpm(2);
}

// Finale: chuỗi tổng hợp; mỗi bước đều có thể dừng bằng phím Enter.
static bool fx2Finale() {
  return fx2Startup() && fx2Dual(fxLoopCount) && fx2Meteor(2200)
      && fx2Cross(fxLoopCount) && fx2Theater(2) && fx2Wave(1800)
      && fx2CenterSweep(2) && fx2Pulse(2) && fx2Startup();
}

static void fx2PrintStatus() {
  Serial.printf("FX status: speed=%d%% bright=%d%% loops=%d minOn=%d therm=%d thermScale=%d%% mirror=%d\n",
                fxSpeedPercent, fxBrightnessPercent, fxLoopCount, minOn,
                thermOn ? 1 : 0, (int)(thermScale * 100), mirror ? 1 : 0);
  if (minOn > 0 && fxBrightnessPercent < 100)
    Serial.println("Luu y: brightness duoc ap dung cho cac pixel khong thuoc nhom minOn; LED bao ve boost van giu 100%.");
}

static void fxRunBoth(const char *name) {
  if (!strcmp(name, "status")) { fx2PrintStatus(); return; }
  const bool known = !strcmp(name, "startup") || !strcmp(name, "dual") ||
    !strcmp(name, "meteor") || !strcmp(name, "pulse") || !strcmp(name, "cross") ||
    !strcmp(name, "theater") || !strcmp(name, "wave") || !strcmp(name, "center") ||
    !strcmp(name, "finale") || !strcmp(name, "mix") || !strcmp(name, "demo") ||
    !strcmp(name, "comet") || !strcmp(name, "bounce") || !strcmp(name, "heart") ||
    !strcmp(name, "fire") || !strcmp(name, "ripple") || !strcmp(name, "cradle") ||
    !strcmp(name, "domino") || !strcmp(name, "rpm") || !strcmp(name, "spectacle");
  if (!known) {
    Serial.println("fx2: startup|dual|meteor|pulse|cross|theater|wave|center|comet|bounce|heart|fire|ripple|cradle|domino|rpm|spectacle|finale|mix|demo|status");
    return;
  }
  fxAbortRequested = false;
  fxLiveLen = 0;
  setPhaseZero(0x20);
  setPhaseZero(0x61);
  Serial.printf("FX2 %s: 2 chip / 24 LED; live: speed N | bright N | loops N | status | stop\n", name);
  if (mirror && (!strcmp(name, "comet") || !strcmp(name, "bounce") || !strcmp(name, "heart") ||
      !strcmp(name, "fire") || !strcmp(name, "ripple") || !strcmp(name, "cradle") ||
      !strcmp(name, "domino") || !strcmp(name, "rpm") || !strcmp(name, "spectacle")))
    Serial.println("[FX2] mirror=1: chi ve chip 20 (12 LED dau). Go 'mirror 0' de thay du 24 LED.");
  bool ok = true;
  if (!strcmp(name, "startup")) while (ok) ok = fx2Startup();
  else if (!strcmp(name, "dual")) while (ok) ok = fx2Dual(fxLoopCount);
  else if (!strcmp(name, "meteor")) while (ok) ok = fx2Meteor(3000);
  else if (!strcmp(name, "pulse")) while (ok) ok = fx2Pulse(fxLoopCount);
  else if (!strcmp(name, "cross")) while (ok) ok = fx2Cross(fxLoopCount);
  else if (!strcmp(name, "theater")) while (ok) ok = fx2Theater(fxLoopCount);
  else if (!strcmp(name, "wave")) while (ok) ok = fx2Wave(3000);
  else if (!strcmp(name, "center")) while (ok) ok = fx2CenterSweep(fxLoopCount);
  else if (!strcmp(name, "finale")) while (ok) ok = fx2Finale();
  else if (!strcmp(name, "comet")) while (ok) ok = fx2Comet(4000);
  else if (!strcmp(name, "bounce")) while (ok) ok = fx2Bounce(fxLoopCount);
  else if (!strcmp(name, "heart")) while (ok) ok = fx2Heart(fxLoopCount * 2);
  else if (!strcmp(name, "fire")) while (ok) ok = fx2Fire(5000);
  else if (!strcmp(name, "ripple")) while (ok) ok = fx2Ripple(5000);
  else if (!strcmp(name, "cradle")) while (ok) ok = fx2Cradle(fxLoopCount);
  else if (!strcmp(name, "domino")) while (ok) ok = fx2Domino(1);
  else if (!strcmp(name, "rpm")) while (ok) ok = fx2Rpm(2);
  else if (!strcmp(name, "spectacle")) while (ok) ok = fx2Spectacle();
  else if (!strcmp(name, "demo")) {
    ok = fx2Startup() && fx2Dual(fxLoopCount) && fx2Meteor(2200)
      && fx2Cross(fxLoopCount) && fx2Theater(2) && fx2Wave(1800)
      && fx2CenterSweep(2) && fx2Pulse(2) && fx2Startup();
  } else if (!strcmp(name, "mix")) {
    while (ok) ok = fx2Startup() && fx2Dual(fxLoopCount) && fx2Meteor(2500)
      && fx2Cross(fxLoopCount) && fx2Theater(2) && fx2Wave(1800)
      && fx2CenterSweep(2) && fx2Pulse(2) && fx2Finale();
  }
  // Lưu nguyên nhân trước khi xóa cờ. false có thể là người dùng STOP
  // hoặc renderer bị từ chối frame; hai trường hợp cần thông báo riêng.
  const bool stoppedByUser = (!ok && fxAbortRequested);

  // Dừng về trạng thái sáng đều; applyWidths vẫn kiểm tra minOn và writeBlock vẫn áp thermScale.
  // Không drain toàn bộ Serial ở đây để tránh làm mất lệnh mới người dùng gửi ngay sau STOP.
  fxAbortRequested = false;
  fxLiveLen = 0;
  setAllLeds(0x20, 1023);
  if (!mirror) setAllLeds(0x61, 1023);

  if (ok) {
    Serial.println("[FX] COMPLETED: hieu ung ket thuc binh thuong; den ve sang deu.");
  } else if (stoppedByUser) {
    Serial.println("[FX] STOPPED: da nhan lenh dung; den ve sang deu.");
  } else {
    Serial.println("[FX] FRAME_REJECTED: frame bi tu choi/loi ghi; den ve sang deu. Kiem tra minOn, ket noi va phan hoi chip.");
  }
}

// 1. Chào (kiểu đèn Audi/BMW khi mở khóa): sáng lan từ giữa ra, quét 1 vệt, đầy lên
static bool fxWelcome(uint8_t a) {
  float k[12];
  for (int s = 0; s <= 30; s++) { float r = s / 30.0f * 6.5f;
    for (int i = 0; i < 12; i++) { k[i] = (fabsf(i - 5.5f) < r) ? 1 : 0; }
    if (!fxDraw(a, k, false) || !fxWait(25)) return false; }
  for (int s = 0; s <= 40; s++) { float c = -2 + s * 0.4f;
    for (int i = 0; i < 12; i++) { k[i] = 1 - bump(i, c, 2.0f) * 0.9f; }
    if (!fxDraw(a, k, false) || !fxWait(18)) return false; }
  for (int i = 0; i < 12; i++) k[i] = 1; return fxDraw(a, k, false) && fxWait(800);
}
// 2. Tạm biệt: tắt dần từ 2 đầu vào giữa
static bool fxGoodbye(uint8_t a) {
  float k[12];
  for (int s = 0; s <= 30; s++) { float r = 6.5f - s / 30.0f * 6.5f;
    for (int i = 0; i < 12; i++) { float d = fabsf(i - 5.5f); k[i] = d < r - 1 ? 1 : (d < r ? r - d : 0); }
    if (!fxDraw(a, k, false) || !fxWait(35)) return false; }
  return fxWait(600);
}
// 3. KITT / Knight Rider: chấm chạy qua lại có đuôi mờ
static bool fxKitt(uint8_t a, int loops) {
  float trail[12] = {0}, k[12]; float c = 0; int dir = 1;
  for (int f = 0; f < loops * 44; f++) {
    for (int i = 0; i < 12; i++) trail[i] *= 0.72f;
    trail[(int)c] = 1; c += dir * 0.5f;
    if (c >= 11) { c = 11; dir = -1; } if (c <= 0) { c = 0; dir = 1; }
    for (int i = 0; i < 12; i++) k[i] = trail[i];
    if (!fxDraw(a, k, true) || !fxWait(28)) return false;
  }
  return true;
}
// 4. ADB giả lập: xe ngược chiều xuất hiện xa (lệch phải), tiến lại gần -> vùng tối to dần, trôi sang trái rồi biến mất
static bool fxAdb(uint8_t a) {
  float k[12];
  for (int s = 0; s <= 120; s++) { float t = s / 120.0f;
    float c = 7.5f - t * 9.0f;                 // vị trí xe trôi từ phải sang trái
    float w = 0.8f + t * t * 2.6f;             // càng gần càng rộng
    for (int i = 0; i < 12; i++) k[i] = 1 - bump(i, c, w + 0.6f) * 1.2f;
    for (int i = 0; i < 12; i++) if (k[i] < 0) k[i] = 0;
    if (!fxDraw(a, k, false) || !fxWait(30)) return false; }
  for (int i = 0; i < 12; i++) k[i] = 1; return fxDraw(a, k, false) && fxWait(700);
}
// 5. Sóng: độ sáng chạy như sóng biển
static bool fxWave(uint8_t a, int ms) {
  float k[12]; uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)ms) { float t = (millis() - t0) / 1000.0f;
    for (int i = 0; i < 12; i++) k[i] = 0.5f + 0.5f * sinf(i * 0.7f - t * 4.0f);
    if (!fxDraw(a, k, true) || !fxWait(20)) return false; }
  return true;
}
// 6. Lấp lánh: LED ngẫu nhiên lóe lên rồi tắt dần
static bool fxSparkle(uint8_t a, int ms) {
  float k[12] = {0}; uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)ms) {
    for (int i = 0; i < 12; i++) k[i] *= 0.85f;
    if (random(4) == 0) k[random(12)] = 1;
    if (!fxDraw(a, k, true) || !fxWait(25)) return false; }
  return true;
}
// 7. Nhịp tim: 2 nhịp đập rồi nghỉ
static bool fxHeart(uint8_t a, int beats) {
  float k[12];
  for (int b = 0; b < beats; b++) for (int p = 0; p < 2; p++) {
    for (int s = 0; s <= 8; s++) { for (int i = 0; i < 12; i++) k[i] = s / 8.0f * (1 - fabsf(i - 5.5f) / 9); if (!fxDraw(a, k, true) || !fxWait(12)) return false; }
    for (int s = 8; s >= 0; s--) { for (int i = 0; i < 12; i++) k[i] = s / 8.0f * (1 - fabsf(i - 5.5f) / 9); if (!fxDraw(a, k, true) || !fxWait(20)) return false; }
    if (!fxWait(p ? 450 : 80)) return false;
  }
  return true;
}

// ---------- Các kịch bản ADB (đèn pha chống chói) ----------
// Vẽ nền sáng 100% rồi khoét các "cửa sổ tối" (xe) với viền mềm.
static bool adbDraw(uint8_t a, const Win *ws, int n, int flashLed, bool flashOff) {
  float k[12];
  for (int i = 0; i < 12; i++) {
    float v = 1;
    for (int j = 0; j < n; j++) {
      float d = fabsf(i - ws[j].c) - ws[j].w / 2;      // khoảng cách tới mép cửa sổ
      float cut = d <= 0 ? 1 : (d < 0.8f ? 1 - d / 0.8f : 0);
      if (1 - cut < v) v = 1 - cut;
    }
    k[i] = v;
  }
  if (flashLed >= 0 && flashOff) k[flashLed] = 0;
  return fxDraw(a, k, false);
}
static float lerpf(float a, float b, float t) { return a + (b - a) * t; }

// 2 xe ngược chiều nối đuôi nhau
static bool fxAdb2(uint8_t a) {
  for (int s = 0; s <= 160; s++) { float t = s / 160.0f;
    float t1 = t, t2 = t - 0.35f;
    Win w[2]; int n = 0;
    if (t1 <= 1) w[n++] = { lerpf(8.0f, -2.0f, t1), 0.5f + t1 * t1 * 2.5f };
    if (t2 >= 0 && t2 <= 1) w[n++] = { lerpf(8.0f, -2.0f, t2 / 0.65f > 1 ? 1 : t2 / 0.65f), 0.5f + t2 * 3.0f };
    if (!adbDraw(a, w, n, -1, false) || !fxWait(28)) return false; }
  Win none[1]; return adbDraw(a, none, 0, -1, false) && fxWait(600);
}
// Bám đuôi xe phía trước: cửa sổ tối đứng giữa, lắc nhẹ theo xe; giữa chừng có xe ngược chiều lướt qua
static bool fxFollow(uint8_t a) {
  for (int s = 0; s <= 200; s++) { float t = s / 200.0f;
    Win w[2]; int n = 0;
    w[n++] = { 5.0f + 0.7f * sinf(t * 9.0f), 2.2f };            // xe phía trước
    if (t > 0.4f && t < 0.8f) { float u = (t - 0.4f) / 0.4f;     // xe ngược chiều
      w[n++] = { lerpf(9.0f, 0.0f, u), 0.6f + u * 2.0f }; }
    if (!adbDraw(a, w, n, -1, false) || !fxWait(25)) return false; }
  return true;
}
// Đánh dấu người đi bộ: 1 LED nháy 3 lần để gây chú ý (kiểu marking light)
static bool fxMarker(uint8_t a) {
  Win w[1] = { { 4.0f, 1.8f } };                                 // vẫn né 1 xe
  int ped = 10;
  for (int r = 0; r < 3; r++) {
    for (int b = 0; b < 3; b++) {
      if (!adbDraw(a, w, 1, ped, true) || !fxWait(120)) return false;
      if (!adbDraw(a, w, 1, ped, false) || !fxWait(120)) return false;
    }
    if (!fxWait(700)) return false;
  }
  return true;
}
// Đèn bám cua: dồn sáng sang trái rồi phải như đang ôm cua
static bool fxBend(uint8_t a) {
  float k[12];
  for (int s = 0; s <= 240; s++) { float bias = sinf(s / 240.0f * 6.2832f) * 5.0f;   // -5..+5
    for (int i = 0; i < 12; i++) { float d = (i - 5.5f) - bias; k[i] = d > 3.5f ? 1 - (d - 3.5f) / 3 : (d < -3.5f ? 1 + (d + 3.5f) / 3 : 1); }
    if (!fxDraw(a, k, false) || !fxWait(20)) return false; }
  return true;
}

void fxRun(uint8_t a, const char *name) {
  setPhaseZero(a);
  Serial.printf("FX %s (%s). Go bat ky + GUI de dung\n", name, minOn > 0 ? "boost: vung toi tren nen sang" : "buck: sang that");
  bool ok = true;
  if      (!strcmp(name, "welcome")) ok = fxWelcome(a);
  else if (!strcmp(name, "goodbye")) ok = fxGoodbye(a);
  else if (!strcmp(name, "kitt"))    while (ok) ok = fxKitt(a, 1);
  else if (!strcmp(name, "adb"))     while (ok) ok = fxAdb(a);
  else if (!strcmp(name, "adb2"))    while (ok) ok = fxAdb2(a);
  else if (!strcmp(name, "follow"))  while (ok) ok = fxFollow(a);
  else if (!strcmp(name, "marker"))  while (ok) ok = fxMarker(a);
  else if (!strcmp(name, "bend"))    while (ok) ok = fxBend(a);
  else if (!strcmp(name, "adbshow")) while (ok) ok = fxAdb(a) && fxAdb2(a) && fxFollow(a) && fxMarker(a) && fxBend(a);
  else if (!strcmp(name, "wave"))    while (ok) ok = fxWave(a, 1000);
  else if (!strcmp(name, "sparkle")) while (ok) ok = fxSparkle(a, 1000);
  else if (!strcmp(name, "heart"))   while (ok) ok = fxHeart(a, 1);
  else if (!strcmp(name, "show")) {
    while (ok) ok = fxWelcome(a) && fxKitt(a, 3) && fxAdb(a) && fxWave(a, 4000)
                 && fxSparkle(a, 3000) && fxHeart(a, 3) && fxGoodbye(a);
  }
  else Serial.println("fx: welcome | goodbye | kitt | adb | adb2 | follow | marker | bend | adbshow | wave | sparkle | heart | show");
  while (Serial.available()) Serial.read();
  setAllLeds(a, 1023);
}

void dump662(uint8_t addr) {
  Serial.printf("DUMP chip %02X\n", addr);
  uint8_t d[32];
  for (int base = 0; base < 256; base += 16) {
    int r = r662(addr, base, d, 16);
    Serial.printf("%02X: ", base);
    if (r == 16) for (int i = 0; i < 16; i++) Serial.printf("%02X", d[i]), Serial.print(i == 7 ? "  " : " ");
    else Serial.printf("(loi %d)", r);
    Serial.println();
  }
}

void sniff() {
  Serial.println("Sniff... gõ bất kỳ để thoát");
  uint32_t last = micros();
  while (!Serial.available()) {
    if (Bus.available()) {
      uint32_t now = micros();
      if (now - last > 200) Serial.printf("\n[%lu] ", (unsigned long)(now / 1000));
      Serial.printf("%02X ", Bus.read());
      last = now;
    }
  }
  while (Serial.available()) Serial.read();
  Serial.println();
}

// ---------- Dual Chip Diagnostic (CHI DOC, KHONG GHI) ----------
// Doc 16 byte WIDTH tai 0x10; cung thanh ghi keepAlive() dang doc.
// Khong goi setPhaseZero(), writeBlock(), w662() hay thay doi widthShadow.
void dualChipDiagnostic() {
  const uint8_t chips[2] = {0x20, 0x61};
  const uint8_t REG_WIDTH = 0x10;
  const int READ_LEN = 16;
  const int TRIES = 3;

  Serial.println("[DIAG] Dual TPS92662 - READ ONLY");
  Serial.println("[DIAG] Doc 16 byte tai reg 0x10; khong ghi thanh ghi, khong doi LED.");

  int totalPass = 0;
  for (int c = 0; c < 2; ++c) {
    int pass = 0, noResponse = 0, readError = 0;
    uint8_t firstGood[READ_LEN] = {0};
    bool haveGood = false;
    Serial.printf("[DIAG] Chip 0x%02X: ", chips[c]);

    for (int attempt = 1; attempt <= TRIES; ++attempt) {
      uint8_t data[READ_LEN] = {0};
      int r = r662(chips[c], REG_WIDTH, data, READ_LEN);
      if (r == READ_LEN) {
        ++pass;
        if (!haveGood) { memcpy(firstGood, data, READ_LEN); haveGood = true; }
      } else if (r == -1) {
        ++noResponse;
      } else {
        ++readError; // -2: response too short / CRC invalid; -3: unsupported length
      }
      delay(8);
    }

    if (pass == TRIES) {
      Serial.printf("PASS (%d/%d reads)\n", pass, TRIES);
      ++totalPass;
    } else if (pass > 0) {
      Serial.printf("INTERMITTENT (%d/%d reads)\n", pass, TRIES);
      ++totalPass;
    } else if (noResponse == TRIES) {
      Serial.printf("NO RESPONSE (0/%d reads; echo=%u/5 on last try)\n", TRIES, (unsigned)lastEcho);
    } else {
      Serial.printf("READ ERROR (no valid frame; no-response=%d, invalid=%d; echo=%u/5)\n",
                    noResponse, readError, (unsigned)lastEcho);
    }

    if (haveGood) printHex("       WIDTH[0x10..]: ", firstGood, READ_LEN);
  }

  Serial.printf("[DIAG] Summary: %d/2 chip co it nhat mot lan doc hop le.\n", totalPass);
  Serial.println("[DIAG] Luu y: PASS xac nhan doc/CRC phan hoi; khong xac nhan LED dang sang hay ghi LED thanh cong.");
}

// ---------- Parser lệnh ----------
int parseBytes(char *s, uint8_t *out, int max) {
  int n = 0;
  for (char *tok = strtok(s, " ,"); tok && n < max; tok = strtok(nullptr, " ,"))
    out[n++] = (uint8_t)strtoul(tok, nullptr, 16);
  return n;
}

void help() {
  Serial.println(
    "help | diag2 (dual chip read-only) | outdiag (read-only output survey) | wv <20|61> (write same snapshot + verify) | baud <n> | raw <hex..> | crc <hex..> | rd <id> <reg> [n] |\n"
    "wr <id> <reg> <hex..> | scan | scan2 | scan3 | map [addr reg] | dump <addr> | bits <addr> | sync | led <chip> <1-12> <0-1023> | all <chip> <0-1023> | eye <chip> | fx <ten> [chip] | fx2 <startup|dual|meteor|pulse|cross|theater|wave|center|comet|bounce|heart|fire|ripple|cradle|domino|rpm|spectacle|finale|mix|demo|status> | music <bass 0-255> <mid 0-255> <treble 0-255> <beat 0-255> [mode 0-5] (hoặc m ...) | fxspeed <25-300> | fxbright <5-100> | fxloops <1-10> | chase2 <chip> | breathe <chip> | minon <n> | auto 0/1 | temp | therm 0/1 | tlim <bd> <td> | mirror 0/1 | flip <chip> | r <addr> <reg> <n> | w <addr> <reg> <data..> | on <id> | off <id> | chase <id> | reset | sniff | ota [matkhau] | ota off | fault [0/1]");
}

// ---------- Tự khởi tạo + giữ trạng thái ----------
// Khi board đèn vừa có 5V, TPS92662 reset: WIDTH = 0 -> mọi khóa đóng -> LED TẮT.
// Hàm này chạy liên tục trong loop(): thấy chip trả lời mà WIDTH trong chip khác với
// bản lưu trong ESP (chip mới bật / vừa reset) thì ghi lại PHASE + WIDTH ngay.
bool autoKeep = true;
// ---------- Bảo vệ nhiệt (NTC ở chip 61, thanh ghi 0xA0; số càng NHỎ càng NÓNG) ----------
// Đo thực tế: nguội ~244; sáng full 2 dãy ~0.6A/dãy, cân bằng ~204-208 (tản giữ tay ~10s là rát).
// Mặc định: >= 200 sáng 100%; 200 -> 180 giảm dần xuống 40%; < 175 giữ 25% và cảnh báo.
bool thermOn = true;
int tStart = 200, tEnd = 180;
float tFilt = -1;
// ---------- Báo lỗi LED (thanh ghi 0xB0-0xB1, đã kiểm chứng thực tế) ----------
// 12 bit, mỗi bit = 1 khóa (B0 bit0-7 = khóa 1-8, B1 bit0-3 = khóa 9-12). Chip CHỐT bit khi thấy lỗi,
// ghi 00 để xóa. Buck tắt (LED mất điện) -> cả 12 bit bật (FF 0F).
// Mỗi giây: đọc -> xóa -> chỉ in khi trạng thái đổi. Lỗi còn tồn tại thì chip bật lại bit ngay nên trạng thái giữ nguyên.
// Chỉ xét kênh đang sáng đủ (WIDTH >= FAULT_MIN_W) để LED đang tắt/rất mờ không bị báo nhầm.
// Khi hiệu ứng đang chạy, buck cần vài ms để leo áp mỗi lần bật thêm LED -> chip chốt lỗi giả.
// Bit chốt suốt 1 s giữa 2 lần đọc, nên hiệu ứng nhanh có thể làm đủ cả 12 bit (giống hệt mất nguồn).
// Vì vậy MỌI kết luận (lỗi từng LED lẫn mất nguồn) chỉ đưa ra khi WIDTH đứng yên >= FAULT_STILL_MS;
// mất nguồn cần thêm 2 lần đọc liên tiếp đủ 12 bit trong lúc đứng yên.
bool faultOn = true;
uint16_t faultMask[2] = {0xFFFF, 0xFFFF};   // 0xFFFF = chưa đọc lần nào
static const uint16_t FAULT_MIN_W = 64;
static const uint32_t FAULT_STILL_MS = 1500;
static void faultPrint(int c, uint16_t m) {
  const uint8_t addr = c ? 0x61 : 0x20;
  const char *row = c ? "hang duoi" : "hang tren";
  if (m == 0) { Serial.printf("[FAULT] %02X OK (%s het loi)\n", addr, row); return; }
  if (m == 0x0FFF) { Serial.printf("[FAULT] %02X NOPOWER (%s: ca 12 LED loi = mat nguon LED / buck tat?)\n", addr, row); return; }
  Serial.printf("[FAULT] %02X mask=%03X (%s) LED:", addr, m, row);
  for (int n = 1; n <= 12; n++) if (m & (1u << physIdx(addr, n))) Serial.printf(" %d", n);   // số LED logic, đã tính flip
  Serial.println();
}
// force=true: đọc ngay và in kể cả khi không đổi (lệnh "fault"). Không dùng tham số mặc định (ArduinoDroid lỗi).
void faultCheck(bool force) {
  static uint32_t last = 0;
  if (!force && (!faultOn || millis() - last < 1000)) return;
  last = millis();
  static uint8_t allCnt[2] = {0, 0};
  const bool still = millis() - widthChangeMs >= FAULT_STILL_MS;
  const uint8_t chips[2] = {0x20, 0x61};
  for (int c = 0; c < 2; c++) {
    uint8_t b[2];
    if (r662(chips[c], 0xB0, b, 2) != 2) continue;           // chip không trả lời (chưa có 5V)
    uint16_t raw = (b[0] | ((b[1] & 0x0F) << 8));
    if (raw) { const uint8_t z = 0; w662(chips[c], 0xB0, &z, 1); w662(chips[c], 0xB1, &z, 1); }
    if (!still && !force) {                                    // đang chạy hiệu ứng: không kết luận gì
      allCnt[c] = 0;
      continue;
    }
    allCnt[c] = (raw == 0x0FFF) ? (allCnt[c] < 255 ? allCnt[c] + 1 : 255) : 0;
    uint16_t m;
    if (allCnt[c] >= 2 || (force && raw == 0x0FFF)) m = 0x0FFF;   // mất nguồn LED thật
    else {
      m = (raw == 0x0FFF) ? 0 : raw;                          // 1-2 lần đủ 12 bit: coi là nhiễu
      for (int i = 0; i < 12; i++) if (widthShadow[c][i] < FAULT_MIN_W) m &= ~(1u << i);
    }
    if (force || m != faultMask[c]) faultPrint(c, m);
    faultMask[c] = m;
  }
}

void thermalCheck() {
  faultCheck(false);
  static uint32_t last = 0;
  if (!thermOn || millis() - last < 1000) return;
  last = millis();
  uint8_t a0;
  if (r662(0x61, 0xA0, &a0, 1) != 1) return;
  tFilt = (tFilt < 0) ? a0 : tFilt * 0.8f + a0 * 0.2f;     // lọc nhiễu
  float sc;
  if (tFilt >= tStart) sc = 1.0f;
  else if (tFilt <= tEnd) sc = 0.4f;
  else sc = 1.0f - 0.6f * (tStart - tFilt) / (float)(tStart - tEnd);
  if (tFilt < tEnd - 5) sc = 0.25f;
  if (fabsf(sc - thermScale) >= 0.05f || (sc == 1.0f && thermScale != 1.0f)) {
    float old = thermScale;
    thermScale = sc;
    writeBlock(0x20, 0x10, widthShadow[0]);
    writeBlock(0x61, 0x10, widthShadow[1]);
    Serial.printf("[nhiet] A0=%.0f -> do sang %d%% (truoc %d%%)%s\n", tFilt, (int)(sc * 100), (int)(old * 100),
                  tFilt < tEnd - 5 ? "  !!! QUA NONG, kiem tra tan/quat" : "");
  }
}

void keepAlive() {
  thermalCheck();
  static uint32_t last = 0;
  static bool shown[2] = {false, false};
  if (!autoKeep || millis() - last < 300) return;
  last = millis();
  const uint8_t chips[2] = {0x20, 0x61};
  for (int c = 0; c < 2; c++) {
    uint8_t cur[16], want[16];
    if (r662(chips[c], 0x10, cur, 16) != 16) continue;      // chip chưa có nguồn / không trả lời
    packBlock(widthShadow[c], want);
    bool chipZero = true, shadowZero = true;
    for (int i = 0; i < 16; i++) { if (cur[i]) chipZero = false; if (want[i]) shadowZero = false; }
    // Chỉ coi là "vừa reset" khi WIDTH trong chip về 0 hết (giá trị mặc định lúc bật nguồn)
    if (chipZero && !shadowZero) {
      setPhaseZero(chips[c]);
      wbForceFull[c] = true;
      writeBlock(chips[c], 0x10, widthShadow[c]);
      Serial.printf("[auto] chip %02X vua bat/reset -> da ghi lai do sang\n", chips[c]);
    } else if (!shown[c] && memcmp(cur, want, 16) != 0) {
      shown[c] = true;                                       // in 1 lần để chẩn đoán
      Serial.printf("[auto] chip %02X doc lai khac ban ghi (chi bao 1 lan):\n", chips[c]);
      printHex("  chip: ", cur, 16);
      printHex("  ESP : ", want, 16);
    }
  }
}

// ---------- Đọc ADC (nghi là NTC nhiệt độ) ----------
// TPS92662 có ADC 8-bit 2 kênh. Thanh ghi 0xA0, 0xA1 = 2 kênh, 0xA2 = trạng thái (?).
// In giá trị thô mỗi giây để xem kênh nào đổi theo nhiệt. Gõ bất kỳ + GUI để dừng.
void tempWatch() {
  Serial.println("TEMP: chip20[A0 A1 A2] | chip61[A0 A1 A2]  (so tho 0-255). Go bat ky + GUI de dung");
  uint32_t t0 = millis();
  while (!Serial.available()) {
    uint8_t a[3] = {0}, b[3] = {0};
    int ra = r662(0x20, 0xA0, a, 3), rb = r662(0x61, 0xA0, b, 3);
    Serial.printf("%4lus  20:", (unsigned long)((millis() - t0) / 1000));
    if (ra == 3) Serial.printf(" %3u %3u %3u", a[0], a[1], a[2]); else Serial.print("  -- loi --  ");
    Serial.print("  | 61:");
    if (rb == 3) Serial.printf(" %3u %3u %3u", b[0], b[1], b[2]); else Serial.print("  -- loi --");
    Serial.println();
    uint32_t w = millis(); while (millis() - w < 1000 && !Serial.available()) { keepAlive(); delay(10); }
  }
  while (Serial.available()) Serial.read();
}

// ---------- Dual Chip Diagnostic V2 (CHI DOC, KHONG GHI) ----------
// Doc WIDTH 0x10, giai ma 12 kenh 10-bit, so sanh voi shadow da ap thermScale.
// Khong ghi thanh ghi, khong sua widthShadow va khong thay doi LED.
static void decodeWidth16(const uint8_t *raw, uint16_t *values) {
  for (int g = 0; g < 4; ++g) {
    const uint8_t hi = raw[g * 4 + 3];
    for (int k = 0; k < 3; ++k) {
      values[g * 3 + k] = (uint16_t)raw[g * 4 + k] |
        ((uint16_t)((hi >> (k * 2)) & 0x03) << 8);
    }
  }
}

static void printWidthValues(const uint16_t *v) {
  for (int i = 0; i < 12; ++i) {
    Serial.printf("%sL%02d=%4u", i ? "  " : "       ", i + 1, (unsigned)v[i]);
    if ((i % 4) == 3 && i != 11) Serial.println();
  }
  Serial.println();
}

static void makeExpectedWidth(uint8_t chip, uint8_t *out) {
  uint16_t expected[12];
  const int idx = chipIdx(chip);
  for (int i = 0; i < 12; ++i) {
    float x = (float)widthShadow[idx][i];
    if (thermScale < 0.999f) x *= thermScale;
    if (x < 0.0f) x = 0.0f;
    if (x > 1023.0f) x = 1023.0f;
    expected[i] = (uint16_t)x;
  }
  packBlock(expected, out);
}

void dualChipDiagnosticV2() {
  const uint8_t chips[2] = {0x20, 0x61};
  const uint8_t REG_WIDTH = 0x10;
  const int READ_LEN = 16;
  const int TRIES = 3;
  int totalPass = 0, totalMatch = 0;

  Serial.println("[DIAG2] Dual TPS92662 - READ ONLY / WIDTH COMPARE");
  Serial.println("[DIAG2] 3 reads/chip; decode 12x10-bit; compare readback vs ESP shadow.");
  Serial.printf("[DIAG2] therm=%u thermScale=%u%% mirror=%u\n",
                thermOn ? 1 : 0, (unsigned)(thermScale * 100.0f), mirror ? 1 : 0);
  Serial.println("[DIAG2] No register writes; LED outputs and widthShadow remain unchanged.");

  for (int c = 0; c < 2; ++c) {
    uint8_t firstGood[READ_LEN] = {0};
    bool haveGood = false, stable = true;
    int pass = 0, noResponse = 0, readError = 0;
    for (int attempt = 0; attempt < TRIES; ++attempt) {
      uint8_t data[READ_LEN] = {0};
      int r = r662(chips[c], REG_WIDTH, data, READ_LEN);
      if (r == READ_LEN) {
        ++pass;
        if (!haveGood) {
          memcpy(firstGood, data, READ_LEN);
          haveGood = true;
        } else if (memcmp(firstGood, data, READ_LEN) != 0) {
          stable = false;
        }
      } else if (r == -1) {
        ++noResponse;
      } else {
        ++readError;
      }
      delay(8);
    }

    Serial.printf("\n[DIAG2] Chip 0x%02X: ", chips[c]);
    if (pass == TRIES && stable) {
      Serial.println("PASS - stable 3/3 reads");
      ++totalPass;
    } else if (pass > 0) {
      Serial.printf("UNSTABLE/INTERMITTENT - valid %d/%d, stable=%u\n",
                    pass, TRIES, stable ? 1 : 0);
      if (stable) ++totalPass;
    } else if (noResponse == TRIES) {
      Serial.printf("NO RESPONSE - 0/%d (echo=%u/5)\n", TRIES, (unsigned)lastEcho);
    } else {
      Serial.printf("READ ERROR - no-response=%d invalid=%d (echo=%u/5)\n",
                    noResponse, readError, (unsigned)lastEcho);
    }

    if (!haveGood) continue;

    printHex("       RAW:      ", firstGood, READ_LEN);
    uint16_t actual[12];
    decodeWidth16(firstGood, actual);
    printWidthValues(actual);

    uint8_t expectedRaw[READ_LEN];
    makeExpectedWidth(chips[c], expectedRaw);
    uint16_t expected[12];
    decodeWidth16(expectedRaw, expected);

    int mismatch = 0;
    for (int i = 0; i < 12; ++i) {
      if (actual[i] != expected[i]) {
        ++mismatch;
        Serial.printf("       DIFF L%02d: chip=%u shadow-effective=%u\n",
                      i + 1, (unsigned)actual[i], (unsigned)expected[i]);
      }
    }
    if (mismatch == 0) {
      Serial.println("       SHADOW: MATCH (12/12 channels)");
      ++totalMatch;
    } else {
      Serial.printf("       SHADOW: MISMATCH (%d/12 channels)\n", mismatch);
    }
  }

  Serial.printf("\n[DIAG2] SUMMARY: readable=%d/2, shadow-match=%d/2\n",
                totalPass, totalMatch);
  Serial.println("[DIAG2] PASS means valid read/CRC; MATCH means readback equals expected shadow.");
  Serial.println("[DIAG2] Read-only test does NOT prove LED light output or write-path success.");
  while (Serial.available()) Serial.read();
}


// ---------- Dual WIDTH write/readback verification (IDEMPOTENT SNAPSHOT) ----------
// Writes back the exact 16 bytes just read from the selected chip. This is NOT
// a brightness test: it must leave the WIDTH register values unchanged.
// The 12-byte block + four single-byte tail writes mirror writeBlock()'s framing.
static bool writeWidthSnapshot(uint8_t chip, const uint8_t *raw) {
  if (!w662(chip, 0x10, raw, 12)) return false;
  for (int i = 12; i < 16; ++i) {
    if (!w662(chip, (uint8_t)(0x10 + i), &raw[i], 1)) return false;
  }
  return true;
}

static bool readWidthSnapshot(uint8_t chip, uint8_t *raw) {
  return r662(chip, 0x10, raw, 16) == 16;
}

void dualWidthWriteVerify(uint8_t chip) {
  if (chip != 0x20 && chip != 0x61) {
    Serial.println("[WV] Tu choi: chi chap nhan chip 20 hoac 61.");
    return;
  }

  uint8_t before[16], confirm[16], after[16];
  Serial.printf("\n[WV] Chip 0x%02X - idempotent WIDTH write/readback test\n", chip);
  Serial.println("[WV] Chi ghi lai dung 16 byte vua doc; khong tao mau sang/toi moi.");

  // Require two identical pre-reads. If live data is moving, do not write.
  if (!readWidthSnapshot(chip, before)) {
    Serial.println("[WV] ABORT: khong doc duoc snapshot ban dau; khong ghi.");
    return;
  }
  delay(10);
  if (!readWidthSnapshot(chip, confirm) || memcmp(before, confirm, 16) != 0) {
    Serial.println("[WV] ABORT: snapshot khong on dinh; khong ghi.");
    return;
  }
  printHex("[WV] Snapshot truoc ghi: ", before, 16);

  // Refuse to write if live state differs from thermally-effective shadow.
  uint8_t expected[16];
  makeExpectedWidth(chip, expected);
  if (memcmp(before, expected, 16) != 0) {
    Serial.println("[WV] ABORT: live WIDTH khong MATCH shadow-effective; khong ghi.");
    printHex("[WV] Expected:              ", expected, 16);
    return;
  }

  // Re-send the exact current bytes. This tests the write framing without
  // intentionally changing any WIDTH value or widthShadow state.
  if (!writeWidthSnapshot(chip, before)) {
    Serial.println("[WV] WRITE_CALL_ERROR: ham tao/gửi frame that bai.");
    return;
  }
  delay(20);

  if (readWidthSnapshot(chip, after) && memcmp(before, after, 16) == 0) {
    Serial.println("[WV] PASS: readback khop 16/16 byte sau write.");
    printHex("[WV] Readback:             ", after, 16);
    Serial.println("[WV] WIDTH khong thay doi; write path da duoc xac nhan bang readback.");
    return;
  }

  Serial.println("[WV] VERIFY_FAIL: readback khong khop snapshot.");
  if (readWidthSnapshot(chip, after)) printHex("[WV] Readback loi:         ", after, 16);
  else Serial.println("[WV] Readback loi: khong doc duoc.");

  // Best-effort restore of the exact original bytes, then independently read.
  Serial.println("[WV] Dang thu khoi phuc snapshot goc...");
  writeWidthSnapshot(chip, before);
  delay(20);
  if (readWidthSnapshot(chip, after) && memcmp(before, after, 16) == 0) {
    Serial.println("[WV] RESTORE_OK: snapshot goc da duoc doc xac nhan.");
  } else {
    Serial.println("[WV] RESTORE_UNCONFIRMED: dung thu nghiem; can kiem tra nguon/bus va trang thai board.");
  }
}


// ---------- Dual output survey (READ ONLY; no brightness stimulus) ----------
// Reads WIDTH readback and ADC telemetry only. It does not infer LED current
// or optical output from WIDTH; physical observation is required.
static void dualOutputSurvey() {
  const uint8_t chips[2] = {0x20, 0x61};
  Serial.println("\n[OUT] DUAL OUTPUT SURVEY - READ ONLY");
  Serial.println("[OUT] No WIDTH/PHASE writes; no LED pattern or brightness changes.");
  Serial.println("[OUT] Note: register readback cannot prove current flow or light output.");
  for (int c = 0; c < 2; ++c) {
    const uint8_t chip = chips[c];
    uint8_t raw[16] = {0}, adc[3] = {0};
    int rw = r662(chip, 0x10, raw, 16);
    int ra = r662(chip, 0xA0, adc, 3);
    Serial.printf("\n[OUT] CHIP 0x%02X\n", chip);
    if (rw == 16) {
      uint16_t v[12]; decodeWidth16(raw, v);
      Serial.println("       WIDTH readback (logical -> physical mapping):");
      for (int logical = 1; logical <= 12; ++logical) {
        int physical = flipped[chipIdx(chip)] ? 13 - logical : logical;
        Serial.printf("       L%02d -> P%02d : %4u/1023\n", logical, physical,
                      (unsigned)v[physical - 1]);
      }
      Serial.println("       WIDTH read: PASS (16 bytes)");
    } else {
      Serial.printf("       WIDTH read: ERROR (%d)\n", rw);
    }
    if (ra == 3) {
      Serial.printf("       ADC A0/A1/A2: %u / %u / %u (raw counts; meaning not calibrated)\n",
                    adc[0], adc[1], adc[2]);
    } else {
      Serial.printf("       ADC read: unavailable (%d)\n", ra);
    }
  }
  Serial.println("\n[OUT] Visual check while current state is unchanged:");
  Serial.println("[OUT] Record which physical LED positions are actually lit on each chip.");
  Serial.println("[OUT] Compare that observation with L01-L12 -> Pxx above.");
  Serial.println("[OUT] Do not run LED/WIDTH stimulus until supply topology, current limit and LED load are confirmed.");
  while (Serial.available()) Serial.read();
}


void setup() {
  Serial.begin(115200);
  bleStart();
  delay(1500);
  busBegin();
  for (int c = 0; c < 2; c++) for (int i = 0; i < 12; i++) widthShadow[c][i] = 1023;   // mặc định: sáng hết
  Serial.println("\n== TPS9266x probe (ESP32-C3) ==");
  help();
}

void loop() {
  otaLoop();
  keepAlive();
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();                         // bo CR/LF va khoang trang hai dau
  if (!line.length()) return;          // Enter rong / LF con sot sau CR: bo qua im lang

  // Chi giu ky tu in duoc de tranh byte dieu khien tu USB-CDC lam parser lech lenh.
  String clean;
  clean.reserve(line.length());
  for (size_t i = 0; i < line.length(); ++i) {
    const unsigned char ch = (unsigned char)line[i];
    if (ch >= 32 && ch <= 126) clean += (char)ch;
    else if (ch == '\t') clean += ' ';
  }
  clean.trim();
  if (!clean.length()) return;

  char buf[200];
  clean.toCharArray(buf, sizeof buf);
  char *cmd = strtok(buf, " ");
  char *rest = strtok(nullptr, "");
  if (!cmd || !*cmd) return;            // khong bao loi voi dong rong
  if (!rest) rest = (char *)"";

  if (!strcmp(cmd, "help")) help();
  else if (!strcmp(cmd, "ota")) { if (!strcmp(rest, "off")) otaStop(); else otaStart(rest); }
  else if (!strcmp(cmd, "baud")) { busBaud = atol(rest); busBegin(); Serial.printf("baud=%lu\n", (unsigned long)busBaud); }
  else if (!strcmp(cmd, "raw") || !strcmp(cmd, "crc")) {
    uint8_t f[40]; int n = parseBytes(rest, f, 36);
    if (!strcmp(cmd, "crc")) { uint16_t c = crc16(f, n); f[n++] = c & 0xFF; f[n++] = c >> 8; }
    printHex("TX: ", f, n);
    uint8_t rx[64]; size_t g = transact(f, n, rx, sizeof rx, 3000);
    if (g) printHex("RX: ", rx, g); else Serial.println("RX: (không có)");
  }
  else if (!strcmp(cmd, "rd")) {
    uint8_t a[3]; int k = parseBytes(rest, a, 3);
    int n = (k >= 3) ? a[2] : 1;                    // n nhập dạng hex: 1,2,5,A,F
    uint8_t out[16];
    int r = readReg(a[0], a[1], out, n, true);
    if (r > 0) printHex("DATA: ", out, r);
  }
  else if (!strcmp(cmd, "wr")) {
    uint8_t a[20]; int k = parseBytes(rest, a, 20);
    if (k < 3 || !writeReg(a[0], a[1], &a[2], k - 2)) Serial.println("Số byte phải là 1/2/5/10/15, id 0-7");
    else Serial.println("OK");
  }
  else if (!strcmp(cmd, "diag2")) dualChipDiagnosticV2();
  else if (!strcmp(cmd, "outdiag")) dualOutputSurvey();
  else if (!strcmp(cmd, "wv")) {
    uint8_t a[1] = {0}; int k = parseBytes(rest, a, 1);
    if (k != 1) Serial.println("Cu phap: wv 20  hoac  wv 61 (hex)");
    else dualWidthWriteVerify(a[0]);
  }
  else if (!strcmp(cmd, "scan")) scan();
  else if (!strcmp(cmd, "scan2")) scan2();
  else if (!strcmp(cmd, "scan3")) scan3();
  else if (!strcmp(cmd, "dump")) {
    uint8_t a[1] = {0x20}; parseBytes(rest, a, 1); dump662(a[0]);
  }
  else if (!strcmp(cmd, "led")) {          // led 20 5 1023   (chip hex, LED 1-12, độ sáng 0-1023 thập phân)
    char *a = strtok(rest, " "); char *b = strtok(nullptr, " "); char *c = strtok(nullptr, " ");
    if (a && b && c) { setLed(strtoul(a, nullptr, 16), atoi(b), atoi(c)); Serial.println("OK"); }
    else Serial.println("led <chip> <1-12> <0-1023>");
  }
  else if (!strcmp(cmd, "all")) {          // all 20 512
    char *a = strtok(rest, " "); char *b = strtok(nullptr, " ");
    if (a && b) { setAllLeds(strtoul(a, nullptr, 16), atoi(b)); Serial.println("OK"); }
    else Serial.println("all <chip> <0-1023>");
  }
  else if (!strcmp(cmd, "flip")) {
    uint8_t a[1] = {0x20}; parseBytes(rest, a, 1);
    flipped[chipIdx(a[0])] = !flipped[chipIdx(a[0])];
    Serial.printf("chip %02X: LED 1 o %s\n", a[0], flipped[chipIdx(a[0])] ? "dau nay (da dao)" : "dau goc");
  }
  else if (!strcmp(cmd, "mirror")) { mirror = atoi(rest) != 0; Serial.printf("mirror=%d\n", mirror); if (mirror) setAllLeds(0x20, 1023); }
  else if (!strcmp(cmd, "temp")) tempWatch();
  else if (!strcmp(cmd, "fault")) {      // fault = đọc + xóa ngay · fault 0/1 = tắt/bật tự kiểm tra mỗi giây
    if (*rest) { faultOn = atoi(rest) != 0; Serial.printf("fault auto=%d\n", faultOn); }
    else faultCheck(true);
  }
  else if (!strcmp(cmd, "therm")) { thermOn = atoi(rest) != 0; if (!thermOn) { thermScale = 1; setAllLeds(0x20, widthShadow[0][0]); } Serial.printf("therm=%d\n", thermOn); }
  else if (!strcmp(cmd, "tlim")) { char *a = strtok(rest, " "); char *b = strtok(nullptr, " "); if (a && b) { tStart = atoi(a); tEnd = atoi(b); } Serial.printf("tlim bat dau giam=%d, toi da=%d (A0 hien tai ~%.0f, do sang %d%%)\n", tStart, tEnd, tFilt, (int)(thermScale * 100)); }
  else if (!strcmp(cmd, "auto")) { autoKeep = atoi(rest) != 0; Serial.printf("auto=%d\n", autoKeep); }
  else if (!strcmp(cmd, "minon")) { minOn = atoi(rest); Serial.printf("minOn=%d\n", minOn); }
  else if (!strcmp(cmd, "fxspeed")) {
    fxSpeedPercent = constrain(atoi(rest), 25, 300);
    Serial.printf("fxSpeed=%d%%\n", fxSpeedPercent);
  }
  else if (!strcmp(cmd, "fxbright")) {
    fxBrightnessPercent = constrain(atoi(rest), 5, 100);
    Serial.printf("fxBrightness=%d%%\n", fxBrightnessPercent);
    if (minOn > 0) Serial.println("Boost: cac LED can giu 100%% theo minOn khong bi ha do sang.");
  }
  else if (!strcmp(cmd, "fxloops")) {
    fxLoopCount = constrain(atoi(rest), 1, 10);
    Serial.printf("fxLoops=%d\n", fxLoopCount);
  }
  else if (!strcmp(cmd, "music") || !strcmp(cmd, "m")) {   // "m": bản ngắn, vừa 1 gói BLE 20 byte
    char *a = strtok(rest, " "); char *b = strtok(nullptr, " ");
    char *c = strtok(nullptr, " "); char *d = strtok(nullptr, " ");
    char *e = strtok(nullptr, " ");                      // mode (tuỳ chọn, mặc định 0 = như V5)
    if (a && b && c && d) {
      int bass = constrain(atoi(a), 0, 255);
      int mid = constrain(atoi(b), 0, 255);
      int treble = constrain(atoi(c), 0, 255);
      int beat = constrain(atoi(d), 0, 255);
      const int mode = e ? constrain(atoi(e), 0, 5) : 0;
      if (!musicFrame((uint8_t)bass, (uint8_t)mid, (uint8_t)treble, (uint8_t)beat, (uint8_t)mode))
        Serial.println("[MUSIC] FRAME_REJECTED");
    } else {
      Serial.println("music|m <bass 0-255> <mid 0-255> <treble 0-255> <beat 0-255> [mode 0-5]");
    }
  }
  else if (!strcmp(cmd, "fx")) {          // fx kitt   hoặc   fx kitt 61
    char *n = strtok(rest, " "); char *c = strtok(nullptr, " ");
    fxRun(c ? strtoul(c, nullptr, 16) : 0x20, n ? n : "");
  }
  else if (!strcmp(cmd, "fx2")) {        // Hiệu ứng đồng bộ cả chip 20 + 61
    fxRunBoth(rest);
  }
  else if (!strcmp(cmd, "eye")) { uint8_t a[1] = {0x20}; parseBytes(rest, a, 1); eye662(a[0]); }
  else if (!strcmp(cmd, "chase2")) { uint8_t a[1] = {0x20}; parseBytes(rest, a, 1); chase662(a[0]); }
  else if (!strcmp(cmd, "breathe")) { uint8_t a[1] = {0x20}; parseBytes(rest, a, 1); breathe662(a[0]); }
  else if (!strcmp(cmd, "bits")) {
    uint8_t a[1] = {0x20}; parseBytes(rest, a, 1); bitsTest(a[0]);
  }
  else if (!strcmp(cmd, "sync")) syncTry();
  else if (!strcmp(cmd, "r")) {
    uint8_t a[3] = {0x20, 0x00, 1}; int k = parseBytes(rest, a, 3);
    int n = (k >= 3) ? a[2] : 1;
    uint8_t d[32]; int r = r662(a[0], a[1], d, n);
    if (r > 0) printHex("DATA: ", d, r > n ? n : r); else Serial.printf("loi %d (n phai la 1,2,3,4,C,10,20 hex)\n", r);
  }
  else if (!strcmp(cmd, "w")) {
    uint8_t a[40]; int k = parseBytes(rest, a, 38);
    if (k < 3 || !w662(a[0], a[1], &a[2], k - 2)) Serial.println("so byte data phai la 1,2,3,4,12,16,32");
    else Serial.println("OK da ghi");
  }
  else if (!strcmp(cmd, "map")) {
    uint8_t a[2] = {0x20, 0x80}; int k = parseBytes(rest, a, 2);
    if (k < 2) { a[0] = k ? a[0] : 0x20; a[1] = 0x80; }
    mapInit(a[0], a[1]);
  }
  else if (!strcmp(cmd, "on"))  { setAll(atoi(rest), true);  Serial.println("ON gửi xong"); }
  else if (!strcmp(cmd, "off")) { setAll(atoi(rest), false); Serial.println("OFF gửi xong"); }
  else if (!strcmp(cmd, "chase")) chase(atoi(rest));
  else if (!strcmp(cmd, "reset")) { busResetPulse(); Serial.println("reset pulse"); }
  else if (!strcmp(cmd, "sniff")) sniff();
  else Serial.printf("Lenh khong ho tro: '%s'. Go help de xem danh sach.\n", cmd);
}
