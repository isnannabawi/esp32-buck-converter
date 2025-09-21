#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <MCP4725.h>

// ========================
// Konfigurasi Pin
// ========================
#define BTN1_PIN   41
#define BTN2_PIN   40
#define LED_PIN    42
#define PIN_VOUT   4   // IO4  -> VOUT_SENSE
#define PIN_CURR   5   // IO5  -> CURRENT_SENSE
#define PIN_VIN    6   // IO6  -> VIN_SENSE

// ========================
// Konfigurasi WiFi
// ========================
const char* ssid     = "Dian asmara";
const char* password = "amaranggana170717";

// ========================
// DAC MCP4725
// ========================
#define MCP4725_ADDR 0x60   // alamat default MCP4725
#define VREF_DAC     3.3    // tegangan referensi DAC
#define RES_DAC      4095.0 // resolusi 12-bit

MCP4725 MCP(MCP4725_ADDR);

// ========================
// Variabel Global
// ========================
double VFB_center = 2.5;   // kondisi stabil
double VFB        = 2.5;

float  VOUT_SET   = 5.0;   // target VOUT

// ========================
// PID Parameter
// ========================
double Kp = 1.0;   
double Ki = 1.0;  
double Kd = 1.0;  

double error, prevError = 0;
double integral = 0;
double derivative;
double outputPID;

// ========================
// WebServer
// ========================
WebServer server(80);

// ========================
// Fungsi pembacaan sensor
// ========================
float readVout() {
  int adc = analogRead(PIN_VOUT);
  float v = (adc * 3.3 / 4095.0);  // hasil ADC
  return v * 11.0;                 // pembagi tegangan (Vout/11)
}

float readVin() {
  int adc = analogRead(PIN_VIN);
  float v = (adc * 3.3 / 4095.0);
  return v * 11.0;                 // pembagi tegangan (Vin/11)
}

float readCurrent() {
  int adc = analogRead(PIN_CURR);
  float v = (adc * 3.3 / 4095.0);
  const float vcenter = 1.65;
  return (v - vcenter) / 0.132;    // sensor ACS (132mV/A)
}

// ========================
// Halaman Web
// ========================
void handleRoot() {
  float vout    = readVout();
  float vin     = readVin();
  float current = readCurrent();

  String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
  html += "<meta http-equiv='refresh' content='2'>";
  html += "<title>ESP32-S3 Buck Converter</title></head><body>";
  html += "<h1>ESP32-S3 Buck Converter</h1>";
  html += "<p><b>Vin:</b> "        + String(vin, 2)    + " V</p>";
  html += "<p><b>Vout set:</b> "   + String(VOUT_SET, 2) + " V</p>";
  html += "<p><b>Vout:</b> "       + String(vout, 2)   + " V</p>";
  html += "<p><b>Vfb:</b> "        + String(VFB / 2, 2)+ " V</p>";
  html += "<p><b>PID:</b> "        + String(outputPID, 2) + "</p>";
  html += "<p><b>Current:</b> "    + String(current, 2)+ " A</p>";
  html += "</body></html>";

  server.send(200, "text/html", html);
}

// ========================
// Fungsi Blink LED
// ========================
void blink_led(uint8_t times) {
  for (uint8_t c = 0; c < times; c++) {
    digitalWrite(LED_PIN, HIGH);
    delay(500);
    digitalWrite(LED_PIN, LOW);
    delay(500);
  }
  delay(1000);
}

// ========================
// Setup
// ========================
void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(BTN1_PIN, INPUT);
  pinMode(BTN2_PIN, INPUT);

  Serial.begin(115200);

  // Setup ADC
  analogReadResolution(12);

  // Setup I2C & DAC
  Wire.setPins(1, 2);
  Wire.begin();
  Wire.setClock(100000);
  MCP.setMaxVoltage(3.3);
  MCP.begin();
  MCP.setVoltage(2.5);
  MCP.powerOnWakeUp();

  // Koneksi WiFi
  WiFi.begin(ssid, password);
  Serial.print("Menghubungkan ke WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nTerhubung ke WiFi!");
  Serial.print("Alamat IP: ");
  Serial.println(WiFi.localIP());

  // Web server routes
  server.on("/", handleRoot);
  server.begin();
  Serial.println("Web server dimulai");
}

// ========================
// Loop
// ========================
void loop() {
  server.handleClient();

  // --- Baca VOUT dari ADC ---
  double VOUT = readVout();

  // --- Hitung Error ---
  error = VOUT_SET - VOUT;

  // --- PID Control ---
  integral   += error;
  derivative  = error - prevError;
  outputPID   = Kp * error + Ki * integral + Kd * derivative;
  outputPID   = -outputPID / 100000;   // scaling PID output

  // --- Tentukan VFB ---
  VFB = VFB_center + outputPID;

  // Batasi VFB antara 0 - VREF_DAC
  if (VFB > VREF_DAC) VFB = VREF_DAC;
  if (VFB < 0)        VFB = 0;

  // --- Tulis ke DAC ---
  MCP.setVoltage(VFB);
  MCP.powerOnWakeUp();

  // Simpan error sebelumnya
  prevError = error;

  // --- Kontrol Tombol ---
  if (!digitalRead(BTN1_PIN)) {
    VOUT_SET += 0.01;
    if (VOUT_SET > 12) VOUT_SET = 12;
    delay(200);
  }
  if (!digitalRead(BTN2_PIN)) {
    VOUT_SET -= 0.01;
    if (VOUT_SET < 0) VOUT_SET = 0;
    delay(200);
  }

  delay(50); // delay loop PID
}
