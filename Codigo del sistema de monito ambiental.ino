
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <math.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// ==========================================
// 1. CONFIGURACION WIFI
// ==========================================

const char* WIFI_SSID = "Fsts";
const char* WIFI_PASSWORD = "123456789";

WebServer server(80);

// ==========================================
// 2. CONFIGURACION DE PINES
// ==========================================

#define MQ_PIN 34
#define DHT_PIN 4
#define BUZZER_PIN 25
#define RELAY1_PIN 26

#define DHT_TYPE DHT11

// ==========================================
// 3. LCD 16x2 I2C
// ==========================================

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ==========================================
// 4. SENSOR DHT11
// ==========================================

DHT dht(DHT_PIN, DHT_TYPE);

// ==========================================
// 5. CONFIGURACION MQ-135
// ==========================================

const float VC = 5.0;
const float RL_KOHM = 10.0;

const float DIVIDER_FACTOR = 1.5;

// Modelo relativo: el ambiente base se fija en 400 ppm.
const float BASELINE_PPM = 400.0;
const float PARB = 2.769;
const int CALIBRATION_READINGS = 30;
float baselineRsKohm = -1.0;
Preferences mqPreferences;

// ==========================================
// 6. UMBRALES EXPERIMENTALES
// ==========================================

const float CO2_ALARM_ON = 1500.0;
const float CO2_ALARM_OFF = 1200.0;

// ==========================================
// 7. CONFIGURACION RELE
// ==========================================

const int RELAY_ON = LOW;
const int RELAY_OFF = HIGH;

// ==========================================
// 8. TIEMPOS
// ==========================================

const unsigned long WARMUP_TIME = 60000;
const unsigned long MQ_INTERVAL = 1000;
const unsigned long DHT_INTERVAL = 2000;
const unsigned long LCD_INTERVAL = 1500;

// ==========================================
// 9. VARIABLES DEL SISTEMA
// ==========================================

int mqADC = 0;

float mqVoltage = 0;
float rsKohm = -1;
float co2PPM = -1;

float temperature = 0;
float humidity = 0;

bool co2Valid = false;
bool dhtValid = false;
bool warmedUp = false;

bool fanActive = false;
bool alarmActive = false;
bool calibrationRequested = false;
bool calibrationRunning = false;

int currentScreen = 0;

unsigned long startTime = 0;
unsigned long lastMQRead = 0;
unsigned long lastDHTRead = 0;
unsigned long lastLCDUpdate = 0;

// ==========================================
// 10. LECTURA MQ-135
// ==========================================

void readMQ135() {

  long adcTotal = 0;
  long voltageTotal = 0;

  const int samples = 20;

  for (int i = 0; i < samples; i++) {

    adcTotal += analogRead(MQ_PIN);
    voltageTotal += analogReadMilliVolts(MQ_PIN);

    delay(5);
  }

  mqADC = adcTotal / samples;

  mqVoltage =
    (voltageTotal / (float)samples) / 1000.0;

  float voltageAO = mqVoltage * DIVIDER_FACTOR;

  if (voltageAO > 0.01 && voltageAO < VC) {

    rsKohm =
      RL_KOHM * ((VC / voltageAO) - 1.0);

    if (baselineRsKohm > 0.0) {
      // Si Rs disminuye respecto al aire base, el ppm estimado aumenta.
      float ratio = rsKohm / baselineRsKohm;
      float ppmCalculated = BASELINE_PPM * pow(ratio, -PARB);

      // Referencia ambiental minima experimental: no mostrar menos de 400 ppm.
      // Este limite es impuesto por el modelo, no una medicion real de CO2.
      co2PPM = max(BASELINE_PPM, ppmCalculated);
      co2Valid = isfinite(co2PPM) && co2PPM >= BASELINE_PPM;
    } else {
      co2PPM = -1;
      co2Valid = false;
    }

  } else {

    rsKohm = -1;
    co2PPM = -1;
    co2Valid = false;
  }
}

// ==========================================
// 10B. CAPTURA DEL Rs BASE EN AIRE EXTERIOR (400 ppm de referencia)
// Enviar C por Serial. El valor Rs base se guarda en memoria permanente (NVS).
// Esta es una estimacion relativa, no un medidor certificado de CO2.
// ==========================================
float measureRsOnce() {
  long totalMv = 0;
  const int n = 20;
  for (int i = 0; i < n; i++) {
    totalMv += analogReadMilliVolts(MQ_PIN);
    delay(5);
  }
  float vGPIO = (totalMv / (float)n) / 1000.0;
  float vAO = vGPIO * DIVIDER_FACTOR;
  if (vAO <= 0.01 || vAO >= VC) return -1.0;
  return RL_KOHM * ((VC / vAO) - 1.0);
}

void calibrateMQ135Outdoor() {
  calibrationRunning = true;
  Serial.println();
  Serial.println("=== CAPTURA DE AMBIENTE BASE ===");
  Serial.println("Coloca MQ-135 al aire exterior ventilado, lejos de fuentes de humo o gases.");
  Serial.println("El programa fija ese punto como 400 ppm de referencia experimental.");
  Serial.println("Tomando muestras...");
  float sumRs = 0.0;
  int validSamples = 0;
  for (int i = 0; i < CALIBRATION_READINGS; i++) {
    server.handleClient();
    float sampleRs = measureRsOnce();
    if (sampleRs > 0 && isfinite(sampleRs)) { sumRs += sampleRs; validSamples++; }
    Serial.print("Muestra "); Serial.print(i + 1); Serial.print("/30 Rs: "); Serial.println(sampleRs, 3);
    delay(700);
  }
  if (validSamples < (CALIBRATION_READINGS * 0.8)) {
    Serial.println("ERROR: muestras insuficientes; no se guardo la base.");
    calibrationRunning = false;
    return;
  }
  float averageRs = sumRs / validSamples;
  if (averageRs > 0 && isfinite(averageRs)) {
    baselineRsKohm = averageRs;
    mqPreferences.putFloat("rsbase", baselineRsKohm);
    Serial.println("=== BASE GUARDADA ===");
    Serial.print("Rs base: "); Serial.print(baselineRsKohm, 3); Serial.println(" kOhm");
    Serial.println("Referencia de calculo fijada en 400 ppm.");
    Serial.println("Se conserva al reiniciar el ESP32.");
  } else {
    Serial.println("ERROR: valor base invalido; se conserva la calibracion previa.");
  }
  calibrationRunning = false;
}

void handleSerialCalibration() {
  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'c' || command == 'C') calibrateMQ135Outdoor();
  }
}

// ==========================================
// 11. LECTURA DHT11
// ==========================================

void readDHT11() {

  float newTemperature = dht.readTemperature();
  float newHumidity = dht.readHumidity();

  dhtValid =
    !isnan(newTemperature) &&
    !isnan(newHumidity);

  if (dhtValid) {

    temperature = newTemperature;
    humidity = newHumidity;
  }
}

// ==========================================
// 12. CONTROL VENTILADOR
// ==========================================

void controlFan() {

  if (!warmedUp || !co2Valid) {

    fanActive = false;

  } else {

    if (!fanActive && co2PPM >= CO2_ALARM_ON) {
      fanActive = true;
    }

    if (fanActive && co2PPM <= CO2_ALARM_OFF) {
      fanActive = false;
    }
  }

  digitalWrite(
    RELAY1_PIN,
    fanActive ? RELAY_ON : RELAY_OFF
  );
}

// ==========================================
// 13. CONTROL BUZZER
// ==========================================

void controlBuzzer() {

  if (!warmedUp || !co2Valid) {

    alarmActive = false;

  } else {

    if (!alarmActive && co2PPM >= CO2_ALARM_ON) {
      alarmActive = true;
    }

    if (alarmActive && co2PPM <= CO2_ALARM_OFF) {
      alarmActive = false;
    }
  }

  digitalWrite(
    BUZZER_PIN,
    alarmActive ? HIGH : LOW
  );
}

// ==========================================
// 14. LCD
// ==========================================

void updateLCD() {

  lcd.clear();

  if (currentScreen == 0) {

    lcd.setCursor(0, 0);

    if (co2Valid) {
      lcd.print("CO2*:");
      lcd.print(co2PPM, 0);
      lcd.print(" ppm");
    } else {
      lcd.print("CO2: No valido");
    }

    lcd.setCursor(0, 1);
    lcd.print("Temp:");

    if (dhtValid) {
      lcd.print(temperature, 1);
      lcd.print(" C");
    } else {
      lcd.print("Error");
    }
  }

  else if (currentScreen == 1) {

    lcd.setCursor(0, 0);
    lcd.print("Humedad:");

    if (dhtValid) {
      lcd.print(humidity, 0);
      lcd.print("%");
    } else {
      lcd.print("Error");
    }

    lcd.setCursor(0, 1);
    lcd.print("Ventilador:");
    lcd.print(fanActive ? "ON" : "OFF");
  }

  else if (currentScreen == 2) {

    lcd.setCursor(0, 0);
    lcd.print("Buzzer:");
    lcd.print(alarmActive ? "ACTIVO" : "APAGADO");

    lcd.setCursor(0, 1);
    lcd.print("Ventilador:");
    lcd.print(fanActive ? "ON" : "OFF");
  }

  currentScreen++;

  if (currentScreen > 2) {
    currentScreen = 0;
  }
}

// ==========================================
// 15. SERIAL
// ==========================================

void printMeasurements() {

  Serial.println("============================");

  Serial.print("ADC: ");
  Serial.println(mqADC);

  Serial.print("Voltaje ADC: ");
  Serial.print(mqVoltage, 3);
  Serial.println(" V");

  Serial.print("Rs: ");
  Serial.print(rsKohm, 3);
  Serial.println(" kOhm");

  Serial.print("CO2 estimado experimental (no certificado): ");

  if (co2Valid) {
    Serial.print(co2PPM, 1);
    Serial.println(" ppm");
  } else {
    Serial.println("Lectura invalida");
  }

  Serial.print("Temperatura: ");
  Serial.println(temperature);

  Serial.print("Humedad: ");
  Serial.println(humidity);

  Serial.print("Ventilador: ");
  Serial.println(fanActive ? "ENCENDIDO" : "APAGADO");

  Serial.print("Buzzer: ");
  Serial.println(alarmActive ? "ACTIVO" : "APAGADO");

  Serial.print("WiFi: ");
  Serial.println(WiFi.status() == WL_CONNECTED ?
               "CONECTADO" : "DESCONECTADO");

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
  }
}

// ==========================================
// 16. PAGINA WEB
// ==========================================

// Declaracion previa para funciones que agregan encabezados CORS
void addCorsHeaders();

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Monitor Ambiental ESP32</title>

<style>
* {
  box-sizing: border-box;
}

body {
  margin: 0;
  font-family: Arial, sans-serif;
  background: #0b1421;
  color: #e5edf7;
}

header {
  background: #10243e;
  color: white;
  padding: 22px;
  text-align: center;
}

header h1 {
  margin: 0 0 8px;
  font-size: 23px;
}

header p {
  margin: 0;
  color: #cbd5e1;
}


.siteHeader{display:flex;align-items:center;justify-content:space-between;gap:20px;text-align:left;padding:16px 24px;border-bottom:1px solid #25364b;background:#0d1826}
.brand{display:flex;align-items:center;gap:14px}.logo{width:76px;height:76px;object-fit:contain;border-radius:50%}
.brand h1{margin:0;font-size:20px;letter-spacing:.04em}.brand p{margin:5px 0 0;color:#94a3b8;font-size:12px;letter-spacing:.12em}
.connectionHead{display:flex;align-items:center;color:#94a3b8;font-size:14px}
.environment{margin:0 0 18px;padding:16px 18px;border-radius:14px;background:#142236;border:1px solid #2a3d55}
.environmentTop{display:flex;justify-content:space-between;align-items:center;gap:10px;margin-bottom:10px}
.environmentState{font-weight:700;letter-spacing:.06em}.environmentBar{height:13px;border-radius:20px;background:#25364b;overflow:hidden}
.environmentFill{height:100%;width:0%;background:#22c55e;transition:width .5s,background .4s;border-radius:20px}
.events{margin-top:20px;background:#142236;border:1px solid #2a3d55;border-radius:14px;padding:18px;overflow-x:auto}
.events table{width:100%;border-collapse:collapse;min-width:680px;font-size:13px}.events th,.events td{text-align:left;padding:10px;border-bottom:1px solid #2a3d55}
.events th{color:#94a3b8}.events button{background:#38bdf8;color:#0b1522;border:0;border-radius:8px;padding:9px 12px;font-weight:bold;cursor:pointer}
@media(max-width:650px){.siteHeader{flex-direction:column;align-items:flex-start}.logo{width:64px;height:64px}}

.container {
  max-width: 900px;
  margin: auto;
  padding: 20px;
}

.connection {
  background: #121f30;
  padding: 14px;
  border-radius: 12px;
  margin-bottom: 18px;
  display: flex;
  justify-content: space-between;
  align-items: center;
  box-shadow: 0 2px 8px #0000000c;
}

.dot {
  display: inline-block;
  width: 10px;
  height: 10px;
  background: #22c55e;
  border-radius: 50%;
  margin-right: 8px;
}

.grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(210px, 1fr));
  gap: 15px;
}

.card {
  background: #121f30;
  padding: 22px;
  border-radius: 16px;
  box-shadow: 0 3px 10px #0000000c;
}

.card h3 {
  margin: 0;
  color: #64748b;
  font-size: 15px;
}

.value {
  font-size: 32px;
  font-weight: bold;
  margin-top: 12px;
  color: #2563eb;
}

.unit {
  font-size: 15px;
  color: #64748b;
}

.status {
  display: inline-block;
  padding: 8px 13px;
  border-radius: 30px;
  background: #dcfce7;
  color: #166534;
  font-weight: bold;
  margin-top: 10px;
}

.off {
  background: #e2e8f0;
  color: #475569;
}

.warning {
  background: #fee2e2;
  color: #991b1b;
}

.info {
  margin-top: 18px;
  background: #121f30;
  border-radius: 12px;
  padding: 18px;
  color: #64748b;
  font-size: 13px;
  line-height: 1.6;
}

.calibration {
  margin-top: 18px; background: #121f30; border-radius: 12px; padding: 18px;
  box-shadow: 0 3px 10px #0000000c;
}
.calibration button { background:#2563eb; color:white; border:0; border-radius:8px;
  padding:12px 16px; font-weight:bold; cursor:pointer; margin-top:8px; }
.calibration button:disabled { opacity:.55; cursor:not-allowed; }
#calStatus { margin-top:10px; font-size:14px; color:#475569; }
footer {
  text-align: center;
  padding: 20px;
  color: #64748b;
  font-size: 12px;
}
</style>
</head>

<body>

<header class="siteHeader">
  <div class="brand">
    <img class="logo" src="data:image/webp;base64,UklGRsyGAABXRUJQVlA4IMCGAABQdwGdASp+AQACPlUmj0UjoiEVi80wOAVEpu4PrFbrsVo3A1hx+uXDHJwBGi9iX1MTfLvgD9U/E+rh/Q7sveP+F5XvTvn2/3P7Ve6j+0f7r2CP61/lfPL/dH3gfup6j/25/cL3n/+T+5HvD/v//L/ar4Cv7P/vfTX///us/u/7DP9H/yv//9pn/1/vX8Nf9u/7/pkf///4+4B///bm6O+IHya/P+EP5T9Q/m/79/n/+Z/iv2w+S3KH2Yf7HoR/L/xF+2/wH7mfGH+u/7H5keiPyd/1f8v7BH5R/Qf8p+an+F9Yv/Z71y4X/n9Qj3m+vf8X/Df6P/4/5L4/Prv+j/j/U3+A/0//j/xPwA/0/+1/8L2M/7XhJfif+R+2XwB/zj+1f8z/Kf6L9xPqC/sv/Z/qv9l+6Htx+lv/R/nv9T8h/83/tX/T/wv+j/bb5wP/X7f/23/9vunfsL/5fz/bYLfEtpuPbsLvQ9zhS34n+49h6yYA44UDixpFLfigWNPYtuoCEBCAhQffRRxdrWIkdruWi2xzHkh9OwOiH/jQTRM24DJhto8HPo5R0v4O+EoKTf7iH1OWh2N5liZ5453VZeYteziu8Ivf+UX/VuLTg7dhbEyrEMUyxRyPbrX/HyToN2R0qSucuOg8Ni58DA3ln8SDDNtaW0X1KHFuOlV4+n/I/u+7v//BVpD+q9KLKOwTqHubgcH1G8hUiPReyivTDHHtfJeWfNL9DCBt2X3YIHpGAl9kEigYJftYoL00LPJt3pwsBVTuE1R9GL2UCfAo37kr+H5SnIT/hrDcEPcPFDNtuYcfJ4218V0Qcv4qTSJCwziNfYsWjHxRsZvTM5k1v8MNrsZ9ZDI6pH3KL5f0NjxtrgdD+mpxOyI9/hBEtsre7YvU2pQ5/k2JGNoGhpR3pDS1AasW3bKXqrTtN7sc+649stXYLpSgEmzcD/+Ad7voOdWBVsZP34ZkZnr1mrctSdrU194wEfx8FujDf1HiC1z6/WEt/RGgVlesBabItawBmQ0HqOWzC1igtQOSv6+Ek1MFjbrEZObLBqcKDWOeb144Iy4J7wKeyNc3n9sFr+3/9SeNrqxIt15z5Ghcy/0N/E8Jbi5KivExIIn2X0ppiGp+uPv6gnWMRidMvBjmG7vplf3bEaxDiutc4arfEulNoXR79EVE/lgzFQXzXznyhSwROyz5SJzDrY77pY3g0Ty+NvLbRPFrT6MNxu9yjGhFJhjQAWqi4/TlOf4YIvHevR1wGh8Yk/L/8RIUmU0R/C4ZCMLVNo5Ug7aKGplG7dtay9W7JxxVWCHY61aTiEKQR+21+GMTvRrIne9OMi8kahX5QMBxkVwn449+2ZJfeuzWTlX9myg3kWGrqVYvNg99xMJSt357rCXeMeDEkxjHX/DJNH/o87w1vhJfUP33tiTW/2t/zam+ZZYWs6Gebe6N0KzvioAz5oVnpTioz7XstV3F01iS15zoz8jUw+32eY9torUVubfFH1y65XYVVrZI+qKlnms/7rVfM9CTTdGQEtoBDjtzBainCrPC5FYlarhQb3xB0JpvAd+LnLWBJpR27gXq3fPx1tliyk0gSyrjyG9ij0GhmHs0K+PNnIk9/0jxg0fZHqE9ktEpMR9Lak45tD32ZqGKnHcO8CXEUd2/blf+nYoU+OTq99TM9+DtacuSACXe6WCPMHepyEZSlqVKecSTJFIEP0Z/BFqy0ElQkboXpy6FruetGilpgc98uZBPx+pL//W+KVlHVGNBYf1Xh+H8oUMqIcawfGnmDyp0bo6LKARpRzjQWYUyA3rrKEoAFSWcPdSXZWDcLCKbgfCLGWabvy9JV5UG3hyANm2YKDTlH1Rj1huGLikI4LRw1jZT9o+ZNWd30NFSIsuuv7JhDa7Mi4m6lzGt1C2Qgy3cDsPlDbNWnRy5gVqubkokX+jan54jPKOghu7eVZzKpH9XxLqguN8VoMBvW5UhYIdZu8AXe0t4N36WY9fteBHK2y8/IZ6rubGX52nYEfSy+PJnm7wlxr0+Vv+CPZ3z26UcfOpzxsdaM8PhboP047QGQyVSej96NsTIRWAh3IF9LPfrlL9q5hDZXVms3xpGj6kEEgKPges09GaM+SzMqv+Cp/OIKLVEe7tlBlBD86XBEo9AMLSU1SK7IDcpaccxAikNqohepLkV5L52y3GFBPHZq5CjeHBQIDSTxSmQ+rFnWI0KFasrOtpgBzbJLNiRgiSpGWCqdxwrVYupwacOTQ++/eFmsTPzsjMkOYs6lUOndqtPSB8GX01Qcw/i9IeSDwrhARvar6fqxjkOK1/ES3krDom8uofSxZL4cXG8p4jEvNWxT+7tpb+GtRp3UZsWAk4zvDnCo82wAHWHEl4PDcwqOKFrDUgetAn3G3qhs2vQi4M8DKC+BKUogIxOhSFOSSNxcHHFTXTqZWYCd57EmZdPgeNBDIn2JkXGJWarYTleGfH96niOFoWFKOGETixZEUgRd9ObPHgLxFo4bXxjHtahV9e7sF4i/vUOdlBAARYwjqwG1kGqZwzRn62TJsAn/u0jFV/ROXwiSFq41nJlTDKv866l6WQHlnr6lMKfwah8385P6GDMVan3xrjWbua3JWp/wRi9CyNhmNPCdWUlaTXmxds+4ilt8T7A48ZWQ8CFYBOUEdAnVh0sCC+IZbbnLUYgocll6G3d3zsf3LAH/qvcu8EfneZrqRtLIdS+bsjq5C61WZF92ggL+w3Iwal4YQ55iABQYTUyNfrUXakB0xlLTTpRAh5bs7+/m0ohseUL9FzAwn5L1zTSS67tljzZkuYYQQmRNjR7ukHWUQlNDxEkarNPm/K/e+D67qWkbYi7QkUdNH8PGJOx1avODwnOc2Cag10D2P8yBLTm2i7knhbpMy0L2JO3Kz6BF5gCMaw/l0tSVNAhSwtGhJtRPjvyX+65RBHlVxbdb/f9P58y5S0IB8Gg7n0tqh4RoXc/7M8pKEaJ7OJsIYEYZ9l6mh+qicTDPpITxNn/sspofZKVTcJ9vwcNdkwx/3CrOanpGOZvDoAsiiQNg4i5sPNY4gkhBzGQJR6yq+5oM0DKcosDpJmsN8gLveKSyqZofiGq7UuJqd9ozxKLjBgOEGXG2AQJZinyw4kfs7gHP2Huka+xqC3pcVgOrlCAVhJeeTbuDrj5JOdGyNDU8dvx8sXwXs+EkHJvzXHnJAsZBuRriFcHc5AaR56BrlGFe+Ej1hbqZnUfFNrCcLXY+mx1d5vhQqKBSpUL6WSeW3+o/2CarLcQ3WRE5KAhHJuxhUnJrdR9Z+YMcYncAck8YGz+Zvl+gcddpaZDQdheMw8cLvVjT1frab5llK6To0hSwFjUpXcc3NmKxQZaNkMQvnJwvf38Cbw+adkYZeEesg13nB9qyFkfvLQD8fHgf6I6YP2/9UNa0LhTKwxM2wLr71nufNS6N3PPrSG3ImOGqduJgtU7k9lpe8vzsAW6PD3HcM69YB7OB/MJKM3AdKH8Oa5X93RCNPAeiUrwPLNE3kQ/PiR4NAY8Gto+Ri8L3BozKBBqREK+uHfmK2NLqzjkovDbQOMkGpvRYQov3DAoD7MGT4rro/7GOHNBsjyeATZV5PpAAR0IjltyYCiA0paWBE1zR7X4Wwx5XD2ikoylUDCGy63Ydr+dNRGPcHWMy5sQGQ/NLS8/gUMuC8f8nlhXdD68dTJMw/+U/o/1tenZv6mX3l1W3e7kJfyXgfSirdElMFM+8vZQ5lJ/eMgCR22KrJltH1ocNmHYqiLANMDxrA+txasTtkp6/yLHE4WsXFw3ArX7E7dOyJ4iw9Y7Ly7cv9H27Ijej5kpr8hW4ogl9gU0Hc6/lRv8xN3kGdv8Rz/JAl5OgxayR0/fpdPUJXEkmDn7w0AtOOfZbYWw6OOo9058yxLfgT/S8q1Skea1aaZXLUazgzlJKJXvBXd32aXQnBC4qGFJ2koeC+COEgXOIk0mO/IgrL9lgoWKveQ54joxrZtEDHFFLRdN/yqvMk/bqkUjAAD+vYrpff03iW9R//cv6C+4Tl+KZNzVmgfwYIyvcaFK2vNQ4/fdKQy2AJQ30AnQDHGnoJbPDzbhy+JEaE/WtK9fO1BZ+f2WOUwpiG223hwaf59oSOP4RDo/vqG1ozPhvBqc/1et3sGbXRueXMB3nl0EzSESCyRu/NM6T8YvqyBjNGcWRnneIIqjaRu9JTIW3hE+5IpWVm4Potq5/LPOIACKERob8OpRyUKSdEouIOyD5+BOqcI1gIH1Dq+vbvyiiMLeoj0z9uXjKOqS/kQzxtol3pRvusNjQWyt+Xi1Ii1EsW1B3foEKfamUjiavwy+fUt2qV344qX4dHexj9bKJTVIDVxzqu4Q1imAEf+tA4agf2jfUsQLfK33AhB6RAE4PvxhCg4FgL4cTU6OcMUwBiNxmr+JdAdVpEiXGyOCmBVW36kVLt05p0Um9J7oQyQCaewG1jjucmF8UjM4TbNoowuJy98xy/HVDIBio9PeNLzEpFFXjZOPE+12SOgitSgAgQRvkSAcfKbGag8Ca0Q1zGUBROd7PyVfihICjT7Y1griwtbrwZxU0tg1Wg3R6rAuhYBH3B/waHUc3DQy6x8c7NBRyiHguzXwKZzP0wSpWxz6bZBfzAMk9ri8TAmG0WyRkmCmLavBioiXuH7MA4sIFA4ZEe9sqtXzQZDSB+2QG90PMVfVzxB0cyWLlPyVOt+EUBhsxsuyZ8B53/6JGWtD/WzrNBI1bf/S/hjPkSAsc6PU2cuOsxBmlzMyrLXkScZZn2BIjsDrNkCzMSHxbGHOhsCQi6DbuxkousxVLBChwad2Lt2eriulqUOirPcSO1YduN7bFLG9MOLwJZDuNhFwJ1IHQhvhkCDuZQTYONtuHDD5Ysmh5pJbcZjGz0uembQYe+99D1BkLx07AVU6qiair2IlkmfjG9q2HeHlmDNOe6wsULFgmliNEb7acTq1OzLmTsMy0n2n4NxRAXek0ChVwf4Esem95HsZ3yAAWpCnVLsfbIxRd0UgzD5o/LbWRAbLiayI8ebnhUt8J+815WX4zi75v17PV6lywNoMwr0jUfLbHXEbiG6rxrNPVZb+1Dv4JV01WJ4zbXoPmr135A+601fGKzRqmGVmaigh7A8fLwGdP6SXG5tqfm/juuDDjoh0ucK7MIIoaop0icByYYvVfGLf6AXLXuvfEWr1360eQcU6v91MAiR6ib4DxjxlJhFCOODrTchzKJ3nZPtECzN9x3S3HhfuSaHhq8L2h5bkLBp4Md2FKjCtu7PI0jQ9iV23EsrXk2rR1rAkcAzSN3zSjcMd7/k1V0X531gJatfqY/zufV+N0sqCH14cQKwTyS2ucrCPyOMwtA+Do9raz2saG5blVJeEanvPwPwyQXkHMqQrFVaut7xqcRrGUKj27mt9mt1Al3MAmIMADBU4WGw3MBHmz1a2b1pQzLPzYrunPMY7lpn+K3xeEIe9pZrr/Et0CiVbeewuMEb56GYcMjuZS5SwC/njl1UHeOOpAsSZhE6DdLEzM4FW9rXrf0ugxNK7oyUdEL0gCD3xk8T7n0FD7eqLKPlqm2Ixy/wIh1NpZ8pwgfkp+n1a3sEbd1fM0pZcZE4nGdVzDT7QWsXSF9clBn2H4aer5pCLtthUulbumt4I2zw3amcJvHHVxC3+3huZ2zr6+6pdAEMQ4Aztg8SFj6yr8GYAmGwaTc9732GBVB1pbq4nLhgqJSueOK03fRhm8fHgadeKuJSoQspCvExHa4pasfbLiDV5S+2ueSDpMw+cw4RSlBVTOvJjIz5XCvcvymWpjqeSu30xJG+DW/uzdrepnzg6gJVvr+eVGSt/ZCIQCtlZ11X1PhTMUN2oPcxfbQH6hdfZQ7LzMm6c/jhqvv3xkzvZ7FnQYT7u9+R2VkgUnqxLfjtV/Ww4sL33MWQHiqia3WGJrrThUrldwyKswDPzDZjshYnfMU7WDSC5U37Y5KW7GGLShLDFJ1ZeqfRuHZqO3MsAzlXlwFexOOUaP/S022JT0J2ZOhNTWtkBdbbLQP2IUVMC1M03yqwjtZ4l9bLW83xi9T+tghcQod0bBvpg+QUjdt+mKRu49Lx3+qgYgGARaH/wbtVgIpBbq7jl3v/yqdz8QfrqTTK9ZkGZkln01O3HFq3e1B22UPrcsmOmAFH/Fo65fjrdEpcHXOhgap+8PxSktfUjv9kkwjZoz7ToxRfk2jB9WbiSKauEUYZtNlXVO6zjVN6AcgpzYBMP1bK8IxvD7N3BWSW5YZ9+KLQSG/Wroh8k20Td5ac598oU8pr6iTL3/C1yjdaXQ2DIeMmPtq4qtnoXH61XgwdHxP0aur6QctOqcTnDg8HYei7DzfAOGsxIEYNKHHNGRyRzT4hcLaEju5oh5i7/p/Mn4IeviCKzJEWQQF2YpludgngjU6udpSf+U/JTOIAef5sBltJQlzS0l6R0cCzlx0hzQ6oGCpB9MvQQviJ440uqgEf+wF/O+MPmW3UBHQAsnJgUAG6BJ/pDbvuzJDv2qu6jwjfMASQzJ6lnmhbl4RTIaez623OrBrMkhG+xN0SyY//cylYTi7OaY174IOo3gHSjgGxQtEKYLmqIbNDLhUjTGHbUxc+RZB6lzQt10k1pN3Zuh7gaX1+uyYkWTHtG5N1ZxZE+bCDFKiEVlLC3zjzu8j0uUuQG+ootU3iqOspb8MYyI5+JXBSqtbdOBqVU4yVQrxlMuUTylBoQxszJ/DAjg72LeT6jr+/UeLxXjJiwwvEI+aKA3648IiOYiIAhPz2Qmq34u+d++L0yXGKYKnWh7sLRBaQ+rTUVXn/uF0t4Tjux+yFOWtK65VTp39GkDLBPB+ePVZQxJCBcYh7i5wsNCNwaVgS92CaTaX4gEmrUXX9RFooNPL790ZzbKEAM03eKLKnmVE9U9PaBIJFgfoyTOVr09Fx+bUelww6b3JAV5p/rLToPbmPeNm0+mIoI95kZAoBBOP5KVwVBWXB4XimmJUkA2dn3uZPrc2Z7GILZmSphWsJIASJwpdL2RliVhu+Fe3BLiJWIB57e0KfUv5wpJWxyT+QNYfxgwg+kS/RGW9pIgiModMn9OiaImEoPI0XEM2x0lCfid8kpmyRfYw5oTgHV18i/Lry7WUOsvJ1s5BBdWehY/pxkUK6FYZJG7gyedRrpJN3JtJbjqHkCFys9Rj/D+RvB2jLYLi1KWQsFQTDx7vFl1vIXrzFuum7ns0QhuD7zIPZjeZRK52DPEWpcc2pXGL8/7nGXApXg65VoENvYt8wdWn0fPTxwxgZ4bDB2h0mzB0xuoRkd+hxoOHiRY+YdJQW+Zl/IaiUpaO4B/HtZgGKI4/f/PlPuzDFnczFvlZHw7Mg9C2r8k4sz8lpXzTcUkI+Q87KCQsGnWseaN7KG7K5fOIu85gzKqdYa7sd0muhmn51j6fy9bRPeoSZ36h6lt2yeapUrPa1r4Ik1MrWeycQzBeinf72zBMcFHbCeEL4Brefwku5RdzHEmQDh2pRP1pSX1ncdu0kdnjiZ5ewBaB0/FT1bk51OcL3I0HePSSO9N/3M4J8qgxCbn3fnn2KCtm228SA4zvMPCTnY2ZNCjxEdbVYbIT76BKkqmCCDX2G+CT4wiK2+2/1uCRVL2eblXDenm4E6Sqn68T6pUE58/tjdXAVHuHF31dui8hdstsi2RJ5v0nj2he8gU/cJ7pQU9pqF1oD01ya4rVY8+RweslYvWSCMNv2oc90OW6FQRM9uK0BgYeAY4Ms2X8jbrkgXQoI8H3uzBfZ7haM6aDvUYPxJTtXHkdeHb+s47QHAV5rv5VrTqxhswqheIzSf/xCi4sxY8n1beshxIglr8WFNwWYNUZYgdzIid/ylU4uh1YDfTW3Equka5HX5/vVzd7+XGVNrljkTRDC2cUlfN9EX0HmGPn9f3gYY8iPll+Gtv+AfAeRDEc+WV3YW45vvDO3VM0Imzk8OqYdgDmvJCba8Jc5FyMKcCXnOQImN5A7avrbLug1Dom6pgeB5vjpdD8xh8YqkxsVKBDJrEMIJ/uczewU9yBR1U78HUc1+dxHX287qmaGsmkwkjDX/4zFZQb2VqRg+ILs56CJZN0w4/nv2M0F8qsYpjbQ2xDiOeu5FeydK/v9uXUgpk8KoOU57x0aWgS1CB4nhJfVxlv8iIFVEtGr7Bt85ZZCBRJh43PGxGYGtyniVnKRMjv+2CgjhqW0RdUglM9g1W980W26BjwtwpouwPx0KFgGegCV6Njs7vZlp3e8q4Faw1WXFqbpDvntA/vlwJNzYvH8YMTZa7gWGjoiQrsfh4/CiNX9nts00O8lcTBXTdXSn497gaXFMxD2yOsSY5hObh2wweAZlxG7gBpOQTYhQyzNfTz1TvSp/4bIRB78LfuhWpPi4dVmFJxytRDsN3Z5/W2d+FFyxWC2HoL0td2l2p/uSEpBNb4JbnCKNuGXSirXEErXhXFDZZXjl0l67Nhf+E2b3QzlDlpCa2i8ks6ka87LhHBY1slFZsLJpG+Oj0n16DQO+SwsODLIfiG2WTQadRIRssKweDtXuDO4lTuHUQJS1/GdUst4/OAp4E25Q8UqDR29dHhjzrFpLs6GhlxWw3JQuSvs0sozOgGPJoIIGUofHXkv3zrXEbJLfUlz0qWrIqIS2FCdBpEthHnfIM6w8b6gkI9jn53HNbIC/YnVQ+jFV2QZVHvZdf5E+qOWrOH6uEaQ/vdYynoMALpqYWCCghBxnjAze7o8edTmR3K1Jg3f4wd5PxuCI62MAs/ZLQpdgFT3xli/nim/9rWzMTFYl1hc9jTz+cJ+ra9eFdotbPOzZN1Q5RM1+sS7h++QbHXb8DD1KIRtR+3eyMMy7g4FiUgBW9N39P3JhSeCvfGKYs6tJAxdArcpDGcel0Hu1sqqxfDbe0WwZRRXeGjNvWWI6e8p7TOTEDQVMjhiq9LYs0oRyM+uBKu1wkkTNhMXUHHA0P3kB+m0zD81G8zTBXmgHMy6D66exiNYK07IKVRAPMAi/H6JwJVpq5prambHr1gtSoGWYiBsrjKXOk6s7HkdBCIPgIA/VeoEKMhsmwK+kZ61bdtzgdoWK1CNUO2Cv+zdBaYX8m57c/nq8nbk3IIAvdUT2Kho8FBfaam4sfY36eUor8ZR7ByDo1My/L8gZmLgTcEnEZ+iz+A1+Oc5t+wzwOHIDV4j9m/qW9bOLR+TlWwv8Vycj8MSm6H1hOu/HklrJbNwAiW1S2X9YKqrj36z5nHzukw1aE0Qt6bD/IbYwWD1kf4bMPzK3fhiHnrqWmo83AAsvdtkngP4LLaK0GdTQNniEtWwCPoa/AjdF9HAMn3EhuRJ5jsBICj2rWFxqHaFKy873YxMR3TcfV42f5PD1SL4cFnr7G1nngIoUrI2thSHR2mEFqWXV1RmJBxd/Fr/uT3PbsHL5wAU9YpWQypretw9I92cGZs7kjyRQXDRmG5VYs8Obsum48BY3UjRn8xb93RZthuDq7qcyjiGtLpqOYTJLVJrI50d8YzgvEPcFepqF5jIQbtzhVuiGYJO3W+YIK/AxtcDfhOiQxMASXc/plwgYD6RONimCVFPS5yXAHaCe/3GlYbO8EHEL5geKvdJZNnznr+I1NO0v+DVkre/MU/gvkPMsBx1vhpfOug227q84GcoHmNuWujHy4dtW6QFbwEwaRdLEA9ZjUhG5vL8vWYTYRah2JKWfZ7MZCTK2yQLkZkAbIgOkRNt1anygd4Y9+eAXAfOYpiCodfHiDnQTPPsEm+cVaaSfNCOj13GXviauIPvP65t0/YwdAD8QHAAD5T/hzw8d3wbL/teLxy0SWlbT4qZG94mFAukxkdMF7lw3hSADCR7i173f0Laj2DzrAWGWISuFrZEOvIufUyy3jTn+UODKx5v8ISng2zjlDuEp/AyykvgANq2ZE6OsO2xJ4GZo2MFGspZOEC71A70zRsHy8eM9DpV4Fo98dT9xl8PhVupqGzp18SoHjmBfAkd1OCin43kYOkNw9DEJbJivMwsLiEGRs+HWwacOxQQFj81OcoH1Ulk4jvVtzRLG+AHQVVDlYtV+HFxpBBuogzy+rvj4wJn6n0K/SS5eTTTguroqmu55mNVaDfuIP13DW2aZJNhpcjuzidzouxiGto/o7EqmFddABPPpyFJq8TA2A1Lnny6s2Ri9gHAfbyTzc0R/hmvSD6bybsqdLHcslbT3a3uAJgCvatyrJgu+0IEIxA+sOznd2gRdvuJoP2J3/kWYVZlLY4CKiuFnyAGCO0NNvkYJIE9ORQzW+Yk/eJLtptSb8l6kjzE9e4105FbmwQQUhLurFt3qG33IKjN08GLzVtvuRZ5c0KE3LcR9kgHEHFIOuvxrVO1W/uXqr/W1wRsRom0DECt4v90x9WRN+aXjHt4pZIBqzVzS+aLB3pYFIfdyMUbgAwC36IT/JIgtlr9CNzBULl/MMG+XzmJQOStOK1CLx+6BB7HvG6MZjLpsIyvqNB4DujBjDm45vLr0bMgiKGlEvLHf3Mw//23FpJiJY2oVcH/NU/MNne+y/X22q7XTHtqRbnaAsKfCvycIdiIFXfp4sveVGJ+CLvWqIFWbTH5GlzTCvmG/YXrhdpqD4R5wD+YH2qB2xzmTf3ZBfdMcSkBauWp7O5D7g0MxeaYVLSw4Lv9HEmANZL8mhPrtEG2E/rzjDOmkDGEHuRqX4y68Q1ceQEMrEKfyy6i8+5nhkmanWPdG4VTqxU+D3Dr21sPnRdYKO4oOMed7KKjsB3HlKVcLHP4OI7jGvnA5CRao4LK1/Xh2XaR1ROiHCpkfk1WZMmsE8iNGwjTfg8XvCke+o3WU3NJEXGCYdMgtlGJ0UxvzohwR0iQuUKdwhPpUe+HAXncS4LpUwkdwyWoWO4C4fxBdx+fJWhBOPfPyzWm8Enz/eVwxQAfR5bpxA4Ft089C8x8HNO401lLakiq1moCcgYOlAP3xW4uGm7YGC1y2WIVBzbOCV+eKtI9hC3lHhzYvffwVE4XvZkkP2Um4vvrHxJ/Jj6HK7winjABfGNVNV5gBYEQXlcZKrWE8K3nOkPJA0Mz17e7In6xIOH7+SsDXwYhpoHGAlTmp0Jmt2wefcEbMV3UILTY8mmUAHw04EsjRl25zXI6pGxxw6TmHXKZB8g0hkQDwEiSQWiWbkhel43DdcuUYXv5YkzLLSULYAbuFXFocvUArAj6dcD7R7EKQwhaEXRBInJl3If5/+f8yDwO9UH5bpisjvIchhkuSaZnxDdjc6fgzvExsl7ivb8nVPbiFN4FSpfDB1npXjeiol4U8+nun8KXdjXmCpa742N7wjz2+6xXE5xGwOnpTk9gEegEnWOD2R5qjqClP0hA76m7kWKfBr4gej3hw/UqMKlfUAFPpW+o82sqqGI7NPgMyrmwVGwbmIV12IuPyUuEP33RpHZLGBInTYBI1bhdRxvBRvlRfNwNYn01CsjRuRZu/SD0idlQBQeEfCWCAY2o+SfsiIG4UgMeQYLn2DwtCt1DX3QTmRMYd4O7XAQH8RNy7Ii1FAnBmneHOfMpvr0OR3bic28mWNEyDVWO1ywr3dRLe6k+Fp0/RdYzLBZjT6uyzOSmC2IbK9vdo73RFFc8E8xGeNoxLnST9nCAaYGBAClzWeNeUiXlB9xzm6ja/T4+xAe9FuzI1yLalJWBjHMXYZ/uLPxb1J3Bf7moVV2gX7eAGTs/xser8oglDQbfvJSTMNhP5T2MANxHyxiMpMWy3+QwG3b+TmcoNFCdbdRcUmRkYHUwKyebXwlnuDhDru7pwA2rjYyth2cdHtOv7hpvBr+/4BkxY2xumeqhgEtGrq7S2g2DiUygBkl/PcUPtv1dn82wNwyUsZO8Q3nbFasUD6OmW4edP8N79h3s+WTeoyft7WxrclR2bASn4bCnyOy1wXoRb4196gMBSfhYA0rm8esfdaH/zikX18r1VGGMGOaWSFlumJbrKsM/IvC8Z2wtHw1nySIfalEcVFzdwhpeOY/ZHrO86wChRXKwtwp7npy6GhI4ePri+Mc/WOgzoxHvGj0ijeq2Q0Aa1OF2F13lybx++xgk/1XOtl7zOCWAusybCV9Pc87KvZEyWb2HDTyTp0tS7Acmodo9wXehBGmADYg5xv0gexLiq8uz5BCxBbxKlZEFx5r4rYLjZMGVKY1J2HSD0k/F922SyWmb7z8brIHldhkMYb3z6YOocNh5BcBZnAgI3hTWXOqwCuGpY7ZxBvH3StlJCfqQ7kw96RXH6JPDH0a468L+L5SvYTJGWAFVUfqlISILg7fqx6NGaVyULlxgPeXh8JgBkm88lN92tawG5aDCA9OmNkk9z3KV9BIHW4MjbkYXtp0C4pkbXKi0JvE+uQUZj/HzuIHNIrOJon4k3gVbOWxCfrsUWeviNkaZTAJ7os9sDzV57JJ/mvVM7DJm95ezRQ6vkTxDqOUjwwJaZjYoHHSGhl3+T+cDo5IDKHR59T93IlM3fU2IAZOZENM0nbHbaGWzWa0oFb5zR4GTFtlhdJR9FEQl/jwIO5D6pjQWbF3u7oPX33e0QVQ5XndYG9cQt0Rqx+2T3npw5maB7kccwsS9EzAqPZydvdjF4ZO9C+aptlMQaSptCiaLvi3bv0IToboiS4Wjwcwqx3KcZmFatH5k4TC+3xdDSBx4/gNzF+vZ6dkHX66v1ohUG69I3DC8N5yNMGq6hXXDkNDc/AXrd1ewF0ZZPnBykdEinaXkUsW+FPvajFVYU3b8H5ayv/ToiAp30RBGJJ+SmJmfxpU5vNwxWC7zMJCPVFJ02wJUzW69/nEPMgLEZuoncT59RsVDBPcvBzVmzgXHmPhSaYzxR/KcQpwPH0869RNJykptev7l5/3vQUeA3XX30RLCKeaGFkJC3PGz0456pmUPdJxusHjn+A/X2M1zQVcrHZBA3l2isJkNd+vFF53xRn7rQDEAzq1f4nORm6Wq3b9ylCaCvulMwaCOTFj0YCsZ1I/Ehr7YIZz1Ufy/YZTVw/8EP85U7Wb9RYsi5pzn/mQum4VnldMLU9H17vyGaTJoHs/20Y/KRILcpOn9pAjdP7dDXF6QXWGtJ7er0mer5OEtV6IlD6k1TIMiq4FUbGOiEGT8PRUvwskOHiyzrWg2/LurVfz/2YaC8ZDCycoUyrJAOE64r2LAMuH6uPbrKZA2UgpQx/fqFw9eCJFJWeIEQi3Mo+uPLigfni34wy7UdevDciG73eEbe5C7Cf0ThO1A7r4SpWZquOcSleSTW3yF32hVacL7YDpUbBcGcYDXFbcjbbn6OOYKk6bCGf6xAIFzcQNzRg6RUflT731LOvvciZayxd0onLvPLgrL8jv65GQ90V7iRNBz6EMpm3PcN2wnpcAQtEXJjWE0Zcjp1hZ2579NudfK5+lHtROLRWy0KVKtC4mYT9/syhTV0HSYJMfOu0GaFfDO4WN77ieZQ/Onu9kj4M0vT5WBuxU7b6FAIbw2u5QJCEFOxFySMEoYeBu5djwDX/j6EBipkTB6cXvtQFwbnctY1nSGt1p5t9GruRTZWEEvxAlZp2SSRgGHa1baddd15IFO9TvrLV4SNBa6hAnGt0uitotUblFu8Qd6HGbDj4gGmpFWePGKOBQlM9XNjxrA1pFIASldGopF1YQRIk6nOC8SveHBQWT/FeTUe4f3e/5rSzJRHC+U9d00t1tgsdEIZDhMDKxp0YN/f4+zp/7mD8Zd/7q0EAbJx81/hcFAsLZLIsnAIe2+Lh5dMoNaa+gKtw044einc0J+9ISveyGZBR+kAwKHTs7pzAt1/5FDvDeRvrNSNElcVXFq8KvvaarDNNG6iFpfT/KVVnKLp2gQHd+QjVnXu2mGlpm7O9Mxry3j216zMJi7XjGQA30MT7/XyaODPO48VgdUE5+mXOBB1tKoubE/Og8l4QLdMPvKDfHfFnpqDP6UBDG3FMfV8XtHCrEfVfjv5EtjGmWLr23SiHYWsfqwvbiogCszDLUYHJG3LtEtklicnlNChm/YzMGKKtCYAf5Dyf22h3r8yEV9wpLXJKc3/RJLtofxnaoiYthNSWkDju0DNfE1hL0gswOf69vIYn0hiH3xJIzJY52K3RekfKI0FGBLdKec3y1+FwQbfR1+eSFgKTS/D8ZE7MAMUc86PDCf8+Ahoa6J9ScjskRjv1GKFMDEjB44csjnbk254uyX4Bt6kcB/L2tNxUBGO7gAMEugZLvZReUN0xAsRJoL6oBk+E+K6fRZ4cxoj0/dOqmJPSdIgT7UYOXlx4kZGLQJ1BPYA0P8iaMNa+32JbNug1n6iyc3kJVg2DLWHZ0+xQfgSDKGwptI/FRU1DRnebzXn15Hhg9mtz8wOCPFkYwxARUB3JNBedastNBu2+vJq5RQ4OtpwcofRVnbE2pS2kDBUlR56xpSfnW8DYu8EHMZxqrl/Bu+gVX2oZUdefH6ZNyNep5EG47Z5hxLRWc+3/DPzDu3Ty0jIQ6Rrv+cqKRqiYTr/CH8Dn5jjzsAQJ1vIcAn9XroucJyEl5c2t75A70Sqzwk+khUWEVsER96cTfCyjolEzdYaXVQZc9ma6GITeL+IiHeGjF1EH96D+iU7qte9mMkpS1I8rFWJ51mNIuTCvaBYu6i18oOUOzBKZNeVbo3DY4O9oria7t6avNcyjkyi+logguX38zEBX88XtVzX4qrgvbWTPqlIev2gh0kZm2pzXvGJwS1zCoZTUNFh2ngb09jJteZ0tnpxfgL5pM6YZfPuBqQTb3RYd8m21DqYINIz55UF5LTBiY7wub72EgAeR65J5yT3rxeXwDrCWIyuDq1nXaPRu8LAl17YO3+v7niF16YMz1RkGdyC8py9TeFOm9ocAC3Pr0OWrFvQPgseecRzhxBCh8e4287t03DyEdTWPVnsYByM59tvQP1iGKRq+BaI2caQhbebTIJmCfAcEf4+atp7t/nCfYr7gGKQsjB2IJyJsXXa+deyX9MvGBvb8j4OugKePnW3CPEb3JDGFHqSb5gJYoes5BxmmcNNHpu5F//02FgpXAxOTaLWyyhBOC9B4oJthxR5Gdqv4XLe6DnM+RUTNRu/Hyj5vqz0gg8QBZCX2jH920tIKwG+3FalD9/DDFN+Fc0Bx8giHXQwmxDMRPlAoXkJV4Xb3mRUgK1nWZvIQiLBlcZsX5cNnR8Q+XolhmULd5a6a6gWB11vxAA1gT+X+90OWip6sqIr4mDTXzxMjqrR6u5fUdVOFuajHud7DeOlZbirGDyi4JrNzLWFMlvLIis09YHs3Hi2oy1bOvBRprT9dHbU5lRNKP5fW92DRLTd9lhmeocSw2CrIeLRyR4JTtefO/sFnbqBFMUk5JmXyUoYMQ6BNPwkAIkNyPf7AJ69cSJHZomw2BhHq7OFEN7/KUqyS3xT0Y+M470iarttkoLY1MukhJTUjnFxYhMcAYCuqQn7XLtlHYyecrCbflkRbqdlHblnrbda98U+nv2TuP8s1qdN/kBsKV/OIY/pTSeVBCKrAsohoY9B6rnxhuzFLjdg9DtTdCWR+R910d3JjrExE+lxZwmJUm5ZvCwoiWqvxOyKqzs2WWewT5fmHgx3+GprZuh7XEUGuAZweRA7TJVBHtALiUlgO7ZteILT83eO3lVxM9iIFThlhEZ47fQkcoC8axMwUp/Dkxr0gj13qkma6C+oAHqgdJ8fXGNS8kwXpGhisgtFbqgpaEmkCgqMwXOviZEl2dpYqY4+uLzAmouoLk/yeC592siOnMhpy+SOntu5ZApywNmDp4xITSpfGElJt9mRwgqg2iQRVYmhXZb6cwxIcrbuDYELzDVASr8tngxg4FtN9cd9UgfvyegsvKlXPZZinfshSewAZCuOS8qAkdMBhtpoo+D68cNvFnFW9HqC12jcvO1792DzYF9FstSKXC+rEhnVqi65uGiHvI/JC75wReP/sAoar84zsToL4LU2vbkrlS08PHzhZuGXUWrmwFirCPGRbwsE2hU88Q8E+7gjRB49n9aP0ydYrxQDw9WizOJNB2YJlmF8pQjqyDTJ9sB00wNa9H9la/Pf3ivGNit8d+GpSUdzDDmkMV2m5nQNK1LP/atSSCQ4gEH7zG6+Otfq9Kvfd/sIOzdhOZ3L7z0gc3eFA93AUxeQ9IGbjPnjP3bNSGrDXjomhMF1Cz1O+YYqxXkFPYRCseQCNcz9I9gIGRUvzzYihhLN5fgsNLVu7rxyaJG4DadMseOQAJCfyDmabZCSJ68nVpUjD9psW8nLlAd6cpvGk1b+rSHY39P0D9G3RmF1Y/vVVbZLregTjdPxd2oGFnaBNhaukca11/2MOPDrX3nBom40E1OsRD5L1HFmbR0H+6NtDS58lKV+PODgmhaHBbl4ZC2EhPSmJhdJRaqgOlr6fC0FiBrbXGqgEqm2NNhA0TgRtRdZV8/oXNQNmxGQk5YXtZqPPOyQ7F2pvakyZawuJNxyjUD3HzlD0NpJhQNMpkIwgSrj+QFKAF5Q10D4swJ+ZVd3WngNb8pVXnCOGpLQ5Jp1V+IHjw3c2brG33vn0GfUazkUTFmzLmb4HkuMV6c5HJpS76MA/03Hz6bptZ9D8YxyYfOOyCPpDW04f74NnLusgCIR2XRqGK4HmjFGtYt8OUrDEOdrSryu3O2fdOWXnzXqGlAwTSAA6a5Ik3qnR15U3UMqohWINbhRWXSrlDm93+OtRyGKYEN0z6ylCWtJ0ksOCGy3d/6s2tHMCgUW3kat+PdkAptTfI8xTHZYW/MrRbBHrUmCwYDxh5Wl5VVSIdRbG/+bFV0T4hDaWVrXT4N7tNmZR/PvbudIt+FgOItpKIxjkVKJbzarSPDSxqmFxfKdY83Ik+LMc/sytpcSdjEAqaICzTjy6hsu4xthDCxQrnF6m0duCqbKQoDnCer5pvLT+OrzXVocQJ770JGjQnlWIe3gS4cvNmPEPVgHHDwACYk/wLmSsv0CTx0aqEWALk7/6LSAPAWHnh0h/ZAEd1e6iHnrALKEAHixN410AAUHwfq68wmfW7/4aAG9eySUJqXNLOLd1Ad3lG7hSir1pE1M3rh0gcciY1VWCGwiiH4YXzGdGADx32edqzS5duOclaFY0+ztWWeaUP5Zs2SA7L3q965FFmz8rRFHwaWrlcYgzYRjYG9wiBWN9kYK9wO8DeDm3qE4a8cs6QPyCQcCiw0XqoyWz4YDzzenhLTlmIykVVTQ80MGgoue7DqfeJBc9ZTl6Rq6l3DyYo1FZYT5YhQkpRrALqidRaw0t4lPA/L8KOEehj7yrO8cKbf0ux183K/e7tmGcimzfcHkXMxGX7MYSC57tmEb7BeDh0tcT9FhWR+LyD6j14lzAFTT3sZLEK/2dfXsLD4dXgNn7VgFMt9ZDAi5fMgtXNN5T0oLor0HVLKZBbMeo8fvwv+wTjx/rRHf/Ri//kZtf8fOSQEV0WMywZat19LUyNPRdLAg8hPPgYYc1LnSj8tm/DfVqp/ViHiklbz64ijQpXvE8OCAzl1kMoT1248Dn2OdxZZ32b/3TVaeUJ21XICnH5s8KeQM1UzabKNc9pVmBCjc8S46mYtS8yqVa7yyI4O0QfVdAANKXT8lP1cvFNLznCn3u6CTwUfFxTFyJIGgT/uznrOXzKmd896+yo6meJmpkTV/BSiJT6ShmxJeS2P5yLLF2R/qt5c6dj9gsyy5VxhfFmJUjQSOFYcSXHxuiRBmVaPHb+6HsmCRvsFDvn2RehQXfU1Vpt/eCA3zrSj4i/R6T7mx49JTHXi9FtZiXFnMxLvfMJukyUSXX4AYrmH61dOjgXm+XmQfMJIRtnzinqNco5LywCLYbNZsDZzvQ9T0/KYw/TgbfBa+GIX+vYpW2c77VAFoBdqRH8leNkA/i2KdhBd4GWiSHJFwZUW7n2XfZO2wsN1d4IUIO4SayEy7xCF2ZWXICUJLUPdsIhenjRSYCnxK/6VuAyzrPxpLHeDHOZckN8wy0Bzfw2/o1WkZaSEllqSMAr6s8E3W4I0+oD0ViT4yg3/w8QgLR5t2MAc7MNUzhpu3pwwtP/6SMTGsAgEOksdbCA9EsbBfbsDJPiMcv9zG32bzYojWuNaNrPostYIjMZGgH7PEVXLYY5jyfnyDyf+LPz12Soq6725TSalZbaMMgaABmlBTV1otOFprXb4s5ktqQwXeMtr0Bg/B1mtokGIKgHSOFRdfm99v6kjnaIxj4NML8pysC9gHIxWwXr/w/9Ci2+aLCxfNaPvz0Hdop5RrTCHp9JIfiL7Cbi4lahuvMJ3cAYlFOnLmo9Iz/oEKze54ZiNEz3Kd6+g2umQmVuvuDkFn+CXkEVcBGa27S+CLoWJW1G4ahC145sbTnmSktLTaAwBlTApfdkQGI4KRRM5p320rlBTbclhhDPCeKzei+6BxFqRFe1704SqpkRwofcFSWjPx9MVm991jkZKrJFIZBge+vacEVaxZtqwnWH/NXn73lQsMVbZFtjn38YKRvQ4hAK5tsJHoz5bj5J+Ol8M0K9V4j5dKEsfy2x/JtOHuzSIa4KN78ujebuxsf5oTmtdBSn8VRUCWU4qBFQq66s6sKY41sheQv8JB58cJuxiWDOvkwPFpkyuUlGtiNru6lcR26+SQkLJj5apTkHTm8o56KeYZJWH+IV/9dQqFaXulQlvVQuTrLtpe2tGfpzBPrh+EFA7ZpZaBH4e6hmdwcdpl2/z5Z2qkVnK2//YvtwhZm4m2p/qew74i/35f47DWrDtJIp6z5fJDgYpIxrNCnC6rjHHMpLlCAxAAN5qbLb9NRKMltvcJ7oQD6/HSgI9MXw5L/MUZ7QDm3zKUnL0vV66VlI05437i1XDJOmQqfUCMcBgQiNVDUvpQnwunz+4Y4NnhET45B7X4jxsro0qD7WsTTXkZYw8dPR1pPTI2gTlXZuTZejz3fjYv7kMz+jxJE6+3ndiuoOhUzpjaCPtUKF5opQWsrfjuMoA842O9fnfwmhx8LfFKU8tGQLSKUf3RIu5aIJbkRh9fZkJk+tCeLLB2JvbfSktBsX4oKWWHM3dn1W541Hgx1TveyYfnLY3VwI5Wpdy0QHQzlXm9XiSDmIVEdX4m4yKAyJfwh98e0QvxoXNtNCZfyQKOjG9CsnH2yRHxi07D/l9JmkHOpQkwwgJjBOggLZ/k18TL3c4fqiAwrn0NcOnUkJXI1QHYrTyrVGZZWtRy0duw1E9vb0c4mxCxknoO4fs8LDZMjtrTZuT6os7nbhkNVBOhI1uaGM0/kf/luFXJaVFNuEFnIOAKLD3NtyVPyjS9qRQNFCrIA3AuRgNciD1dBehsAg/O5QyzL2A1d8bTr/UKdWBbqMCBfGPQf1xMYv0KkJQpqZNInCFa3lZybTwJQryWMVDUYVrQlwADZsB3E+G8PtQgCiUWa0Vne0O+PBODpWaz9+jfB2fbdtAgkgrxFIDzx/6WNEEVvV0L5keOJWX2UK/8mRwOjS0v3Zn/PdpdpJ6FPMGyV4f/XHLhByL+zvg3o+HQ5NMjN8rvwuDdh3/69GV9+uwjf8LGGbgusK+Grr/CoNsqlnXvae4VaPl5C5j4711ZNG+6GQ1nJVTqR3ESpIFionpOr7ZIp3bSbAxsXbFITqSlVmiLDGErGzfcbr69CHz0nEkd5yKHVHVvkdsOkxiCa+4Gklkt/dSMihOBoCctT5d4r6bm6sMXyF3GcRM98C+DHcLgIpYUyxdtg6tpH+2eaJJ37B9R0GGYWMbrzUJ+arABWDko5ctEQAlzzd0ICTsEnFjNlh7qx6v4LqJ5gnuacG7/1nHkCwVtKpDg/8iNrv8Sc4ACgqYoK7F5NX098/wt1K6Jd1aX4vMCFhli4CkhgOpsvhtERdPx8/HMDLhP1G8BDksZqoDAU/5vomIGB6g5QtvrA+axxLdK2T+gOdVFy6w/Tv0BBQu7Xj15XBXjbCxlltUWpZhP5jGj7GsHdVcc3zc3K1XqhxIb2GOcAg97keY5vrCj18IB8J4hghZbzxgItO33ttxd/A7ZKCQG/EnnM5IvCuVosNjLVOcqJiszD0o9XH1CFeGmbQQ0aKUtttodaSfrR2XAEOmm4nayotrr7EeZXSDi0/h/UW3QMmaZ1UVbUYD7WMeCzunvnlZP/GIN0Z8Kr0Xtzlm2aCXItYbQOowgVaGpYluKvbOaglZ7OgeJPb6962HnrICjoxiBtFHv+q0UInDz4WpE6RHGfZlPqdC42JeIAwtGjGuWrppf3OwwcYVnKC1xj4ab7Q8YGcHyPldVyfN4Xdjxo+yS1dY8s3RnnoI2guZnpXFwxHGeDqe6r+gtuvFjmqv5gyj3cTVpJ2Ef85J0Vl4wjoY/ilGiNGe4WDLXTTSXB0ARpMUWdhYvh43dYE2GuRtsu1564wv72ZSrpPskV5QQ8BqH9gRDhVEGgOBViKwXfXxwJkfXDlISDtLyljfRV0V4r2d8ccDfNuwmksD+8sepNdFopnmiR9IyJ4JmqG2gHpSeYC2WRz7kjv62p5Wt5UEuH2MiN4z6FNj+LxN8ZvZGX/ox8OC3yeLFqUzmBLyfTgAhczRtUNIKcDA3PudFInT6lD0m0szlS8KZfXP+1bN+vpXXn65aZhegJxFpSLKHKlPup92wHcCgvIG36t6Yaw26GYRqYtN3pK2lAo5bjppvo25XCbTUhRzTi1MAtFOToPrJ1l4fCV3gdn2RhYXmRSM11k6eduv2TReTo27B/C3vhX02xpKNdblLGNBnEZlwUCISR2QF79Bww8Hruc0kU8OZ8Lu2nQSqX7Rebx3DJdI6LBgIVy3dk5kxMjVjLY8JgrTzXxp2nk339W4hBcA51Z5X41zgmo0iR9X+w7QQSxzUJP6p9eR20cbcWnJ3mPybBhCQF+ngcE9quGPtMBJDj5ksTUr681gZbg3BiA21UDAubMfJGJD6zNxMjdmhIwwUcDqwsP/02E7WN/sKZClLOy1C+K0yvoFoD0gH4njjFXbhyW9s5cKL29EKWGUWKp7l7aH8QA9JFMVYboAsNc4GwzUJC+EokBmgUbyxeAMK0WMKKTi/OaftLf0ezlvouUFVV1huTL6aqySVuF3y45wjAwF0njVcFJ2QIXoP7SyCDECitV5l8TJAtJ9zNYWNzokH8ebOa7rxJvqC13RbQhQ+HPLYAfl+s0LsL2Mt9N1RtnIgsmETu5S8bPmWKqO4LKFFABpZV+dELaqYNTJajg2FW1UJafgYfLpgtoQdNaYEY9BPXkXJhVQOubrydyPWa7++bi6SeTww3r7j8mSILUp4GSF7XC1i2wFDdlqK+y6Dqi8ycGXCMTsNd7reF93Xv46dZqMoa6ssTZHz/l7G7ACq094EnjEZAtDluzPJYepwHf0M3V3g4QPAmxVxcThG7hY83W6R19Cv0ZkmJ5cKR4NO0Gco5gRhHbyoHKShzvsR5+srO1YDWriaauds9LIxnQ93NCiuomjJ2dQUDRyJ/TXkBo4J+PR3krf/XlrIKOHflxYw7W+1xqgpni6S++9XJtirseeCk81QJZXdI3aVYYBQUMCP/QwXauaeRKW5RbzM5SYsMTikWDcz+XBWlNn8Uvn7aPIjfq8BI5JRL5ASUiapCUrsYVU0NTzwf8AGcb+cWV23VzpNyn/dbcadQ1eJQhJ21xVj+W+gynOe2Or3VpX+hyhf/fdlMtoBgtb4iPRMrP7ht4TdnAVyJbxPyeAqTVhnXbKCdBiLFNPDnrM9VNowlm6NTs5wYgooTql2RuCbW/dKkDaV6WMipBdEAfla7UVlZZ8jjT14HhiLd5BVBvs/cgQHkYQ0t5cIvOsdA1AwNsgDlpYJetb77+bdTn72+MkYFvXxSh+Pd5n2WooI1r7uvV1M+StF2/0TRBD7FHi9a7D10V1SQTXW2NXIX69nKX87v5jithLuo16Wrf0CbJSXuh1u/B2OkP9eFPDdM9Kj6WbVaLUhpc3ofIH15IZnBXdmYV52NJBpwG/ihEm6h87+kjQR+6EICJatBJ+JnSLD5vS4rY8+P9jdFAvHZurOYRRN9VPloPAZTgI5K/mhG//zU9QlzGlXnG4BAftrYvJLB3McaFgWygr3inVT7q5dzcEGlapJnOiOh4af/tYFHUf1mtzJE+utCLn8WixTTfyGqF50puFAJ02fNF0qrHKMw5U0Xrn15uI2jhna71r2q6fQp4t4DFeUWgzs0LROSq23C6eEtkyj5/kU5NVp1FsATwCEw9xTboYkB60WtfNTIv2Hw+q9rFI/ofMppVjxdT++mpSmp0BnIegse6+HWRuH9HKwIsmG+2+old3pLwGUhEN7pnfnBEYWMsub1Wygbjnov/yePrkmte2DX/eeSlOxDOMLGX1fB+Mi0ZlZXgS95llyI+XoQHbA53Mz68mEAWS1+d5SAFquw5QDZOLZze1LoAlnPVKNo1fQBansf1OGPMXHhynLvINaTJJuPOpTJUf3aRADL3BSRxnG3FIbyFhMgI1SpcCVSnLdYDRXOcGZJU93WREZij/r7o4DJsduhudfsO9GT+yfa0jOjzyZoqi8VZ6XYsDs1mnq+T+sECkNlTxdkGbXA2NPMs18Zk9uEDhmiTiXM6GQ8CMUFCTjdpfa/4zgXEFWdTz94bbv1nF+geE/EPrYfPgiUhn/f+fzcBjMD0xVDRpJh4aU8O6Mz642zKk+h5TVT1c/fR5I4LDFWWhgAk3uMhNXGW1yd1FnOwDzoUZiLb4Eh58zvX/GzvWVh9/HFvFk93acIgMCF/M3VdKYRwZWZnhTKc9suQd67N/3pqbEtyKcL6NvmzK9a0oN6YkFCfR2f8DUM5feTsYIQZVL1TS5Ln8yL7rXUzRwFoQ9tewg1k0TpVVh/cQMRuTNDRXElduPnlHZO4xxpngwMOJ+fTej97JM0rTXe6TRo/qyebQLNJWfRt8jy8Kt0C8lu9SLzcZyyewcPKQdXp6fPRnZcatwyJ4O7TSDBx5I2+nRmPFR47c8fWTHy+ah6b5eX47GKJr8s1LCoePUtxAm+9ipCiQuWXwQznbmX30oglqbskcWvJ5Ad0ZMQAztE1RE0iZg/AXzzwGwau0SefqZVMaombFajdbRPQlK0kwY3GzECXsLpv7ERVvpz+3cM+Ufd89RwKvCmMrnEn5Twav8kmNsGeaSSTDPDwKjGjTle+lpu1qc0vQf/oQhBo9h3qIdxqudRGTGcjiqgel84jikaV2uICMb3mGTfkC1mGC1i4I5FOq5Tfnb4br8LDWEv7rHIQWhCENMOk5dzYaLO/U4PmQv2dnWKlqbZwAwH1VUa8/RQEUxt/DqxqqIrpJDUAEhyBV9jw+jsIi5QcHWlYVhIYNEn002iPN2qDOHZc0mu+01WTgFd/VjYgMOZ7HWCdDMiJUnNJ+l3Uq0d2fuXTTU11fG7CC+c9K6ioIyNzaZB+P7Kvf/oqjGsihkqgD8Iqu2YSWQrI0jHxf2HSl54GdBZk/ONqhvwXNUkrM93oivNny5jl4ZjQ9t5s6klIfzkOkEO81rQrGylr4k7Zteil+DiVLa/O1I48vVvrYX3QKeaOTUD8wQyisfV7DpRpuVHvnAtIz/x6rmAicuJ0hMODAW4Hr5jE6V19q1MQqRdhK1OmN/upS5dxkj39orJHL2GXypfymBLRXJd5Ydi8ZgE/RNqC2QKugQcRELsprciZ9qY+610+BBzpWONz3g1Jdvd7yezC1Ni3+P+T3xVDa9aNHEZiANlAfMuPD9fsYi2hnep3JUYwV4QTsl5bPzv+DdtBSi0dwWiDut2f1TqqHZ/gvDWgDpYP5YNcaNRvahP7i+YdOo8CBE1L44i8r9/0dSXWcF7iHFS6kklzb6UxchLBmn7HAdmSIK/rdrVmbXUW7IiehhpuNPIXr211CIEeukiM600/ygiAGCaLHLbcnPAq2IE+iepp3QS05qgfXM8X4BwlugiT3xGieb2xuPu0zoqkFJRf22hcfrssd8xtYUYx7FhCDlauQVg6A9oRNdS1Mq+9RqY1wcwF8bEahnRwMkAlYCAxifj17EAjms3xtVnhneI1Ak9sEXGUonto9S6Ej+QgXOhhqcTqwek0EMxGHXSZc4Lq1GP44OW5d2EfdyChF0T5Ju9EZJn/jrDgZUqldvqGJO1Ic6zdF+Pijt4UixaoLqu932Iw5Z8fFVscd30ahKrZv3rpdVesIytc9Wc3EosWHae++laKINh2avw+lLNhj2tl4THEdS6PGUl0Xsk4hYoEthvZnbjNBmc1fD3kYlZz6wfx7PGjKKb5jLx7B+gZAW/gYvtCZZr0TEgqwsSonBavSDbbRqVanSjGt9I6T0m53BD5ccdh3AQ0qWHCFZXPgSP4qYyUEPhN3Qv3Jzv/NiQeD0k63deLMSggyJDXd+cEzsScUvKtp8/rkbAnOYaZkwAM1+p4QxK9C2yyJgKwDPu2yJ/5jy52DOh1avu9g1OcDXaQVqRLobSbUbmKDGYVVJ/nxCaDONbj8oHPUo8PK6Gdan235LfLv6Zdn5EeCi0yx9gX+qamZxW3BKDK/YCYs8D4wWsOrXaCKyoD35mZ8BKBtyqEJ6MyNR2zC/QOHNgPfKkSowhbQY4RP23mWTFizNWkSdFgCIVDP/dW+Jp1M9pVae+Hnf3dR+OmQ/6giiWDZ9CYCHjW8n+s3EN5aHx9QKqR6EowC7ME4hyMdEIR5mSPYzbKGTHNZQGt2MAkovdSFIcqy1jyFPFhB9IVv7o7MCeHC8xdEQwu/9EbIgSYcVSu39XnFm0ll/dkb+PnnW5iEwQozcpYNshZ/ViUzxfBHk/i1XGkt9hn1GbxhRJlGg4R/0I3mp01j9/pbOkmkQw1n3vdwFFjcSTmZ5N65GhsG9fvrizQ2sDnKnfGkC9YloGAuX9YOO4eG/P79AFfd6EgIzRqnLBOtlKP1TfOvsDTNRggPuOfgAjfCOx7qs6nRmL34Q6rtCHmA6BzQmv4H7CcW/0fz52SNo3cHjAc5WA4KrJF5oxNfgLXoSFaZ1Nx4q7wMpfXgOPbPdHuIqqTsoGkVZDynnvWwTwNIqygUzfktWuTvJSErciXTtrwwzlqyGvs90JxFWg4lIYjhGYD89MUaRuPsF4rKqJuCehzNj/2fKKeMwWYcdhVtBZ08HKQ0UIWDwmEeJ14+pNMSe78Kl4RJCctJGQL4bxWRTZsDHMNaViAN23x5ibn/oVihOpl4Xkll7J8rT//rMqn0SksC0Qujo80o3VMiV8CDqGonHmtJbkren30Ju6Hx4D8tz42Tp4M17Qb0TzBP/4uchKttS2a2gXnD8mBCF60WNUcexhCyQUyeew5XFRMUEfDQZ5V86lpq/2TQP4BHJsMofo2dRwZzLAn8Uviwyfh7QdBorqs3f6hLU29Zaq4raLHsEj5esBEoOwVS3ziwlMm6lUbRUrlskpcLwXIsRdCVmDONJT5Fg0ZFscK+K0cEopcZpCn+U7Bebev1ymELviKCsRfuZnDZSQCKEYpkTIH3IGxNi/ru2a1JbaOY3NiXI0iH/bI6ifnp0NpFS1I8RsgDfTODZ02YJywEzVxwJvzUu1GH1cxH32tO4Htly73R/6DzaOMKfWmey/yVLlbbcdiY9wCTPptCsoaui6dNvnRUQW/7KEZp0XB+G5LaUFy8Z79zUy6HD8jd7qYU/H9q62Cj154Lhs23m3/vjf1yFUBKNwdLh/jwd3PW00O51xcuRa9u3z8+FIymZDUCENgx30hmHnT8GZHLpQkl0VGCS2BFRHyDuIj20NEt8fyBzp8qRPfy7z/kwNiGs/eI+9MKoJ8LPdxIaGLVKNkkWqXtzhrmt205oPXO7TpzaYwBfKHJCgLFejVw+U5WbOyW3ckqErCNT8DLcYdhFdHP3J64NSVpIcq5To1Xdy0bfzv8Q6+c+MO14T3wlQsB5bQ/c3BdBl5Pi7X76XCPyiul5JcjjvMxHFBjaJhLxXxDQ0osiQyNT/918vGbToYk3wG3h7/7juOJ9RRCm1FqEijZNE/gymzg78tILGUTl4qaE8arWlDDxAhfcPsQUc4GKsQrAry3c7RqZhZVXuMwZQ2UifqmF7PcJ4qwEyRRF9ldUY753syLIEiDM+dLljYnT/d1W8Sx8mC8Usf8Ro/HgGivwt2eHKDAw9NyLkDfDQbtn4Avq8KVI693F4s58BpxbiBOjx7H6kephlORoods+HlJJIUXbEcm7OYOfwA0hhCOnYnztneliJ+jhWs3SA8uNu/RuKNscpqHXdQJvZFbnlk0oqEyKEb3URVb8sY07cqmcRwtcceAAx2aZDA35F3Ks/54HH93+Hoksig8kFu7wMeLXZevMVp9LdSpGiYjsGZlJ05fFhlq1+b0jch8qe70VRrhVxxOLpWg/nSzg79Af8IoF4VK27F8QNU+LOU+xKMxZBWjJm5Mibejq69DDdYtldNzGVRqqPpUNY4c2Kk5ecbcURuYGKUZmZlxugH73U+Sw4DFOI5CLTO+2BhYPh+U84Uy2sf3bOPRuV68baGvsunb/q8nWtWOBEIPBpz0iqqRT3QAl31IVHJyQ7v5pUJ2/301A9A2tfIFFQ312bXuUkNy7Mohx33ZfqR+ECtxiCszFcu53TeRHMjHlWqYKjKwvu1MYMwrq8dofDK4dD9sQKaqR4zI/W3QcZkmtv86vTnPv3+7pS08UlKT+qzt4aagFaOjXOmQqzi9Gq9sgy8HJ55etW9o+RTBdsMnaDB5nNxYWRxMLUZm8sEVlJIuPr7Xie3gHz+5OhcDdubw4ss0iPQG0TUBnEmRlob5hRBk4ULhLmpfE99qPucZdlBGhv9DlNuWTigBI4z64LfcKST+AoVkCcCrjIn3hliHkRbJFUZvkdIm+n9eXJVFj7CFhiwNAsqwY5CNPe5ZUDGjFXARDfcSX9QnLAOOcSWZozIyGUNVIg0cgV/GITjH2NX9bBHuJMaEZ7KlHtPXOP38VEVh5Q/K9i/iXzmlr6Tf2FWr/APrgxnKEBrYtOh2+gW0yEWcf8vnxbnfxJSqA/YkiMGdXdXRPz/8cBpVO7bLtx76VlPxZkp8MT3Aprlv4F4vjqbuuXxAWNj9FVDPHIfqVIhRka5HUtz/tLJMUFe3QdUrSw540TGws+PdtcTlFpwvjKJknO9HkHwaX54feKZYafC0XK0c2rHoNyAwRsVl6XbbtYiSQp9siNJZig+SCaRvUulun7E7+8h5xGq23SDLfSWnlfUUcDP+AwTjIC+W/gzfTjuMlsqER5OTo2ejpAXVwlsac7aZcTYjWrlewDppFbGb9qcY/GhLo4jmvTqibxXOv+RA1Kn9sqjF2Bg6iPov9e5VLF1lPQZYPLNJLB+FIgwHKuhhuzrQzZlXdfeSErQGWR24jMTVdHAOl+gWZXDGTgTHa/DpQOLLjHbUfktfyrWUBeAN5pDlEVHzYwmZ3dxvC1AbKtbGtZ3I/nFgG6tlikKvXfgutkrZ8vvcaKFN/FY5oWPehUc0qFmQnjA6TN7c+Bck0AEZnZly+0F/AiVzu7LfQ0a0dO6juxy0z85L9AvTdiJPnRbTUf7WCx6aGKYUUpwqMpc599XNgujmlrjs1B2UBO4LiTrNNxJAv3/HitKUon8R8Vb8o0e/LnBB6hiU1LnBPnpJTj2VbL5cecq/fGI/gI02PeYJ/QZ4EXkTCk49PyMaEJZe69I+0upsQXVPV6/S54PIviYYO2aW2hoGiZa6JhgfCv+xQnatv6dwTJ+RpAAZKWr1MhFOOtSD7VRBIfSc7wfC+wZwwuoiGQJPcrOalQH5rkOQ2CKw7O1UYuvmyTvD8p4g2fvFxGKToFNkZTfqcjisPcXenCNqaHJ1LLpy3Jo+ey++0ttRaIrIRZofnLCDmh6EpBeXyyOKn2hS9bxqXV+Xre39R1sFWadoPChH5v1DcxXg5WPfFvqLsH0CF6zkxOE9kY/w998sPTd8kDaLAxGO7zO5l9ZLH5936oOY9mP8LVatmjYJ371E5X4MNhsLavWRhikJy8LIaki0GS15zQkQ9ZTDf9ctm0DYKGzl7zksBjddQLG8ezkfIqSMMp/JF6J3N2sVE3aDZM5pL1pFuJgIjx1zUjq/9n87I9SBOmwRSNraqdr0xP9hBhUhMbEefEpOVaGWALZqd4EawNX29Oqm1bE1Ybrq0fLb7RyH/8JLS2YW4D7KZWTLW4ni4IOgnuPQmZCsExBI4qAZWZEhvYMLpsnE+Te5Ef8DOQVW7+G3E9XT4P85AKzWSqC1YjHAyr4k8h7uR+9Lceaj+2aCcMy8DqHPTr589TItZagCorbugh/Km9S2C1S0LX3CKHbq51ucG1cElvAVgxw8V01NJOG3tCs6TU4Ti/Bw6gMvAoblUnA2PEGwT8pxux+Go1oif7PG2vW+TaYLm08whslu666y58eW85cSEMM01XT/dJcQJQutHGQajQnKshKIDQDqaE31OT6BY2bvoxgOdyOaPbIrQdCtbJcNqpEUkFijH13GjK+LzCZtNVmIhz+FVrTGQQ5UIWSjvtb7H4pdjPhcmkvmfzBPGsg+73rP+rTqybVEP0QyyBNjLPaKhFZ9ZdL9ps414j6wLhNrLR7mc4SzMx8XQ5f54JKht+Pd46D38XEIttOzOL5VjdwDa94PrwIqwuts7vSOKtE+dQ9aFnL26ZkSzBBqqL/2FniwqTaU6cgnUnFb4lrX1T9wYsxXFaWcmheGv0h4cr7XaWJ+iJQuqFH1tFwiSRtdI//MGD3c6EnF1JrtIThTUSJ53XekMLm5Qf215NmgmdjZ/WSDaKGmAGIJ3z1xXImVN9ysV3UhS/eq8g7F/SoTWttnGlgYe5+g30ttwf4CJl3uQf2GIJg6bw2yFpKApOz8Wt6D+W7/HRsBQi+dMBVpvPYOAT4vqD2l0lwFJfiOkmP/zqHadfgZjzZXhRhIEgzLN/4qThssDsaJVBTzioi3i5RfBNLJDVdSW/Sq4diLk4cMvgJ845/KKPYYiP6IlqBLpZ0CT1fielJ5x27O/RTOIi9qtMBk6tksazO1TS8vyZjLESRfSEuetalGNPdVdX0xkfuAbA69zvFBdgg2+Z9KUqgJLdRC4QuFJ50sT1flRGRRwPTs1cstjMUd0AnVbpBPTiY36F95gY8ONhZwpi6Mt8UPjLviIC+EeEHk7ZnENRZhjeK3y0R6AM7G80sGSrid1qCtxiWfJ12uqNYVno3SaU0OH6DxK/a4bRE+RFwX9b9UtccA+Vn6KQFn+j9VAYUWR5gIDFio9sZO/BK55XjQAQzUyyfC1Po73PLeH45ZpT54uIoGTVRR5ISpYjnzLPn2dwXjZLrZcuEyWahsK9xJ0+ZIRFtJXygdE67TwP5iDFF23zETkXAMmSN4ijeoTOTf0mhvkQIb+6M6xaIzB1y9uRqjgUvx2vPfpSw7JGjtCzPIuWB2heRO2B1aeBljojGJUhlaPD/oXxSTxzc4+SYk/g/CWMPXVSx46diMrdMRwMUZ1lpZtVE+wBh0UCT8TdDqWTKIGJuQAriXiRuapGZsB/KUvYJioR81ZDhXtthyEhUjQdEBsXCNPDkKRHkOrmQHRXSStnNbm2YXhPQ5RboJ5JSErtpY7+1dJoSv0q2xxghU0H/eI2qoAeuf9cZQetiQsH2Yg8uLsrbAdxEBXX4hDH0Bm4mtKrM0MIMLhmP00Lwail/5OGi8Mt3Ei836AK4H+FZFBrg8OyPvl+pLbKSHTzYogtFr5qUD3a4MSr+n10Oen486GjbVBo8TJd95kWZHoba/jqCMnSbqk3LaamipQ7nDnDE5KKgEoI0NVlfm9CRiEWy9fN3IHYGPHL2olnxs4vU20z3kWnRjRiKRsjBFUINipecslJZ3CEwj2pncvy2OmHeTTzhbC/NzA+urKAhEQEvtKg6xAYY6GiHRXFbk0cjgLXTmTory++/x69icjCnw0u7/olrFfeqYO8mklujR773/1+DWrHJ0MtG3IWpUoJPdeWstSl7LNaZNmm8Y5FxQ6APGwSKfyMfFpLVhEt30GpmiojawUs/dxuCUD8JdbHnvmzqQD4pxA3MQZ4MR51G53Ucn5ZPYxIddiS96CN0HjuR3Ja6QKevv91kF5PdIwkM+rnWgjQNqe5pGzwCD8f0Aa0Cc7AzYffenV88o+XOx/mco5DmpHuXWQkaAs25QeiOfjODpM/3a381M5BQSLHgFsyQgoV3oHugp6lvhl7n6Fq4606LQ56tXrRzfi5phrfEOaJ4jihPy6k/TTmmkAf2V39ocT3DU+8yMR+gUKCvJLUWZpyl4vZz4jMYcrZQYoyykwC24eiaVkrpsbZQI6sAavGAyk806qqpJwk50PCJtJrTd3QFzB9zRWZVGM4JxrxBufw/V/6Nw2nhA7W2IUALZf4R3nUMTHud/98TcOCBtiXjkDey59NvxukdksY8UcFi6ammNWQEx69bHeT5jUgNlrzQyyOyXnJxGelBc0sTvqAqwVngksCW8Y23XhLLN6h32s6/p98peF6HJwVSVRxHRLp/0of/jmCLLkXlUGhqQ37UONQHf0iVG1Wy8RPEQ2BmJlrcWuOF/c9C2TyZkhxnmuPdH3WzPLbzieiZWCMWeMP9CkSx+mdn5fTxMEoLsu5DUMkBjhgzf9EE+WdEEXsytgaKEy3hVUQaq2qPoxQmCCWnWNXeS7bB+LQeMVdfMpxhC9aXPOvtCKOSMfF2qfGAke+kf3cciFdwmW+osTb3w3oagke4EqpxzK9AdY98sU7EHjVOuszocnhLd/twwfOGDMRpQinWafsI6Wu/9wSWEE33yyA08XSv5a9ZQvVklF76HhunoF3JuvU/WjxwsA7+tNoZ2glILDhYSNS5MiNajpZXzNC6p74qvCW8b1xeNF532jTLQSynUjxdeK9pFiDmkPpXC84vAEC/bkzZOULFntpKIb/HVSThuECxv649IDZcrv1h55Nwhzlx26Udpf1vkFhOabsm1bwUik20IMBF/doncyXlqcWt8AQhZMV3Y1TM9/orfUlDT7Q53KW1gMhQ03LAoQI8EDVHEFWXD4zBRTijj8Nv9hZAEb11vkU0kXbq4A5/zt6h3RBmu/m9UOrEXYsiV0lMHt2N4ZKKK0yVdzLkfuUuXMgupf/dZrzHKUkjpg6Rpx7gFqRWfE9sxMZCS1aPX68kVIDuT/KfePFVMnveSLbVGsbx7qQgLMuFhSjuheZuDNPEoMGbAzcVWgMLOMssLWvv9B/XjICcMrAwU58Jy1oZo1nEfyPTXelcHLQTZ++jnyP6OICW9Mcw7MClng0GyAySNanO3gTsd14eNGInDe1lsE9sM1e4blRh62+AP4uhU1lHb0I8DaIFTg39sE4W3RT2Gj3Wi1cb3DugkMbSUgty2rtOZqTBKSDw8aQXIQjscGodAZkgPtzEA+l6ZUnsZrbwxEFcrle8EKieHTh5dCO7K1TdudEOdc7/S9pVIt+g5AWMRSAHc1pskzD4CTAXGLDzrT8N8tk6l6yAiYBT1i0FtxTEO9apCL7bhdunkbWzHw8VyyTbHhmQaHMDWWp3dUQ0wWB0hIouNk9Lo9pTjUSNO4gJWlVNepQI33SK5OmD6SZ0xQzolKEOcXoOF3cgXFohZyeUmASKaDirQjjyNOC+QBJ5WhpYUnbvG1g+6dGSRKuE8kr4j8KzDiU20KrOy06lQ/KaCqL5BZ8ZMryBoXNS/pJqPzbpTUUSwlvsW0d+ox4MoVs0r9ahWsoGq5b6UXLsjDO0tgtiH4MKVTmOXjZMos4ZHO3/iXKxGwSA/Psbe2qd05jHoW+a9GqxpOeeOfrjXIKANRpr2M7tSdAXmty17tWJYFhdqFO7uIA5KUhlEi9YPco34RS7tZDRkFjqSAdiyLbzmj5Jkp3PCXyg4Of5eTn/zDTdYiXZuviKSU2/XwLXjoyEWMvXLhi02Zg2GN/lt5Vcmg3ZmRmfYZn06HQOMaH2rRDUAgC+BZQXGPcfPboKznFXoW5dDBfGO3zJznSe0KM8hmcPHtCcYg8H+mJgzKWhDKMK5eGfkaHoE8IRi4W07DD9hKN/Q9N+oZo2mJ8J9D5keZSZnmMJ+nd36vYclYRwJXVPa9eVD80aaS78qWdfcawBpOAMkhFZ9XpbYGWbMeg2SeZwbuvDMlw7N3cbr8Mw+TsxOeeWPUyQKWjWAT4Od9ZWPrwxe0YBTW4uxweG3whEaZgTqWN2ucmW3nBl9C5mDKZCIACI1E4S0toznyMjhywj0IfI3Y1DMOWfjkZ4ydl4ruEXzTyPsxgEYnYKsiRp9WwElCeVaK1o6gyogWS8wr8MWrC9ESleS80SbgpCM6RJB2nB824RZJ4t2Ieevxm0XuoKLqNgcLeLCPF6woirMIZtq/8zPJTxnii6cySf0BS1qTid5P+H/LxgSuO2A0XpANQNA7h1a6RI2DDhrx5wSl2T35hNBcfW6ka4Rtx0t7gkR7+JgbpH6i7VY3Lzv8kQQp9WurHxlRQkwC4QCF0yCQhObqnnAHrDU5tB/EvlhnspEH9adXZ+/5sHsHZYFXSUC4nK5YJb/c2BcXpxqIqpFI46W+qDteTPrVlA0OcWZH0Mq72q6kibAubpENHvFHxHgpDxcp94ws+p2nq3yJJVoIgoO+4W/O6GfbPm/3PBA0kK8tL6QdrxHyVPrWlWTVubmV1/ZVCR1nP9T1bPhEPy/F8iqFKk8N10GvxZ8BxYlhiP7Txs5+VxMEO8+FnxQdtPAFtlsw8ARX6zcGpYsyVP46Ma6Vd4c5r+lxPcyqArQ0dsrIc04Se6YoIldoB3dAyIOK8we6BtHuOG5AlM34UYRgjvDFcOeMJ+LeS2hVYTtCr2/BJCTKqfSrBI8BBzK6TK5/bwPXNpgjgLopKwNCcrgD3te91g+JJhOWe1RaA/XMS9lst2sTrm3xhoxEEUlyIpHKvIDRg7Yuv4xkCyvb9/QvyL2MDrYa9sp0M6O0Tq5Moc3gsQ5q8dcSN9umFlDjl9cYmxb09Bze6jqM2nnRfUwQVSq5SghlPozyaPkQL3K9jGXeo8yhi5Yq57vW4jQItVbxS1M23JaZ+QPfev2sp8IhBewLPSeTFx0JXVQ+jEclHyBViqJRDWr79Cfd3l+Tiy9LfNp9LHeN9LY6sHBSDUTR+W7OE1Tw7cmO1dmerKo3zJFKKKWRHpL28yzCJIdgX+hJGMELkRyWFMQaqMwvQHoUnEQ0qzr/P2xR3W3EblD8nN/4KdGM+zXDmu/2sOFBBHrEW0IutpIaCNdlvRc3Rqs28SSrn1I/IM8AgR82HGggWDaqQtFOEa7lNdTzBYf8jEAd3vqnexCPZ+Sb/woyka463HNFcLfPXwDhulIAr4d4Ud0sZR4PGEArj0b3qOXLu2WZV5xWBQS0DRUk05O1Kbi9cGKkdegxB+U2I3p9Bm2JfFajuZcYOEn/SnNnFaUNYi2JrCNUahdSBzZigtTz6MMcCgI7sPcPpibWhn6qNdRHCggbYGtHF/d866IPJmaOozibKQzzUQUIUCurP40ZbqdmMod4PlzDf/jA6PmgYxZuGrYWt0TgwzpkFyYMkHLVWifw0hBSealD7x65admsQobb0pjJXKDie46oJ4NLAsJYMqH3v9OrNVVirK+nsEwzv/PgmO9BTP0x3nchBFdQTyFuMsGZiQActMHJYO+RAYFaRQAGxLI/5sY1OCYwWs8w6zOPn/t0NME5ExXBF33nFTQ5zpFPHwg0w9Ml1HehREJwNd+ysazWbSK7rwHXxbyNuwSgW983Z2dKh75P5cDZkoDW2qsNvdSTrciy6pCqDN8Rputwmgp0iffhFo436PdVcA6BXSCOr/GZu9aN+SUuVt0DkuxZiZlJiHrIRqASGDweATupouec+CugSqc/NoiLYYTSKh0edQ3dntVH0pz6miqf4EKdnGGNu0CXeFnnZ9amk0aJ57G41N9hwEk+5XV7wjfvC3d8jHvDvtzrb9XU0pvFEW83pJyVgEKEcm4Ji+wtX449/bGuiOyfoYlyVdTl3gp4MPMgZTjZN+Zr7pMQrTt6hrPEEDKww1wN2kS+VhO3RAhLgr0SvrMEe3HZAglnkFG0vuKvNkQCwRQPzk+2ezPFuryLrSQthLlmF+WefdQN2NfRggMYJh5zEwL8O+3Lte5CdTS0QUzwgKVFN5x28akTcU9s2b4KaKaPCYC+XrO8yNK3hqTdeQviBuxS+ttjm/rE480ZqC6I7nx7pb2Anfv7QG5fNasWAWQRVqFHuP73KTASN/h8QOTj/DM1LwUUiwSuqgVlQnWS2Z4nElyWq728KpYgZ19HApwfjGwE8pfv8P4P/UDvnWA2FmMBm2WRTJh/fHWXNnlYJs4tRgqksSjA8q67tIKULkq+SOAPaNx/TeZ7nAz8zCUKvE6b8N6NTSyBcmFI5UlZuQ5KRBMFOlTPQCYQBv8UQii5+zr9mLKKq0aQhkthba+v5+oOZLNmLK5kC7BloSKbxbX6zw105gVriEu66eJr7dO1dgr+kpf3LewRL/rWB9G6lrSGEoeFUzwIRio3D7tY4pdXA7ZA1AiysG5qvTtTNL8F6Rf8+ISeT8RYU3eq5Q7FzYW3JIxBw9ipi33E9SkA87iN9dIKKcYE/mzKpvGgqlfM1bS8SZkNgqvv90yVkzEFp8OPZkfeABIq6bW/VTum/i5MsOblsHES8AgIOVQnVTtViy70eQqfXWrt2qN1kMkojGmtFheKXU+GuxQ+FE2qHh9K0y4mrC2OVbIA5CFiE12aElxaEp0aj4aBIczmPqeiaL/8JgADPwwH+pgLrwjSxK0XZ/rDRH5QkWtgItxNsofiyGJPG2QOodppcqC/Qf0Y5Y4//TdqconjprCbEjGzdpiVF9T+SNMEL/+h+7nBgEKxfpc411hsJ5uxbcJwIBoXDr3bB+hcHDDypgUsPcwl0NjJfAfVHY9ZVOG2nIAQDrAMMGcmjOiK6uv4TkPxOYxyJBa584e4jwS+CzxLIYG9eyTfqQaj+AOSR6Y5spJDCyfoaMV1M+D0zV77qvnVmk0uCIXfVbBIrMquLqWZuOeLD9s81IlvU3tS9GP1/VBpMphb8tux3VX6c6o5ebtze2wJQaAb0M5XN4z3df114C+IJVYOZo+90GKGVsvi8n1PIgF03ZdF+bmdOg1FhHKKUglZFmEUL5Hl55mc3gk7cbwo0v0yE6YZGVIxiSLdokjEn0abFBoL7ldymTKyAZJvPp2jsssZNibON5Kci9WZDWjqYKIf3ILuvKnyzhalUBg1rrzq4La5jbiU3tnIj0JJAKLrZ2pEbRMB16hYckY2KPU2LTu8idH8M01uITcRSGAFFjpCxEFOEX/ZIQOFTXgmRHrdiMtISJeII+n2zXaD86yrwDbEP4c8f3d1/9VKfLnJikdmK/fSoE6He4WJng/t/UJx9ku9/7u0X87AVQn3sjR6ADeuPhAHTQ9bvAgkm5vz2zrGV29UK8GQHwzY8WAZK7NuVWD3wqx6fhlmP+yPkSC3mZAWwAPYFUADDnOdycfVMu2+/oYIHJo/M8S50fZImsbyGD8ql/AkUI22h/nKT6o/60h4YFi76zPqSl1kN0TUM/i1enEjnAkPgjQeDF6iE6L6SCgU1UjA+WjuhRZeGSk5YiOW1qQsduvrNUf60xowLsjU7OSPsnpL32HIBdGhFZPl+qkCEgLQpJD66ANQPIua2Fmx/b5ASGt9Sf+BNZvZvMg6UTrNAHz8sAHOLqcx0W+KldCbzbsDpF5Pesw2HOrw5qWiw9GxwkyrvS9X0NbMGCJYPum4mLZdJQB2uMaT1qJghiTgoQIB+lI/ThwLDo6C71MEIIFmqT6YrLky2Z4ampQmjqbyVn+DxQOoqbNhf2KmTSvlv7duyTqNBaA7Y2zWJeClHuuwjMotNjwD4/sgqIov70LDTCKIbT40Jtt4uTXrNi/LIFsxXhCW/YalVBmADnGpguwo229tWj9/wmiIMD/4156DWfHsTIjUd/Tt5OmqI6Fb09CLmLOz9NqGpuuPlbv1CHqWfTyL7JjXqH0geTJXI48Xcpa0gdvomRroZajEfD1lXfun/SMM8rnWVZHQ2j1KKymK6t95vaN89cWt+v0hFB7Ick5FL1eqnO9W5OrtnO0Ut10GBOnhuTcyePr52Gi76DD4WVlHsrMsxFGJDR6PHiJrP3+d8TwpaYM5UT5cvr0/by61lecrufBDWOo9Gv5yj3liJEjWesBCMqS0kxJzHgA3HroBGRvOP7vO+6KxgMkqTcn+P91HYIYP0gJBClAk1+u6FdIhnTSbb5fAXNmrLthtXlq8Ttat0YgAlGcwBzDUxUtECT2NCdwjeF6gAirp8g5p6n5xDYFVpYSmNZCegrlsJaST3awfnxzIqjlT+7+nQuTOUKBJ7sK9PdGVTTq32LiqcOaNxOQ3f7mWwtXFqPo6vvnqyyRQXoUmRuN2HHzc+vlGr/uvPsgbezwIjHhTJ48gRofeK1uc8CJvwNHQRMkOQGSYOAJoA4f52Rfm4IUIwsjH9zGZXlWHz0YCHBilt9kpJpGnaDu6E8XA9nB+denoEINO8Cge3PPR9ve/g8FxP3vBp37JQVdlLkJ4K9Ebe5MUSmGwmzly0vEuuWTHgWs72kdiCavhcf6F+7bpiNf6pySH7iD1CqnbbL3XAvmzToHEHVNflx1FUDJ+mTolkN15ZBgcI0nMC9zGcUXhy2nCwRDkZFdd68mD3hQjpBxTz0+3tQffMw7YiDua2AzZOekQNKFiXKPn+88lwtmQ0rUfx7XLHWP2gKPHm3J5Zn7dx6svezKXhy7MoYp1tivb149yA9XRp0oHYPXZwRNKhnhUDDGZfEwjqO1vxcKSXc7OHmEVFJt9gu7CU3RixmJ6h8sYVnoTmapld4TyiG7Fwys1dpgdmHbDAIQ2QMl+l+zVflbut7DkoR4uq6ZEss2noxXzSFl1E0j/EXnQBT1tXp3K0zpzyu0QRlYGqob32dA/TZ4uDXGJ8QND89dvnGJAryHUMavZFWN6ZrJ6OMxRnkp+bOehDuroczGZp9lv4oGVmrNlTrkpMVY6s1ghNmC2HZCkpyXsdJy0kd/ZPx+hjtDA9ilLHeiX3T5HtRXO+3Zb5VX3YNMMHDQF+KQ7dDWED6Jd4lH0rCIdZ6t1AwVxFXlQeoyuh4shBC5G6JAEGxRk2JsHsD2FQtkIhLJ0EXZ6KIeUUkZ5rZxFjw3J2Vb7xeT9PL6btPxQ7oobRrGEqzK0zeuz55N6gNrFy7iN/X2G5BlzcNLkk7KIXa7Mg9f94vE9HkUpK0Vbdj1pONLXHYYdcipHDdT9hl7Y6yC3UHpdHZTDI/vBCUHdxBC9sXVBRyp+Wgox9fryZNrE1VqQEHFf0wCcRUr8ahCqpUXp4uv2X/1fzbowDwqV5VG1QYMBIMEJm4sxgzrj9IGu7LccWMux3uqgpl7NnRCH2VpYQWHceC2+me2ZFLxBxEWsuSbhABlxUKJQ9NH236fKZKntOeId0Nm/7HPHTcZq/wlatnOojXO8ZaIFfVGH2PFE67M/WDvGSFTk8kQKCCz9hH+INQY4GAV0+CAnMsSwKXA4W4zFpk1cjhUj14MocDspGo/n2Al3QysI68ZJW2mLxau+uzAZJfFpJUwx3D7lwRRtyrUmLdnd0RACC8BIt8+k6TeKm/yTL7z/jWLF4haWu5iP2Tbf2zIewxVji64X9/MpWUGzEYqk/rls2R+hwqLBc8OwHXaKExgBh2ovqCPlisVdUTlg/zvnj93di8WpF4vbNqF0VdFBzfUYqia++BKet8BwRhcxU+o4T5QDc1iKQT4zEBN5ulB+yupdIM1mop3fKJ4x16eg8v3xrTLABvIjZvudQ4hwu0xrFYPejk+rn48zwEddcOq8wUEFbHvlGugjL9gJIs2oME/XqTu38ENmCq5Nln4JJBSXZs5/Mwnt7/ACwhu8rCG1+LgqO6Lc3knegcsgAGMr757E8WH+fVxGngiUZezRVFA0wph1/2QfP1rgzfsJAnMjq07TdiMiYqQQdaw1mBbJ8R+R+trsR4vZ0JY7DZhS2JFHzdV8tiJ++CY96q02yG8YRQRdrJli7Do7X9p7LWPGF/LczPjxEUGKs73X3V8eICvKe/jJpby3HjxV5m5K5zX9DF2FzaNmkPWYKVhlRkOxZhjMNlYUgs2R0R50zGoZJ07P/bJMWeg0/5S8WWdSWMq7yYxyB4Uj96U0rU8OtOjbqxO4m6kyL6yntW24Rou+v0QMicTt5pjQu1jYRjayRi91mlmBBFfHdsJfQ77WSwIEH1JdjL5Rvmx0tAtoTGewNyLqGvcnl9gHxxQXyBLR+TO1/Lukbg8VSvyfAGA3L6Y6mHV/p6GCahxcBH3SoVGb0g1GrRW6J5Cf0spfi6gIQCj6soO19jRy8P953WMKQdxfHjXVD7rtcVMcawaTrIe02TidyJ8tz0NzUWw1JK3QKFhzV9yUTzRTZFOMin0OpoO3QFr8d6LgcoQyxoknjEdYfQc83lxXjPGjqDXbZ/8ZvethdLW4GmGhXNnOhTGrkQoq9ADpBkGNTnBOuOBoCTexW+xYvuHt3iGLO1boGPZ77oLs/QZQiPZuaZQsUzTE7LTRUrmKb9prspohJM31WEmRgh+QP+tVAYwaHtjKeYneJlmvfk11srGDskU74CdmCleLmgGn9QnWlpRsjXt2cp1/U81EoCXS6YLt7D663SLnJKz5NzDxtn8kqTtXSxUf1CVOhH/koIE/91V0UTsh3KzR/uI33qLzd+Wn95WRQdUS2yKfEeGYu7AnqG7lBVbCTDCyI2SfvmmU5R6XBuBcwWLB/aLioRqkut3N3PSMXHJySO6rlt37W8cUcxmlSB0gePZ4xn9TGz2oxQO2utxQpW5wL6tduQ16gFwJDIUW+QeB653Uki9Z8R626XwebmYAejTVjdB/pS75tw6toGJLbSBQ2kxDmnvcvKNl4b3sO2+LuHgP+4nYjR2e1uVVvvGXcOUkGRRmnhB9TGNJnKyycqyZNwQIs3SDWX7Avmr96SfjrPdTPDdm3yeC0CBHPh4dq3+wdBz3vzHFIujy+kwedlfbOc7YBPBbI/+f8y6rhiKB+TT5fLj0r/MAOkdfbqafb7ia1tnXvqRIWkCzKAP5GXqnDCLP/QAVGmG+7OvSygwsK0q8ssUkseCYMibcAUXFltmbv1moYiK3YyNKkZtJPMdT+K3cS1xT8pPEfXiQkCbeWKm7R5S77YWfqx42RslgVu/0bHskFWdoyj8Uegw8rf5mfHE50wlBbsWmMuF1DRb4I/nZtD6V61QjoSYR91IDdfw6wsR+m47/XtZRyn4dPpu7Kc5QDb4Mu4BtY3zO/xkWTV2jsLWHS8quKKXa1x/GNQCNQOMfOBrv3w3uP9j2iygV4d09mrSqdtI7WwMi5N3sKlbW+BQlIuOXrzrh+bCKbH8oPd6BJRdQFAtX2TF2kborPBQrLLbDu2fpP1YSwFMla9vRG7/bDCP2IS4pcNv+s8iV/RylNzNasSsbxtTBTbK+NNnlnVomAfLzfSj37TaDLN0TvD3VHW2eIRFXTis0f1zSlS4+YSnTNgt8Qs3+fC4/hBCxmDTJ7yXIlfNVaIyhhjlvY52noSJrAW/QBRcEEfkT0TqIABPLum1v2jAuffVjqipZQ8nMYvuP4aSldsNOtDN189w6inufv0VLNjRMj8OnjNW0NadDG9F+e7T4eyBphgs//U0GIVt7wRC/n8oE1FWptOYVRoHCuHGCj0+uOkJ9r/gomciQPLQZSDgECU78X9VgxiN/QaC8tToimByNLuOZUwwyN7wmYLQG4tHAZm8AEDPHvwlAjXOCNZoFKe6e2azsi6OeGY+bGJTU1LaREFMYK2EHIa0p0GKRPZKco8789vlLVEYVGR/Y1xwNvFMORiODFAnzHxtgtx+JewLdQw+pXoAbAZBuzW/5ljnMuiQIIWwq9X2AUdKLLFWqxLp9E3pFM4Fv6DhdvpBC707IjA1hC9ypB8+K4qBFfUxJ9eJI248LYHZd9z9EWt3F/NCISMtZ+ILXbAXgxt3yyqVofOkUlt9YAwaahAOWBJu1dPinlGb2sWuuSXDp5vxUPQn01ZBZYMgTFjLb3P1pilbF6bTBrWjnHKNaQwTl30FLcnIJZXzNyQgDKuxquVxcf3H1MhkZQFrkn7220+05T8Fr0IdaDc5h5rtdDCdnEvmtF8OOoIyBPcF18rvhqsTTt9J3DvlXv8FZ8n0mq1E7abBUQdOZ5PnMwL7pP4AaiuIC+G1U5PO6pdRkhSTnpOhi5R0sNnz2wa/cL4BE2gIzLU4ctNSVN7c7dhwjGrtiFeuvnndT+ybWPQjsEzdgzGrMQKVXd1Tr7FwTyA0QgVpxyKPC4YT1Q1x2I46rRbFgoOVn/4ZV/1l+VIb/bRypaf624wSYAjru5XFihA3isT+QyLMAIrKV/8IzrsDuzluIGagZGkPMGhMSeNiHfwdNGyBjATV16/w73f4k7jb5Uo4cVMxvppLjuDMDeTw6dgoZGxYapsmdoq7pLw9OawI6oMZft1ECkb/j9k95Dos/xDYgCxbtckrNZMjONensFabYxBYss/jWnTFFybHq5spv2j3hnYGz0vntjlY8XmI9XusnFoECIeQooCrzLU/5X1PnsXUnE1MiQ9U6kl2X8gbDHAI5W4AVdnjxRMLWdCezembhoa6dXUv1Txv0+vGVNQkHDfzKhnGe36G4mDBt2MXjUi4Rf0we66Do7qSpQz1KySKinMbxij5cb+psOxUmE8u1JMIVwGg5gBOMjGDfdCighycIEMTvSfGdTfgecAaZecnQR2EEzxBVPsGivCXXq8JCnw842H9V/KiBJ4xBMZ4a9Ryspett1Sb7rHS6/Vjj3i5adtgl0R4n518Jsee5i0KCF5eOfWc+hd0qEYQYpLLK6OOcyTLRuhEsIL1V/6YR17tmlLH5GSQF9h2/0WB/uZ5NbX9OvARrysFUcp/DgRPtTs3fela8M5j3krsMfUBYnhpLYHX6wAUyVVz67sWJCaYKY2oLbKT0LL0opblyvJfJs05OdgZJLkC1U/ISxafHf5hcVj/rJEyG84kIaVRu8WJlo+J0pKWmuWi9OOdcwY87pnGM/9fG0PRqxXid3Hs0pNBq0kMo58FsGAyPp8YAg0Qs3XbMJQi4mglqt+7QW6RWmMoKjic9zqACSDemRmk6gCJwO3yzpeluG8un7Yn/xHmhS+gJhcbq+GXJkcBffek0TF1Uimv8HotxwBrxOnpnbVsbue8gecPuY9az+cr10+ivvzDGwrxas4Xu0T2ei1EVAbCcbK5WnpD+D4kSnEZZIrQ5xBi/3MdjKisgFLr3Q2H7Wyw0KZxj5lhSZAhcl2m7E/gLBDOTGMJrvY9YKjA33FFiyLq1wP9TBdHKW6s0JP/A4jf30wS/52G1SJWisXs5kNGX8m8SEre1xca4SBvJVbdmb6wPU6XrImsQ9EDmhlyByH2dZ8oY3b6uVk2gzvfj6zLDKnb5X6ZzbQiXFDqQA2g4OXXnZRfqLltUD84aMeMSLYz3z7iaG4z+eJ0ECI+LNLis5KJawjvutkvnHmGhTvgnIi4nSbplYhx6pzdgXw+qPDbNU3wtcaajxg/o8Jiod/voVXBfLIRwEalvWYwKRXRJ6ig2gW4RehxE4j1Me2LhzWBQBf58TSCUdFEWboUqBnZ3X/tlEy41NC3EaXewx0esPR8c/m2I1PUgFZjtySYxMKaOkYZFLXlZATb7gTc/LiLHJMuTnNGzLKK0Wbm7Jt+0LGfZW9SxR+TboBbnwqT0ihGO+VDuaggpiiprodFVO5UhVX5GDNpPYfmUogf1rqNIVmYQnzyjQoclIH7SbgBQB/tqUVkjjrukPGn8YmM7RfqFMhtYIuXReeLXAvK7TJtzBKrreRAabDlyesYu8saSk7bYSq4k/+qMArGSzxMviC3jwYxSrEjHR1vnYJX2VR/zq4n8kFR9n4OP3D6KOu6RjyooODrWT2A8T7+jZ/VEYCkTuqAdu9iyGu+b1/Ckl5W8+pelRSCp/nmiK3C7geYyFSI7RxwPXjNRJydSdM+22hsG8XwqwaobBgdc9o0zZEDUp2fnG9Ak4oiS4CgJZgcdcRqHJLU9fyFhOew7g2fg62TEx42IB5eC3ZAc5kIb30yPbj1J81BqvT1KjUTlaGzR6M9UXRqIYCbvedolHb8Ih+edRakZuiJldI4eYHUG9zs0xp43SsvIPx6EFY1CkHLaTEfQHIQxUnE0zK088dJcAuJDEYsuiQaJP7cO5kMNIm6mjoHdO7ZgWqvHHOSGtf3zZPbRVowTotzZLzkh9sj4FMTmqcm0tUfFZMd7KtG3D+Gux2lhUmG2g4nG8EBrbHd4m18T+MWZpnBxOFH8n2SD4M5VlnsabJdtvqOid48QjdX2cOxEhelQvBZ9Y/V4gPmPPlUAxc/PH2gEJEy5T+HEzIku9Rc5U2OSBjNVjyyZ/ILq0VuTSM0KhTnvonUhvGtgPEZdbhPXO3ieV+S13W+0g3mlp377lLXOSFv2CxvUUr3GTdqn8GT3Lwxefl4wYiSTqHSmU5w3ltMybWpyvBUXks/N0uJV8YX3kSn3unyAICvuSvWL57gOfw1llEX+i8V+AdIL+/6h8w63EtCqlTvvbYENLjI7Uusn4GckwE0J10A6UqJOVLnoHPt9zMmRuU6K21rTkowC6CSEI7vJ2DhTAJpVieO/qPVDPG161h913a+I0u3gzs0QmkckJDAkeR2zo4Q5zvUloKNAHl54JNP2z6V40/6S6FKtDJNVkTOgXMA7iPgq4e6+y4kpWlYO6zo6RsLIXe1Lm0cdCPUu4oUcvqFWhk06B4n0L7UsBhj1O31Vn2IQPO4lIawohLAK+7Nqt0VAUdd/bxc9I0FwS6KLNX69+bt1BmQ2h4nSzTqrHZp9AqsMw/JgU9tBLkxn/9O1LAGge1miToO5uhfGBRDoBu+Pw9AYwfIzDo/D3vGEWo2410dynFA52m3MRji1RC7lLm83PWL6CTwC9rCee4jrCM+64znwRAwKFQPIxu7d2vJTYQ0sD87h5jZPosL38x+1+JcqzsnxUuCScp2R3IBKz0Ui/8G0WVvSuIEiontqmdMj7BwQrJ+b7ru/Y0jIM3xJgQFuX3Y58UXihbL6KwMEoaIEyO/F3PSlv6Cz1Jz+AlbdbJbj/ELOnPhwdiH7FkmG7SmI1+PA4g2cIcEbmkz5WNyoDx1STbGlgjOykjisMCATU7Khi45UFdyOyEm4OLgGJfRbQBDF2rSNqf60P4jyK8+esKvAKNJldd6wwfwm1CY6MRZ6tQeoQijkyKLZbiMkOXg5QHx46hKTUelrPhl6xk7qOdvStdmncEEZnQCnAjLl5jUnlqar0/0Wq3pCT78h4mPNVSpYFS3c8078UTe6EiFwJDzySJAVpgnZqSPFs2DzY+cjxJ5cR17iaVvtS6c4VqrNWc8zLM7Jyqmnz8sONShhDCO3QjeNPfnxI++168aikzvpWQ7hd3ZYZtceBZ5Ov5qsU0zRKjQIpdjQd35Amrvm2gnj3c2dZuG6bO684J1b/PEz88Y6Was+5JIEMP7W5Dvef6Ru42ahA4jIeDoHatUOqIq7P/g+/bkQc1Kvt1ijjiSF5ES4qybbViem6qOeHmMSwna186AYdqvZrGhF4VdVwx+U4NiaGWUuGlYPhr1DlmjN4EsIv4lMXyuYIrU84I37ehQuwVkOdLcycHq62TevApB/SGPhN5f92ilRwMfu2BT4bJZklNzpg3c824XYNSqN3rriHCXHmNdW7b+r09IlQYOP0K0m4d/6xieJsXvV8Vi9UVshp/Xj+fOfiQUa2P+nuobGoAqfcX5HDXj9xeeeHALh9OVrlIgXvP/Qk2sg0EeQVI55FoyrRwYtFiIIZN5cRsfrQDE6/38UuooZixBHKYq6TFyXJB46huQMXfbQUH61JMJ1qXQWhX8/A1WvNkBSpet1R753XKLWdfVxXxmI4hSAW3n1DYTLRV5ZYZWzjLyXNmyC3WgMaOO7XULNVMnRCoQdxM9bbsXDPwKXTcv2idTPBMWBtDFwh1BhKUsq/MDOA44e6+RVRgSknFftAajj5xJOIMsk7vJutFV/8Rhtml3Gus3m6ZOXpvlptayIuuO+2nl6mtF/XBTmelF3V+x7HyNkL/K+CMM92SvRcwXuLML8CnxjEKJDZqqfKozOf4tsnZRxMUGz7ea1CZn9fl9H98p+0puYYAI4ZCqZU3W8dpLBK3nykNIUWDrOCQcxpDqNVa+nvGTRNFi6OqH2ndElP8cprQd+Q2xLKc6IuvT8ZASO38z727/aYrMjxj1BAT/1B5qnlhKsewD5Ft5izTNdQhzA+n5ekA3eBuGLU7erdTKVz3F7GufYYBrE3ETnGM7ddifgQWfoCMnlNgm6wH5yBTzqHxFEBZMN4h4P+cz3/VFb3Kpo5fIzjygjI1yXAaU9xj2YufI+/Gkt1mQHWvh9rq22u3/QxVz+NDVoOwg0+5pa7lxpey6aqaic99PYyyk0PK69L0vYawvOHKK72E/LIi0CdTFUweW4cILAcGFSnDkCfASsQR1agDaevuhcTpYkPy8Icnc929ePb3kO1Q6MVluqH6ZPCwB9X3xE+UHizNoiNRz0v+MYvp9c9FWhRKRw62xDC0JpqhdJH1IgNRCJiVlqrzlZ7lp9/6g/zKYFxwi9u+rzIGE2iWK2Dn5X59Fz65uG5MAk2GPVWosa+oqqCJYTltDs8FwH1gBw1yjUxjLHMLAB6COX+3V0VaEtbu6scPiqlzy+CTXvGJyDp8mtAsoKMAXjFkgYA7JNGt9FuIKkVDekmKmb+W4gAOItngzIKnwKAzTsQOlthnOgjF7TGm/fX4xnoQ51nDc/phc7yoNS+WQ1dLWrUB2OS6lhBd/QCPM5o93y6AzJoQmnwl0WXgnSoMq1UBvT593b5o0QNvz0A5NLRJLYAJgnTQX6NjYkO0ahD6kw6lc0vFMghMaBX3omeCveVwOeWYdVWQvHgkJfE+uuLniyaFgM1XwFF01BOibkyLzswKNEEoVOgBnEepqzJz9uAqAihww5h0zOg6kcXLh/Crej9Vg6oV8JpfSzg/v9Ara8AXR3/FTgjD/4xLDletDFkj1K1iPSD5J9+57lNfz1XxJY2YEzhVSzH+K/xVubHPOznHvsSpdNyijyYROkE2vRqj20OF0XzgxoBtN7jhcKDdQNn8yQEKL+vn2jJbgtBwEpZvGOH/8hDs67M0dVT1nX93ulEaa36q6WSswiI2n7If+QsR4ME9LS/9kwl1sFBnOkohHiNv7IPUuAzJzSbiohf372zMT9zmxS/WgztadbzwZAvGMY+FXfRm+/7qI5HGVBIa28IXZ4zpanlKxVPIJMKuymfNPpsJ4zGNgdv1IXUVWi6U5leHhHn4Jzyf11n7pOaU/1kuV/5DTyO36MfO+Ca5KM0umYfSO1tYHVCVnEVCLjvbpjjkqFZTcvbDrGPDZQcDh//lp2oskbIFHsFOrcO560JpsYUP3BJ5VKbEVXk3cs7SVUj/jMIdm05lSou0jeFEzDwiou9C3dt4v6zjVBnUjK8TreM43p4weIg98hlkDshzHRKsYd0lcPlelCMxzov2nDSN0bQbo2TzL7GxD51Euplk9MtNg3gnXAXugQAndkZAoiz+CDKQ495GEBAC7S7XhIrREMRov9LheA+QZiJfPCzR9/Z7mqFZi/6AW26T2QFXS3cQkrFHa8rQQAJ+fNluba6YA6KrY7V0m6UHvIwD5v4jNizwUEYA/SENLWK3vwqO+i+7kri+qLXD888gLnVB+m+U/EFmrUA2dGs62GTB2WzOpvZqZkBTgYctGdwPXDUDB+XdPcRlQJeVYy6/5ojBRviIDKMfCVWTdRgmoTfPLr+E/Iaps++wJNYCbi+mS9u34PJ7uwR/sOEgMpq3tOdyrJFj0FG8k+r6ilTgg+Er7Ts4dCeiEPo5AeAmJKBfQRKzs8gI9yF3qwQV7kl6EHP6KqEgaHhLLxWugjqJ1RXfmTyKo7EVKktsb/RUhEu6BPoCZqCiOATtGV0DEjg86aUkmgAEtCE9AAAA==" alt="Industrial Boiler Monitoring System logo">
    <div><h1>MONITOR AMBIENTAL</h1><p>CONTROL Y SUPERVISIÓN INDUSTRIAL</p></div>
  </div>
  <div class="connectionHead"><span class="dot" id="dot"></span><span id="wifi">ESP32 · Conectando...</span></div>
</header>

<div class="container">

  <section class="environment" id="environmentPanel">
    <div class="environmentTop"><strong>ESTADO AMBIENTAL</strong><span class="environmentState" id="environmentState">ESPERANDO DATOS</span></div>
    <div class="environmentBar"><div class="environmentFill" id="environmentFill"></div></div>
    <small id="environmentCaption">La barra se actualizará con la lectura del ESP32.</small>
  </section>

  <div class="connection">
    <div><span class="dot" id="dot"></span>
      <span id="wifi">Conectando...</span>
    </div>
    <div id="updated">Actualizando...</div>
  </div>

  <div class="grid">

    <div class="card">
      <h3>CO₂ estimado (MQ-135)</h3>
      <div class="value" id="co2">--</div>
      <span class="unit">ppm*</span>
      <div id="sensorStatus" class="status">Esperando sensor</div>
    </div>

    <div class="card">
      <h3>Temperatura</h3>
      <div class="value" id="temp">--</div>
      <span class="unit">°C</span>
      <div class="status" id="tempStatus">DHT11</div>
    </div>

    <div class="card">
      <h3>Humedad relativa</h3>
      <div class="value" id="hum">--</div>
      <span class="unit">%</span>
      <div class="status" id="humStatus">DHT11</div>
    </div>

    <div class="card">
      <h3>Ventilador</h3>
      <div class="value" id="fan">--</div>
      <span class="unit">Sistema de extracción</span>
      <div id="fanStatus" class="status off">Apagado</div>
    </div>

    <div class="card">
      <h3>Alarma sonora</h3>
      <div class="value" id="buzzer">--</div>
      <span class="unit">Buzzer</span>
      <div id="buzzerStatus" class="status off">Inactiva</div>
    </div>

    <div class="card">
      <h3>Resistencia Rs</h3>
      <div class="value" id="rs">--</div>
      <span class="unit">kΩ</span>
      <div class="status off">MQ-135</div>
    </div>

  </div>

  <div class="calibration">
    <h3>Calibración de referencia</h3>
    <p>Captura el ambiente actual como punto base experimental de 400 ppm.</p>
    <button id="calButton" onclick="startCalibration()">Calibrar base 400 ppm</button>
    <div id="calStatus">Base cargada: esperando estado...</div>
  </div>

  <section class="events">
    <div style="display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap"><h3>Historial de eventos críticos (≥ 1500 ppm)</h3><button onclick="exportEventsCSV()">Exportar CSV</button></div>
    <p>Registro guardado en este navegador. Se genera una entrada al entrar en estado crítico y otra al recuperarse.</p>
    <table><thead><tr><th>Evento</th><th>Fecha / hora</th><th>CO₂ (ppm)</th><th>Temp. (°C)</th><th>Humedad (%)</th><th>Ventilador</th><th>Alarma</th></tr></thead><tbody id="eventRows"><tr><td colspan="7">Sin eventos críticos registrados.</td></tr></tbody></table>
  </section>

  <div class="info">
    <b>Información:</b> Los valores de ppm del MQ-135 son estimaciones
    experimentales y no representan una medición certificada de CO₂.
    Este sistema es un prototipo académico y no sustituye equipos
    profesionales de seguridad industrial.
  </div>

</div>

<footer>
  ESP32 - Monitor ambiental industrial<br>
  Datos actualizados automáticamente cada segundo.
</footer>

<script>

function setStatus(id, text, active) {
  const el = document.getElementById(id);
  el.textContent = text;
  el.className = active ? "status" : "status off";
}

// Registro persistente local de eventos (solo en este navegador/dispositivo).
let criticalOpen = false;
let eventHistory = JSON.parse(localStorage.getItem('monitorEvents') || '[]');
const renderEvents = () => {
  const tbody=document.getElementById('eventRows');
  if(!eventHistory.length){tbody.innerHTML='<tr><td colspan="7">Sin eventos críticos registrados.</td></tr>';return;}
  tbody.innerHTML=eventHistory.slice().reverse().map(e=>`<tr><td>${e.type}</td><td>${e.time}</td><td>${e.co2}</td><td>${e.temp}</td><td>${e.hum}</td><td>${e.fan}</td><td>${e.buzzer}</td></tr>`).join('');
};
const logEvent = (type,d) => {
  const entry={type,time:new Date().toLocaleString(),co2:Number(d.co2).toFixed(0),temp:d.dhtValid?Number(d.temp).toFixed(1):'N/D',hum:d.dhtValid?Number(d.hum).toFixed(0):'N/D',fan:d.fan?'ENCENDIDO':'APAGADO',buzzer:d.buzzer?'ACTIVA':'INACTIVA'};
  eventHistory.push(entry); if(eventHistory.length>100)eventHistory.shift(); localStorage.setItem('monitorEvents',JSON.stringify(eventHistory)); renderEvents();
};
const exportEventsCSV = () => {
  const cols=['Evento','Fecha y hora','CO2 ppm','Temperatura C','Humedad %','Ventilador','Alarma'];
  const rows=eventHistory.map(e=>[e.type,e.time,e.co2,e.temp,e.hum,e.fan,e.buzzer]);
  const csv=[cols,...rows].map(r=>r.map(v=>'"'+String(v).replaceAll('"','""')+'"').join(',')).join('\r\n');
  const blob=new Blob([csv],{type:'text/csv;charset=utf-8'}); const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download='eventos_monitor_ambiental.csv';a.click();URL.revokeObjectURL(a.href);
};
renderEvents();

const startCalibration = async () => {
  const button = document.getElementById('calButton');
  const status = document.getElementById('calStatus');
  button.disabled = true;
  status.textContent = 'Calibración solicitada. Mantén el sensor en aire exterior ventilado; espera las 30 muestras.';
  try {
    const response = await fetch('/calibrate', { method: 'POST' });
    const result = await response.json();
    status.textContent = result.message;
  } catch (e) {
    status.textContent = 'No se pudo solicitar calibración. Verifica la conexión con el ESP32.';
    button.disabled = false;
  }
};

const updateData = async () => {

  try {

    const response = await fetch('/data');
    const d = await response.json();

    // Estado de ambiente: verde <1000, amarillo 1000-1499, rojo >=1500 ppm.
    if(d.co2Valid){
      const ppm=Number(d.co2); let color,state,caption,width;
      if(ppm>=1500){color='#ef4444';state='ALERTA CRÍTICA';caption='Concentración estimada en umbral de alarma';width=100;}
      else if(ppm>=1000){color='#f59e0b';state='PRECAUCIÓN';caption='Nivel elevado: supervisar las condiciones';width=Math.min(100,ppm/1500*100);}
      else{color='#22c55e';state='AMBIENTE NORMAL / REFERENCIA';caption='Nivel por debajo del umbral de precaución';width=Math.min(100,ppm/1500*100);}
      document.getElementById('environmentState').textContent=state;document.getElementById('environmentState').style.color=color;
      document.getElementById('environmentFill').style.background=color;document.getElementById('environmentFill').style.width=width+'%';document.getElementById('environmentCaption').textContent=caption+' · '+ppm.toFixed(0)+' ppm';
      if(ppm>=1500 && !criticalOpen){logEvent('INICIO CRÍTICO',d);criticalOpen=true;}
      else if(ppm<1200 && criticalOpen){logEvent('RECUPERACIÓN',d);criticalOpen=false;}
    }

    document.getElementById('wifi').textContent =
      'ESP32 conectado · Monitoreo activo';

    document.getElementById('dot').style.background = '#22c55e';

    document.getElementById('updated').textContent =
      'Actualizado: ' + new Date().toLocaleTimeString();

    document.getElementById('calStatus').textContent = d.calibrating ?
      'Calibración en curso: revisa Serial para el avance de muestras.' :
      (d.baseSaved ? 'Base de 400 ppm experimental guardada (Rs base: ' + Number(d.baseRs).toFixed(2) + ' kΩ).' : 'No hay base guardada. Pulsa calibrar cuando el sensor esté en aire exterior.');
    document.getElementById('calButton').disabled = d.calibrating;

    document.getElementById('co2').textContent =
      d.co2Valid ? Number(d.co2).toFixed(0) : '--';

    document.getElementById('temp').textContent =
      d.dhtValid ? Number(d.temp).toFixed(1) : '--';

    document.getElementById('hum').textContent =
      d.dhtValid ? Number(d.hum).toFixed(0) : '--';

    document.getElementById('rs').textContent =
      d.co2Valid ? Number(d.rs).toFixed(2) : '--';

    document.getElementById('fan').textContent =
      d.fan ? 'ON' : 'OFF';

    setStatus('fanStatus',
      d.fan ? 'Ventilador encendido' : 'Ventilador apagado',
      d.fan);

    document.getElementById('buzzer').textContent =
      d.buzzer ? 'ON' : 'OFF';

    setStatus('buzzerStatus',
      d.buzzer ? 'Alarma activa' : 'Alarma inactiva',
      d.buzzer);

    setStatus('sensorStatus',
      d.co2Valid ? 'Lectura disponible' : 'Lectura no válida',
      d.co2Valid);

    setStatus('tempStatus',
      d.dhtValid ? 'Sensor funcionando' : 'Error de lectura',
      d.dhtValid);

    setStatus('humStatus',
      d.dhtValid ? 'Sensor funcionando' : 'Error de lectura',
      d.dhtValid);

  } catch (error) {

    document.getElementById('wifi').textContent =
      'Sin comunicación con ESP32';

    document.getElementById('dot').style.background = '#ef4444';

    document.getElementById('updated').textContent =
      'Error de conexión';
  }
};

updateData();
setInterval(updateData, 1000);

</script>

</body>
</html>
)rawliteral";

// ==========================================
// 17. RESPUESTA WEB PRINCIPAL
// ==========================================

void handleRoot() {

  server.send_P(200, "text/html", webpage);
}

// ==========================================
// 18A. SOLICITUD DE CALIBRACION DESDE WEB
// ==========================================
void handleCalibrationRequest() {
  if (calibrationRunning || calibrationRequested) {
    addCorsHeaders();
    server.send(409, "application/json", "{\"message\":\"Calibracion ya en curso.\"}");
    return;
  }
  calibrationRequested = true;
  addCorsHeaders();
  server.send(200, "application/json", "{\"message\":\"Solicitud recibida. La calibracion comenzara.\"}");
}


// ==========================================
// 18. API DATOS DEL SENSOR
// ==========================================

void addCorsHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  server.sendHeader("Access-Control-Max-Age", "600");
}

void handleOptions() {
  addCorsHeaders();
  server.send(204);
}

void handleData() {

  String json = "{";

  json += "\"co2\":" + String(co2PPM, 2) + ",";
  json += "\"rs\":" + String(rsKohm, 3) + ",";
  json += "\"temp\":" + String(temperature, 2) + ",";
  json += "\"hum\":" + String(humidity, 2) + ",";

  json += "\"co2Valid\":";
  json += (co2Valid ? "true" : "false");
  json += ",";

  json += "\"dhtValid\":";
  json += (dhtValid ? "true" : "false");
  json += ",";

  json += "\"fan\":";
  json += (fanActive ? "true" : "false");
  json += ",";

  json += "\"buzzer\":";
  json += (alarmActive ? "true" : "false");
  json += ",\"calibrating\":" + String(calibrationRunning || calibrationRequested ? "true" : "false");
  json += ",\"baseSaved\":" + String(baselineRsKohm > 0 ? "true" : "false");
  json += ",\"baseRs\":" + String(baselineRsKohm, 3);

  json += "}";

  addCorsHeaders();
  server.send(200, "application/json", json);
}

// ==========================================
// 19. CONEXION WIFI
// ==========================================

void connectWiFi() {

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Conectando a WiFi");

  unsigned long wifiStart = millis();

  while (WiFi.status() != WL_CONNECTED &&
         millis() - wifiStart < 15000) {

    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println("\nWiFi conectado correctamente");

    Serial.print("IP del ESP32: ");
    Serial.println(WiFi.localIP());

    Serial.print("Abre en tu navegador: http://");
    Serial.println(WiFi.localIP());

  } else {

    Serial.println("\nNo se pudo conectar al WiFi");
    Serial.println("El sistema continuara funcionando localmente.");
  }
}

// ==========================================
// 20. CONFIGURACION INICIAL
// ==========================================

void setup() {

  Serial.begin(115200);
  Serial.println("Escribe C para capturar Rs base en aire exterior y tomarlo como 400 ppm experimentales.");

  pinMode(MQ_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(RELAY1_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(RELAY1_PIN, RELAY_OFF);

  analogReadResolution(12);
  analogSetPinAttenuation(MQ_PIN, ADC_11db);

  dht.begin();

  mqPreferences.begin("mq135", false);
  baselineRsKohm = mqPreferences.getFloat("rsbase", -1.0);
  if (baselineRsKohm > 0) {
    Serial.print("Rs base cargado desde memoria: "); Serial.println(baselineRsKohm, 3);
  } else {
    Serial.println("SIN BASE: calibra en aire exterior escribiendo C en Serial.");
  }

  Wire.begin(21, 22);

  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("MONITOR AMBIENT");

  lcd.setCursor(0, 1);
  lcd.print("Iniciando...");

  startTime = millis();

  // Conectar WiFi
  connectWiFi();

  // Configurar servidor
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/data", HTTP_OPTIONS, handleOptions);
  server.on("/calibrate", HTTP_POST, handleCalibrationRequest);
  server.on("/calibrate", HTTP_OPTIONS, handleOptions);
  server.begin();

  Serial.println("Servidor web iniciado");
}

// ==========================================
// 21. BUCLE PRINCIPAL
// ==========================================

void loop() {

  unsigned long now = millis();

  // Mantener servidor web activo
  server.handleClient();
  handleSerialCalibration();
  if (calibrationRequested && !calibrationRunning) {
    calibrationRequested = false;
    calibrateMQ135Outdoor();
  }

  // Tiempo de espera del programa
  if (now - startTime >= WARMUP_TIME) {
    warmedUp = true;
  }

  // Leer MQ-135
  if (now - lastMQRead >= MQ_INTERVAL) {
    lastMQRead = now;
    readMQ135();
  }

  // Leer DHT11
  if (now - lastDHTRead >= DHT_INTERVAL) {
    lastDHTRead = now;
    readDHT11();
  }

  // Control actuadores
  controlFan();
  controlBuzzer();

  // Actualizar LCD y serial
  if (now - lastLCDUpdate >= LCD_INTERVAL) {

    lastLCDUpdate = now;

    updateLCD();
    printMeasurements();
  }
}





