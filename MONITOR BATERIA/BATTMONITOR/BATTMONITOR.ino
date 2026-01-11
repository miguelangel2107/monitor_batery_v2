#include <HardwareSerial.h>

// --- DEFINICIÓN DE PINES ---
#define A9G_RX_PIN 26 
#define A9G_TX_PIN 27 
#define PIN_VOLT_SENSOR 34

// Relés
#define RELAY_LUCES 32      
#define RELAY_ACC   33      
#define RELAY_MAIN  25      

// Indicador Visual RGB
#define RGB_RED     13
#define RGB_GREEN   12
#define RGB_BLUE    14

// --- CONFIGURACIÓN DE RED ---
const char* APN = "internet.tigo.bo";
const char* MQTT_BROKER = "broker.hivemq.com";
const int   MQTT_PORT = 1883;
const char* MQTT_CLIENT_ID = "ESP32_Mitsu_Final_V6_Recover"; // ID Actualizado

// Tópicos
const char* MQTT_TOPIC_SUB = "vehiculo/monitor/control";
const char* MQTT_TOPIC_PUB_DATA = "vehiculo/monitor/data"; 

// --- TIEMPOS ---
const unsigned long INTERVALO_REPORTE_MS = 5000; 
const unsigned long INTERVALO_CHECK_CONN = 15000; 
const unsigned long INTERVALO_LECTURA    = 1000;   
const unsigned long TIEMPO_CORTE_AUTO    = 5000; 

// --- VARIABLES GLOBALES ---
HardwareSerial SerialA9G(2);

// Calibración Voltaje
const float R1 = 46220.0; 
const float R2 = 9900.0;  
const float REF_VOLTAGE = 3.3; 
const float DIVIDER_RATIO = (R1 + R2) / R2; 
const float ADC_SLOPE_ADJUST = 1.001; 
const float ADC_OFFSET_ADJUST = 0.824; 

float currentVoltage = 0.0;
unsigned long lastVoltageRead = 0;
unsigned long lastReportTime = 0;
unsigned long lastConnCheck = 0;
unsigned long lastGpsRequest = 0;

// Lógica protección
unsigned long lowVoltageTimer = 0; 
bool lowVoltageDetected = false;
bool forcedMode = false; 

// Estado
bool r_luces = false;
bool r_acc = false;
bool r_main = false;
bool gps_module_on = false; 
bool mqtt_connected = false;
int errorCount = 0; // NUEVO: Contador de errores para auto-reset

// Variables GPS
String lastGpsPayload = "";

// Prototipos
void setRGB(bool r, bool g, bool b);
void sendAT(String cmd);
void attemptConnection();
void manageConnectivity();
void handleA9G();
void parseCleanLine(String line);
void processMQTTCommand(String cmd);
void sendTelemetry(); 
void readBatteryVoltage();
void handleProtectionLogic();
String getBatteryStatusMsg(float volts);

void setup() {
  Serial.begin(115200);
  Serial.println(">>> INICIANDO SISTEMA V6.0 (AUTO-RECOVERY) <<<");

  pinMode(RELAY_LUCES, OUTPUT);
  pinMode(RELAY_ACC,   OUTPUT);
  pinMode(RELAY_MAIN,  OUTPUT);
  pinMode(RGB_RED,     OUTPUT);
  pinMode(RGB_GREEN, OUTPUT);
  pinMode(RGB_BLUE,  OUTPUT);
  pinMode(PIN_VOLT_SENSOR, INPUT);

  analogSetAttenuation(ADC_11db);

  digitalWrite(RELAY_LUCES, LOW); 
  digitalWrite(RELAY_ACC,   LOW);
  digitalWrite(RELAY_MAIN,  LOW);

  setRGB(1, 0, 0); delay(300); 
  setRGB(0, 1, 0); delay(300); 
  setRGB(0, 0, 1); delay(300); 
  setRGB(0, 0, 0);

  SerialA9G.setRxBufferSize(2048);
  SerialA9G.begin(115200, SERIAL_8N1, A9G_RX_PIN, A9G_TX_PIN);
  delay(1000);
  
  // Reseteo limpio
  Serial.println("--- RESET A9G ---");
  sendAT("AT+RST=1"); 
  delay(8000);        
  
  sendAT("ATE0");     
  delay(500);
  
  // Asegurar GPS apagado al inicio
  Serial.println("--- GPS OFF INIT ---");
  for(int i=0; i<3; i++) {
    sendAT("AT+GPS=0"); 
    delay(200);
  }
  
  attemptConnection();
}

void loop() {
  // 1. Lectura Serial CONSTANTE
  handleA9G();

  unsigned long currentMillis = millis();

  // 2. Voltaje
  if (currentMillis - lastVoltageRead > INTERVALO_LECTURA) {
    lastVoltageRead = currentMillis;
    readBatteryVoltage();
    handleProtectionLogic();
  }

  // 3. Conexión
  if (currentMillis - lastConnCheck >= INTERVALO_CHECK_CONN) {
    lastConnCheck = currentMillis;
    manageConnectivity();
  }

  // 4. GPS Polling (Cada 3s)
  if (gps_module_on && (currentMillis - lastGpsRequest >= 3000)) {
      lastGpsRequest = currentMillis;
      sendAT("AT+LOCATION=2");
  }

  // 5. Telemetría
  if (mqtt_connected && (currentMillis - lastReportTime >= INTERVALO_REPORTE_MS)) {
    lastReportTime = currentMillis;
    sendTelemetry();
  }
}

void manageConnectivity() {
  Serial.println("CHECK MQTT...");
  SerialA9G.println("AT+MQTTCONN?");
}

void attemptConnection() {
  Serial.println("--- RECONECTANDO ---");
  setRGB(1, 0, 1); 
  mqtt_connected = false;
  errorCount = 0; // Reiniciar contador de errores

  // Re-asegurar configuración por si hubo reset físico
  sendAT("ATE0"); delay(200); 

  sendAT("AT+MQTTDISCONN"); delay(500);
  sendAT("AT+CGATT=1"); delay(2000);
  sendAT("AT+CGDCONT=1,\"IP\",\"" + String(APN) + "\""); delay(1000);
  sendAT("AT+CGACT=1,1"); delay(2000);

  String mqttConn = "AT+MQTTCONN=\"" + String(MQTT_BROKER) + "\"," + String(MQTT_PORT) + ",\"" + String(MQTT_CLIENT_ID) + "\",120,0";
  SerialA9G.println(mqttConn);
  delay(4000); 

  String mqttSub = "AT+MQTTSUB=\"" + String(MQTT_TOPIC_SUB) + "\",1,0";
  SerialA9G.println(mqttSub);
  delay(1000);
  
  // Restaurar estado del GPS si estaba encendido antes del corte
  if (gps_module_on) {
    Serial.println(">>> RESTAURANDO ESTADO GPS: ON <<<");
    sendAT("AT+GPS=1");
  }
  
  mqtt_connected = true; 
  setRGB(0, 0, 0); 
}

void sendTelemetry() {
  String json = "{";
  json += "\"v\":" + String(currentVoltage, 2) + ",";
  json += "\"msg\":\"" + getBatteryStatusMsg(currentVoltage) + "\",";
  
  json += "\"st\":{";
  json += "\"l\":" + String(r_luces) + ",";
  json += "\"a\":" + String(r_acc) + ",";
  json += "\"m\":" + String(r_main) + ",";
  json += "\"g\":" + String(gps_module_on);
  json += "},";

  json += "\"gps\":";
  // Verificamos si la variable tiene datos reales
  if (gps_module_on && lastGpsPayload.length() > 3 && lastGpsPayload.indexOf(',') > 0) {
     json += "\"" + lastGpsPayload + "\"";
  } else {
     json += "null";
  }
  json += "}";
  
  String jsonEscaped = json;
  jsonEscaped.replace("\"", "\\\""); 

  String cmd = "AT+MQTTPUB=\"" + String(MQTT_TOPIC_PUB_DATA) + "\",\"" + jsonEscaped + "\",0,0,0";
  SerialA9G.println(cmd);
}

void handleA9G() {
  static char rxBuffer[512]; 
  static int rxIndex = 0;

  while (SerialA9G.available()) {
    char c = SerialA9G.read();
    Serial.write(c); 

    if (c == '\n') {
      rxBuffer[rxIndex] = 0; 
      if (rxIndex > 0) {
        String line = String(rxBuffer);
        line.trim();
        parseCleanLine(line);
      }
      rxIndex = 0; 
    } 
    else if (c != '\r' && rxIndex < 511) { 
      rxBuffer[rxIndex++] = c;
    }
  }
}

void parseCleanLine(String line) {
  if (line.length() < 2) return;

  // --- 1. DETECCION DE REINICIO DE HARDWARE (CRITICO) ---
  // Si el módulo manda esto, es que se ha reiniciado por completo
  if (line.indexOf("System Ready") != -1 || line.indexOf("Call Ready") != -1 || line.indexOf("SMS Ready") != -1) {
    Serial.println(">>> ALERTA: MODULO REINICIADO DETECTADO -> RECUPERANDO <<<");
    mqtt_connected = false;
    attemptConnection();
    return;
  }
  
  // --- 2. DETECCION DE ESTADO MQTT ---
  // Usamos indexOf por si hay basura al inicio de la linea
  if (line.indexOf("+MQTTCONN:0") != -1) { 
    Serial.println(">>> MQTT REPORTO DESCONEXION -> RECUPERANDO <<<");
    mqtt_connected = false; 
    attemptConnection(); 
    return; 
  }
  else if (line.indexOf("+MQTTCONN:1") != -1) { 
    mqtt_connected = true;
    errorCount = 0; // Conexión saludable
  }
  
  // --- 3. WATCHDOG DE ERRORES ---
  // Si recibimos muchos errores seguidos, forzamos reinicio de red
  if (line.indexOf("ERROR") != -1) {
      errorCount++;
      Serial.print(">>> WARN: ERROR DETECTADO #"); Serial.println(errorCount);
      if (errorCount >= 3) {
          Serial.println(">>> FALLO CRITICO: 3 ERRORES SEGUIDOS -> FORZANDO RECONEXION <<<");
          errorCount = 0;
          mqtt_connected = false;
          attemptConnection();
          return;
      }
  } else if (line.indexOf("OK") != -1 || line.indexOf("+MQTTPUBLISH") != -1) {
      // Si pasa algo bueno, reseteamos el contador de fallos
      errorCount = 0;
  }

  // --- 4. PARSEO DE COMANDOS RX ---
  if (line.indexOf("+MQTTPUBLISH") != -1) {
      int lastComma = line.lastIndexOf(',');
      if (lastComma != -1) {
          processMQTTCommand(line.substring(lastComma + 1));
          sendTelemetry(); 
      }
      return; 
  }

  // --- 5. PARSEO DE GPS ---
  bool possibleGPS = false;
  String tempPayload = "";

  int idx = line.indexOf("+LOCATION:");
  if (idx != -1) {
      tempPayload = line.substring(idx + 10);
      possibleGPS = true;
  }
  else if (gps_module_on && line.indexOf(',') > 0 && line.length() > 5) {
      if (line.indexOf("AT+") == -1 && line.indexOf("OK") == -1 && line.indexOf("ERROR") == -1) {
         char c = line.charAt(0);
         if (isdigit(c) || c == '-') {
             tempPayload = line;
             possibleGPS = true;
         }
      }
  }

  if (possibleGPS) {
      tempPayload.trim();
      if (tempPayload.indexOf("NOT FIX") != -1 || tempPayload.indexOf("ERROR") != -1) {
          Serial.println(">>> A9G: GPS BUSCANDO SATELITES (NO FIX)");
      } 
      else {
          lastGpsPayload = tempPayload;
          Serial.println(">>> A9G: GPS GUARDADO: " + lastGpsPayload);
      }
  }
}

void processMQTTCommand(String cmd) {
  cmd.toUpperCase(); 
  cmd.trim();
  Serial.println("CMD PROCESADO: " + cmd);

  if (cmd == "RESET") ESP.restart();

  if (cmd.indexOf("FORZAR_ON") != -1) {
    forcedMode = true;
    digitalWrite(RELAY_LUCES, HIGH); r_luces = true;
    digitalWrite(RELAY_ACC,   HIGH); r_acc = true;
    digitalWrite(RELAY_MAIN,  HIGH); r_main = true;
  }
  else if (cmd.indexOf("MODO_AUTO") != -1) forcedMode = false;

  else if (cmd.indexOf("LUCES_ON") != -1)  { digitalWrite(RELAY_LUCES, HIGH); r_luces = true; }
  else if (cmd.indexOf("LUCES_OFF") != -1) { digitalWrite(RELAY_LUCES, LOW); r_luces = false; }
  else if (cmd.indexOf("ACC_ON") != -1)    { digitalWrite(RELAY_ACC, HIGH); r_acc = true; }
  else if (cmd.indexOf("ACC_OFF") != -1)   { digitalWrite(RELAY_ACC, LOW); r_acc = false; }
  else if (cmd.indexOf("MAIN_ON") != -1)   { digitalWrite(RELAY_MAIN, HIGH); r_main = true; }
  else if (cmd.indexOf("MAIN_OFF") != -1)  { digitalWrite(RELAY_MAIN, LOW); r_main = false; }
  
  else if (cmd.indexOf("STATUS_GPS_ON") != -1) {
    gps_module_on = true;
    sendAT("AT+GPS=1"); 
  }
  else if (cmd.indexOf("STATUS_GPS_OFF") != -1) {
    gps_module_on = false;
    sendAT("AT+GPS=0"); 
    lastGpsPayload = ""; 
  }
}

void readBatteryVoltage() {
  long sum = 0;
  for(int i=0; i<16; i++) { 
    sum += analogRead(PIN_VOLT_SENSOR); delayMicroseconds(50); 
  }
  float val = ((sum/16.0)/4095.0) * REF_VOLTAGE * DIVIDER_RATIO;
  currentVoltage = (val * ADC_SLOPE_ADJUST) + ADC_OFFSET_ADJUST;
  if (currentVoltage < 1.0) currentVoltage = 0.0;
  
  if (forcedMode) setRGB(1, 1, 1); 
  else if (currentVoltage > 13.2) setRGB(0, 0, 1);        
  else if (currentVoltage > 11.5) setRGB(0, 1, 0); 
  else setRGB(1, 0, 0);                                    
}

void handleProtectionLogic() {
  if (forcedMode) { lowVoltageDetected = false; return; }
  if (currentVoltage < 11.0 && currentVoltage > 2.0) {
    if (!lowVoltageDetected) { lowVoltageDetected = true; lowVoltageTimer = millis(); }
    if (millis() - lowVoltageTimer >= TIEMPO_CORTE_AUTO) {
       if (r_luces || r_acc || r_main) {
           digitalWrite(RELAY_LUCES, LOW); r_luces = false;
           digitalWrite(RELAY_ACC,   LOW); r_acc = false;
           digitalWrite(RELAY_MAIN,  LOW); r_main = false;
           sendTelemetry();
       }
    }
  } else if (currentVoltage > 11.8) lowVoltageDetected = false;
}

String getBatteryStatusMsg(float volts) {
  if (forcedMode) return "MODO MANUAL";
  if (lowVoltageDetected) return "CORTE POR BAJA VOLT";
  if (volts > 13.2) return "MOTOR ENCENDIDO";
  if (volts > 12.0) return "BATERIA OK";
  return "BATERIA BAJA";
}

void sendAT(String cmd) { SerialA9G.println(cmd); }
void setRGB(bool r, bool g, bool b) { digitalWrite(RGB_RED, r); digitalWrite(RGB_GREEN, g); digitalWrite(RGB_BLUE, b); }