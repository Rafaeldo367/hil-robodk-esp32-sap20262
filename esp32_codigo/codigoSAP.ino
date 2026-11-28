#include <WiFi.h>
#include <PubSubClient.h>

const char* ssid = "SpaceX";
const char* password = "Radis17**";
const char* mqtt_server = "broker.hivemq.com"; // IP del PC con Mosquitto y RoboDK

const int PIN_BTN = 4;   // Pulsador a GND (INPUT_PULLUP)
const int PIN_OUT = 2;   // LED indicador

WiFiClient espClient;
PubSubClient client(espClient);

bool cicloEnCurso = false;
unsigned long ultimoRebote = 0;

void callback(char* topic, byte* payload, unsigned int length) {
  String t = String(topic);
  if (t == "hil/sap20262/evt/caja_fin") {
    digitalWrite(PIN_OUT, HIGH); // Paso 3: Activa salida física
    client.publish("hil/sap20262/ack/salida", "{\"evento\":\"ACK_OUT\"}");
  } 
  else if (t == "hil/sap20262/cmd/reset") {
    digitalWrite(PIN_OUT, LOW);  // Paso 4: Desactiva salida física
    cicloEnCurso = false;
  }
}

void reconnect() {
  while (!client.connected()) {
    if (client.connect("ESP32_HIL_Controller")) {
      client.subscribe("hil/sap20262/evt/caja_fin");
      client.subscribe("hil/sap20262/cmd/reset");
    } else {
      delay(500);
    }
  }
}

void setup() {
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_OUT, OUTPUT);
  digitalWrite(PIN_OUT, LOW);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) delay(200);

  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);
}

void loop() {
  if (!client.connected()) reconnect();
  client.loop();

  if (digitalRead(PIN_BTN) == LOW && !cicloEnCurso && (millis() - ultimoRebote > 250)) {
    ultimoRebote = millis();
    cicloEnCurso = true;
    client.publish("hil/sap20262/cmd/iniciar", "{\"evento\":\"START\"}"); // Paso 1
  }
}