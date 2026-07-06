/*PROJETO 3 TI: GIRASSOL FOTOVOLTAICO
André Felipe Medeiros Magalhães | 890100
Francisco Guerra Fraga Moreira dos Santos
Gustavo Ibrahim Sena Marianelli | 917869
Gustavo Ramos Starling | 918051
Pedro Brito Cavalcanti de Albuquerque | 925797
*/

#include <Servo.h>
#include <Adafruit_NeoPixel.h>

//definição dos pinos da montagem
const int pinNeopixel = 2;
const int pinL = A0;
const int pinR = A1;
const int pinCalPot = A2;
const int pinSwitch = 8;
const int pinServo = 9;
const int pinLed = 3;
//HC-05 usa os pinos 0 (RX) e 1 (TX) da serial de hardware, sem pino dedicado no código

//parâmetros constantes
const int window = 5; // janela utilizada na média móvel
const int tolerance = 10; // "passos" de rotação do servo, evita wobbling
const int switchDebounce = 50; // tempo minimo entre leituras do switch, em ms
const float alpha = 15.0;   // angulo de abertura dos sensores em graus
const float cotAlpha = 1.0 / tan(radians(alpha)); // cot(15°) ≈ 3.73
const unsigned long scoreInterval = 1000; // intervalo de acumulo de pontuacao, em ms
const unsigned long reportInterval = 1000; // intervalo de envio de status via bluetooth, em ms

//variáveis de estado
Adafruit_NeoPixel pixels = Adafruit_NeoPixel(10, pinNeopixel, NEO_GRB + NEO_KHZ800);
Servo servo9;

bool systemOn = true;
bool lastSwitchState = HIGH;
unsigned long lastSwitchCheckTime = 0;
unsigned long lastScoreTime = 0;
unsigned long lastReportTime = 0;
float currentAngle = 90.0;
float lightAngle = 90.0;
float sensorL = 0;
float sensorR = 0;
float normalizedDifference = 0;
int arrL[window] = {0};
int arrR[window] = {0};
int arrIndex = 0;
bool arrFull = false;
float sunScore = 0.0; // pontuacao acumulada: energia solar total captada desde o boot

//Funções auxiliares
float readCal() {
  return map(analogRead(pinCalPot), 0, 1023, 0, 1000)/1000.0 * 1.5 + 0.5;
}

float sensorMovingAverage(int pin, int* arr) {
  arr[arrIndex] = analogRead(pin);
  int count = (arrFull)? window : arrIndex + 1;
  long sum = 0;
  for (int i = 0; i < count; i++) sum += arr[i];
  return (float)sum / count;
}

void luminosityStrip(int luminosity) {
  luminosity = constrain(luminosity, 0, 215);
  int luminosityScaled = map(luminosity, 0, 215, -1, 10);
  for (int i = -1; i < 10; i++)
    pixels.setPixelColor(i, pixels.Color((luminosityScaled >= i) ? 255 : 0, 0, 0));
  pixels.show();
}

// aplica o estado ligado/desligado ao sistema, chamado tanto pelo switch quanto por comando bluetooth
void setSystemState(bool newState) {
  if (newState == systemOn) return; // ja esta no estado desejado, nada a fazer
  systemOn = newState;
  if (!systemOn) {
    servo9.write(90);
    currentAngle = 90.0;
    digitalWrite(pinLed, HIGH); // apaga o LED (logica invertida: HIGH = apagado)
    luminosityStrip(0);
    Serial.println("STATUS:DESLIGADO");
  } else {
    arrIndex = 0;
    arrFull = false;
    Serial.println("STATUS:LIGADO");
  }
}

// le a posicao do switch fisico e sincroniza o estado do sistema com ela
void readSwitch() {
  unsigned long now = millis();
  if (now - lastSwitchCheckTime < switchDebounce) return;
  lastSwitchCheckTime = now;

  bool currentSwitchState = digitalRead(pinSwitch);
  if (currentSwitchState != lastSwitchState) {
    lastSwitchState = currentSwitchState;
    setSystemState(currentSwitchState == HIGH);
  }
}

//Define a rotina de testes
void test() {
    Serial.println("ROTINA DE TESTES");
    Serial.print(" Fotodiodo L (A0): "); Serial.println(analogRead(pinL));
    Serial.print(" Fotodiodo R (A1): "); Serial.println(analogRead(pinR));
    Serial.print(" Potenciômetro (A2): "); Serial.println(analogRead(pinCalPot));
    Serial.print(" Interruptor (D8): "); Serial.println(systemOn ? "LIGADO" : "DESLIGADO");
    Serial.println(" Servo: varrendo 0 -> 180 -> 90");
    servo9.write(0);   delay(600);
    currentAngle = 90.0;
    Serial.println("LED: piscando");
    for (int i = 0; i < 10; i++) pixels.setPixelColor(i, pixels.Color(0, 0, 0));
    //pixels.show();
    for (int i = 0; i <= 10; i++){
        pixels.setPixelColor(i, pixels.Color(255, 0, 0));
        pixels.show();
        servo9.write(18*i);
        digitalWrite(pinLed, HIGH); delay(200);
        digitalWrite(pinLed, LOW);  delay(200);
    }
    
    Serial.println("FIM DOS TESTES\n");
    delay(2000);
}

// le comandos vindos do modulo bluetooth (HC-05) via serial de hardware
void readBluetoothCommand() {
  char cmd;
  if (!Serial.available()) return;
  cmd = Serial.read();
  switch (cmd) {
    case 'L': // liga
      setSystemState(true);
      break;
    case 'D': // desliga
      setSystemState(false);
      break;
    case 'S': // solicita pontuacao sob demanda
      Serial.print("SCORE:");
      Serial.println(sunScore, 1);
      break;
    case 'T':
        test();
        break;
    default:
      break;
  }
}

// acumula a pontuacao de luz solar recebida, uma vez por scoreInterval
void updateSunScore(float luminosity) {
  unsigned long now = millis();
  if (now - lastScoreTime < scoreInterval) return;
  lastScoreTime = now;
  sunScore += (luminosity-10)/100;
}

// envia o status atual via bluetooth periodicamente
void reportStatus(float luminosity) {
  unsigned long now = millis();
  if (now - lastReportTime < reportInterval) return;
  lastReportTime = now;
  Serial.print("L:");
  Serial.print(sensorL, 1);
  Serial.print(",  R:");
  Serial.print(sensorR, 1);
  Serial.print(",  LUM:");
  Serial.print(luminosity, 1);
  Serial.print(",  ANGLE:");
  Serial.print(currentAngle, 1);
  Serial.print(",  SCORE:");
  Serial.println(sunScore, 1);
}

// Inicialização
void setup() {
  pinMode(pinL,      INPUT);
  pinMode(pinR,      INPUT);
  pinMode(pinSwitch, INPUT);
  pinMode(pinLed,  OUTPUT);
  pixels.begin();
  servo9.attach(pinServo, 500, 2500);
  Serial.begin(9600); 
  lastSwitchState = digitalRead(pinSwitch);
  systemOn = (lastSwitchState == HIGH);
}

//loop principal do programa
void loop() {
  float luminosity;
  readSwitch();
  readBluetoothCommand();
  if (!systemOn) {
    delay(50);
    return;
  }
  digitalWrite(pinLed, LOW); // Acende o LED
  sensorL = sensorMovingAverage(pinL, arrL)*readCal();
  sensorR = sensorMovingAverage(pinR, arrR);
  arrIndex = (arrIndex + 1) % window;
  if (arrIndex == 0) arrFull = true;
  if (sensorL + sensorR > 20.0) {
    normalizedDifference = (sensorL - sensorR) / (sensorL + sensorR);
    lightAngle = degrees(atan(normalizedDifference * cotAlpha));
    lightAngle += 90.0;
    if (abs(currentAngle - lightAngle) > tolerance){
      currentAngle = lightAngle;
      currentAngle = constrain(currentAngle, 0.0, 180.0);
      servo9.write((int)round(currentAngle));
    }
  }

  luminosity = (sensorL + sensorR) / 2;
  luminosityStrip(luminosity);
  updateSunScore(luminosity);
  reportStatus(luminosity);
  delay(100);
}