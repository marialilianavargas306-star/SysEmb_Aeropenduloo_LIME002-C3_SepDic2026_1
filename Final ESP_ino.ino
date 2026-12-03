#include <Arduino.h>
#include "DisplayGC9A01A.h"


// 1. CONFIGURACIÓN DE PINES ------------------------------------------------------------------------------------------------------



#define TFT_CS   5
#define TFT_DC   2
#define TFT_RST  4

const int pinCLK = 16;
const int pinDT  = 17;
const int pinSW  = 19; // Pull-Up externa 10k a 3.3V

const int pinPerilla   = 35; // Potenciómetro Setpoint
const int pinSensorEje = 34; // Potenciómetro WTH118
const int pinESC       = 25; // Salida PWM al ESC

// Pines LED RGB
const int pinRojo  = 26;
const int pinVerde = 27;
const int pinAzul  = 14;


// 2. CONFIGURACIÓN LEDC PWM PARA ESC (SERVO) ---------------------------------------------------------------------------------------

const int canalLEDC = 0;
const int freqLEDC  = 50;    // 50 Hz -> Período de 20,000 us
const int resLEDC   = 14;    // 14 bits -> 16384 pasos





// 3. TABLA DE CALIBRACIÓN DEL SENSOR WTH118 ----------------------------------------------------------------------------------------



const int NUM_PUNTOS = 10;
float x_puntos[NUM_PUNTOS] = {74.05, 69.49, 65.50, 61.79, 58.09, 54.31, 50.62, 46.64,  42.68, 38.80};
float y_grados[NUM_PUNTOS] = { 0.0, 10.0,   20.0,  30.0,  40.0,  50.0,  60.0, 70.0,  80.0,  90.0};


// 4. PANTALLA Y VARIABLES DE CONTROL ------------------------------------------------------------------------------------------------



DisplayGC9A01A miPantalla(TFT_CS, TFT_DC, TFT_RST);

float Kp = 2.0;
float Ki = 0.5;
float Kd = 0.00;

float setpoint = 0.0;
float setpointFiltrado = 0.0;
float anguloReal = 0.0;
float anguloFiltradoAnterior = 0.0; // Variable para el filtro Paso Bajas

// Variables PID y Salida
float error = 0.0;
float lastError = 0.0;
float pTerm = 0.0;
float iTerm = 0.0;
float dTerm = 0.0;
float usFinal = 1000.0; // Pulso PWM enviado al ESC (us)

int modoEdicion = 0; // 0: Normal, 1: Edit P, 2: Edit I, 3: Edit D

// Encoder
volatile int encoderPos = 0;
int lastEncoderPos = 0;

// Botón SW
int estadoSWAnterior = HIGH;
unsigned long ultimoDebounceBoton = 0;

// Temporizadores
unsigned long lastPIDTime = 0;
const unsigned long pidSampleTimeMs = 10; // PID a 100 Hz (10 ms)

unsigned long lastDisplayTime = 0;
const unsigned long displayRefreshMs = 100; // Refresh a 10 Hz (100 ms)


// 5. INTERRUPCIÓN DEL ENCODER --------------------------------------------------------------------------------------------------------------


void IRAM_ATTR ISR_Encoder() {
  bool clkVal = digitalRead(pinCLK);
  bool dtVal  = digitalRead(pinDT);

  if (clkVal == LOW) {
    if (dtVal == HIGH) encoderPos++;
    else               encoderPos--;
  }
}


// 6. FUNCIONES DE CONTROL Y SENSOR ---------------------------------------------------------------------------------------------------------


void escribirMicrosegundosESC(float microsegundos) {
  if (microsegundos < 1000) microsegundos = 1000;
  if (microsegundos > 2000) microsegundos = 2000;
  
  uint32_t duty = (microsegundos / 20000.0) * 16384.0;
  
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pinESC, duty);
  #else
    ledcWrite(canalLEDC, duty);
  #endif
}

float interpolarAngulo(float x_actual) {
  if (x_actual >= x_puntos[0]) return y_grados[0]; 
  if (x_actual <= x_puntos[NUM_PUNTOS - 1]) return y_grados[NUM_PUNTOS - 1]; 

  for (int i = 0; i < NUM_PUNTOS - 1; i++) {
    if (x_actual <= x_puntos[i] && x_actual >= x_puntos[i + 1]) {
      float m = (y_grados[i + 1] - y_grados[i]) / (x_puntos[i + 1] - x_puntos[i]);
      return y_grados[i] + m * (x_actual - x_puntos[i]);
    }
  }
  return 0.0;
}



// LECTURA DE SENSOR CON FILTRO PASO BAJAS Y MULTIMUESTREO 
float leerAnguloReal() {
  //Promedio de 5 lecturas rápidas para eliminar picos del ADC
  long sumaRaw = 0;
  for (int i = 0; i < 5; i++) {
    sumaRaw += analogRead(pinSensorEje);
  }
  float rawPromedio = (float)sumaRaw / 5.0;

  //Escalado e Interpolación
  float x = (rawPromedio / 4095.0) * 90.0; 
  float anguloSinFiltrar = interpolarAngulo(x);

  //Filtro Exponencial Paso Bajas (Alfa = 0.20)
  // 0.20 le da suavidad extrema eliminando los brincos ruidosos


  float alfa = 0.20; 
  float anguloFiltrado = (alfa * anguloSinFiltrar) + ((1.0 - alfa) * anguloFiltradoAnterior);
  
  anguloFiltradoAnterior = anguloFiltrado; // Guardar estado
  return anguloFiltrado;
}




void actualizarLED(float sp, float ang, int modo) {
  if (modo != 0) {
    analogWrite(pinRojo, 255);
    analogWrite(pinVerde, 150);
    analogWrite(pinAzul, 0);
  } else {
    float diff = abs(sp - ang);
    if (diff <= 2.0) {
      analogWrite(pinRojo, 0);
      analogWrite(pinVerde, 255);
      analogWrite(pinAzul, 0);
    } else if (diff <= 8.0) {
      analogWrite(pinRojo, 0);
      analogWrite(pinVerde, 255);
      analogWrite(pinAzul, 255);
    } else {
      analogWrite(pinRojo, 255);
      analogWrite(pinVerde, 0);
      analogWrite(pinAzul, 0);
    }
  }
}


// 7. SETUP ------------------------------------------------------------------------------------------------------------------------------------



void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  pinMode(pinCLK, INPUT);
  pinMode(pinDT, INPUT);
  pinMode(pinSW, INPUT);

  pinMode(pinRojo, OUTPUT);
  pinMode(pinVerde, OUTPUT);
  pinMode(pinAzul, OUTPUT);

  // Configurar LEDC (50Hz / 14 bits)
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(pinESC, freqLEDC, resLEDC);
  #else
    ledcSetup(canalLEDC, freqLEDC, resLEDC);
    ledcAttachPin(pinESC, canalLEDC);
  #endif

  miPantalla.begin();

  // --- ARMADO OBLIGATORIO DEL ESC ---
  escribirMicrosegundosESC(1000); 
  delay(4000); 

  // Inicializar valor base del filtro con la posición real
  int rawInicial = analogRead(pinSensorEje);
  float xInit = ((float)rawInicial / 4095.0) * 90.0;
  anguloFiltradoAnterior = interpolarAngulo(xInit);

  attachInterrupt(digitalPinToInterrupt(pinCLK), ISR_Encoder, FALLING);
  lastPIDTime = millis();
}


// 8. LOOP PRINCIPAL --------------------------------------------------------------------------------------------------------------------

void loop() {
  unsigned long now = millis();

  // --- A. Botón SW ---
  int estadoSWActual = digitalRead(pinSW);
  if (estadoSWAnterior == HIGH && estadoSWActual == LOW) {
    if (now - ultimoDebounceBoton > 200) {
      modoEdicion = (modoEdicion + 1) % 4;
      ultimoDebounceBoton = now;
    }
  }
  estadoSWAnterior = estadoSWActual;

  // --- B. Encoder ---
  if (encoderPos != lastEncoderPos) {
    int cambio = encoderPos - lastEncoderPos;
    lastEncoderPos = encoderPos;

    if (modoEdicion == 1) {
      Kp += cambio * 0.10;
      if (Kp < 0.0) Kp = 0.0;
      if (Kp > 20.0) Kp = 20.0;
    } 
    else if (modoEdicion == 2) {
      Ki += cambio * 0.01;
      if (Ki < 0.0) Ki = 0.0;
      if (Ki > 5.0) Ki = 5.0;
    } 
    else if (modoEdicion == 3) {
      Kd += cambio * 0.05;
      if (Kd < 0.0) Kd = 0.0;
      if (Kd > 10.0) Kd = 10.0;
    }
  }

  // Setpoint
  int rawPerilla = analogRead(pinPerilla);
  float setpointCalc = map(rawPerilla, 0, 4095, 0, 80);
  if (abs(setpointCalc - setpointFiltrado) >= 1.2) {
    setpointFiltrado = round(setpointCalc);
  }
  setpoint = setpointFiltrado;




  // PID CONTROL (100 Hz / 10 ms)
  if (now - lastPIDTime >= pidSampleTimeMs) {
    float dt = (now - lastPIDTime) / 1000.0;
    lastPIDTime = now;

    anguloReal = leerAnguloReal(); // Entrega el valor limpio y filtrado
    error = setpoint - anguloReal;



    // Proporcional
    pTerm = Kp * error;

    // Integral con Anti-Windup
    if (setpoint <= 2.0) { 
      iTerm = 0.0; // Reset en reposo
    } else {
      iTerm += (Ki * error * dt);
      if (iTerm > 180.0) iTerm = 180.0; 
      else if (iTerm < 0.0) iTerm = 0.0;
    }



    //Derivativo
    dTerm = Kd * (error - lastError) / dt;
    lastError = error;




    // Suma del PID
    float sumaPID = pTerm + iTerm + dTerm;
    
    if (sumaPID > 230.0) sumaPID = 230.0; 
    if (sumaPID < 0.0)   sumaPID = 0.0;

    // Cálculo del Pulso Final
    usFinal = 1000.0; // Reposo



    if (setpoint > 2.0) {
      usFinal = 1145.0 + sumaPID; 
    }

    // Enviar al ESC
    escribirMicrosegundosESC(usFinal);
  }

  // Refresh Pantalla, LED y Transmisión a LabVIEW (10 Hz / 100 ms)
  if (now - lastDisplayTime >= displayRefreshMs) {
    miPantalla.actualizarSetpoint(setpoint);
    miPantalla.actualizarAnguloReal(anguloReal);
    miPantalla.mostrarValoresPIDArco(Kp, Ki, Kd, modoEdicion);
    actualizarLED(setpoint, anguloReal, modoEdicion);

//----------------------------------------------- ENVIO DE DATOS A LABVIEW ------------------------------------------------------------------------
    // TRANSMISIÓN SERIAL (Formato CSV: SP,PV,Err,PWM)


    float errPct = 0.0;
    if (setpoint > 0.0) {
      errPct = (abs(error) / setpoint) * 100.0;
    } else {
      errPct = abs(error);
    }

    // Trama enviada: Setpoint, PV, %Error, Output (PWM us)
    Serial.print(setpoint, 2);     Serial.print(",");
    Serial.print(anguloReal, 2);   Serial.print(",");
    Serial.print(errPct, 2);       Serial.print(",");
    Serial.println(usFinal, 2);    // \n al final
    
    lastDisplayTime = now;
  }
}