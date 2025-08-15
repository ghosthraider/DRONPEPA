/**
 * Controlador de Vuelo ESP32 + MPU6050
 * Control por teclado (sin receptor RC)
 */

#include <Arduino.h>
#include <Wire.h>

//==============================================================================
// CONFIGURACIÓN DE PINES ESP32
//==============================================================================
// Motores (ESCs)
#define PIN_ESC_1    33  // Motor 1 - Frontal Derecho (CCW)
#define PIN_ESC_2    25  // Motor 2 - Trasero Derecho (CW)
#define PIN_ESC_3    27  // Motor 3 - Trasero Izquierdo (CCW)
#define PIN_ESC_4    26  // Motor 4 - Frontal Izquierdo (CW)

// LED de estado
#define PIN_LED         12

// I2C MPU6050
#define PIN_SDA         21
#define PIN_SCL         22
#define MPU6050_ADDR    0x68

//==============================================================================
// CONFIGURACIÓN PWM
//==============================================================================
#define PWM_FREQUENCY   500
#define PWM_RESOLUTION  11
#define MAX_DUTY_CYCLE  (int)(pow(2, PWM_RESOLUTION) - 1)

// Canales PWM
#define PWM_CHANNEL_1   1
#define PWM_CHANNEL_2   2
#define PWM_CHANNEL_3   3
#define PWM_CHANNEL_4   4
#define PWM_LED_CHANNEL 0

//==============================================================================
// PARÁMETROS PID
//==============================================================================
// Roll/Pitch PID
#define PID_P_GAIN_ROLL   1.3f
#define PID_I_GAIN_ROLL   0.04f
#define PID_D_GAIN_ROLL   18.0f
#define PID_MAX_ROLL      400

// Yaw PID
#define PID_P_GAIN_YAW    4.0f
#define PID_I_GAIN_YAW    0.02f
#define PID_D_GAIN_YAW    0.0f
#define PID_MAX_YAW       400

//==============================================================================
// CONTROL POR TECLADO
//==============================================================================
struct KeyboardControl {
  int throttle = 1000;      // Throttle: W/S (1000-2000)
  int roll = 1500;          // Roll: A/D (1000-2000)
  int pitch = 1500;         // Pitch: ↑/↓ (1000-2000)
  int yaw = 1500;           // Yaw: ←/→ (1000-2000)
  bool armed = false;       // Armado: SPACE
  
  // Incrementos de control
  const int THROTTLE_STEP = 20;
  const int CONTROL_STEP = 50;
  const int CONTROL_RETURN = 10;  // Velocidad de retorno al centro
} keyboard;

//==============================================================================
// VARIABLES GLOBALES
//==============================================================================
// MPU6050
int16_t accX, accY, accZ;
int16_t gyroX, gyroY, gyroZ;
float angleRoll, anglePitch;
float gyroRollInput, gyroPitchInput, gyroYawInput;
float gyroRollCalibration, gyroPitchCalibration, gyroYawCalibration;

// PID
float pidRollSetpoint, pidPitchSetpoint, pidYawSetpoint;
float pidOutputRoll, pidOutputPitch, pidOutputYaw;
float pidIMemRoll, pidIMemPitch, pidIMemYaw;
float pidLastRollDError, pidLastPitchDError, pidLastYawDError;
float rollLevelAdjust, pitchLevelAdjust;

// ESCs
int esc1, esc2, esc3, esc4;
int throttle;

// Sistema
unsigned long loopTimer;
unsigned long lastKeyboardUpdate = 0;
unsigned long lastStatusPrint = 0;

//==============================================================================
// FUNCIONES DE CONTROL POR TECLADO
//==============================================================================
void printControls() {
  Serial.println("\n=== CONTROLES DE TECLADO ===");
  Serial.println("W/S: Throttle ↑/↓");
  Serial.println("A/D: Roll ←/→");
  Serial.println("U/K: Pitch adelante/atrás");
  Serial.println("J/L: Yaw rotar izq/der");
  Serial.println("SPACE: Armar/Desarmar");
  Serial.println("R: Reset posición");
  Serial.println("C: Mostrar controles");
  Serial.println("Q: Parada emergencia");
  Serial.println("===============================\n");
}

void processKeyboardInput() {
  if (Serial.available() > 0) {
    char key = Serial.read();
    
    // Limpiar buffer serie
    while(Serial.available()) Serial.read();
    
    switch(key) {
      // THROTTLE
      case 'w':
      case 'W':
        keyboard.throttle = constrain(keyboard.throttle + keyboard.THROTTLE_STEP, 1000, 2000);
        Serial.printf("Throttle: %d\n", keyboard.throttle);
        break;
        
      case 's':
      case 'S':
        keyboard.throttle = constrain(keyboard.throttle - keyboard.THROTTLE_STEP, 1000, 2000);
        Serial.printf("Throttle: %d\n", keyboard.throttle);
        break;
      
      // ROLL
      case 'a':
      case 'A':
        keyboard.roll = constrain(keyboard.roll - keyboard.CONTROL_STEP, 1000, 2000);
        Serial.printf("Roll: %d (Izquierda)\n", keyboard.roll);
        break;
        
      case 'd':
      case 'D':
        keyboard.roll = constrain(keyboard.roll + keyboard.CONTROL_STEP, 1000, 2000);
        Serial.printf("Roll: %d (Derecha)\n", keyboard.roll);
        break;
      
      // PITCH (usando caracteres especiales para flechas)
      case 'u':  // Simula flecha arriba
      case 'U':
        keyboard.pitch = constrain(keyboard.pitch + keyboard.CONTROL_STEP, 1000, 2000);
        Serial.printf("Pitch: %d (Adelante)\n", keyboard.pitch);
        break;
        
      case 'k':  // Simula flecha abajo
      case 'K':
        keyboard.pitch = constrain(keyboard.pitch - keyboard.CONTROL_STEP, 1000, 2000);
        Serial.printf("Pitch: %d (Atrás)\n", keyboard.pitch);
        break;
      
      // YAW
      case 'j':  // Simula flecha izquierda
      case 'J':
        keyboard.yaw = constrain(keyboard.yaw - keyboard.CONTROL_STEP, 1000, 2000);
        Serial.printf("Yaw: %d (Rotar Izq)\n", keyboard.yaw);
        break;
        
      case 'l':  // Simula flecha derecha
      case 'L':
        keyboard.yaw = constrain(keyboard.yaw + keyboard.CONTROL_STEP, 1000, 2000);
        Serial.printf("Yaw: %d (Rotar Der)\n", keyboard.yaw);
        break;
      
      // ARMADO/DESARMADO
      case ' ':  // SPACE
        keyboard.armed = !keyboard.armed;
        if(keyboard.armed) {
          // Reset al armar
          angleRoll = 0;
          anglePitch = 0;
          pidIMemRoll = 0;
          pidIMemPitch = 0;
          pidIMemYaw = 0;
          Serial.println("*** ARMADO - ¡CUIDADO! ***");
        } else {
          keyboard.throttle = 1000;  // Throttle a mínimo al desarmar
          Serial.println("*** DESARMADO ***");
        }
        break;
      
      // RESET POSICIÓN
      case 'r':
      case 'R':
        keyboard.roll = 1500;
        keyboard.pitch = 1500;
        keyboard.yaw = 1500;
        Serial.println("Posición reseteada al centro");
        break;
      
      // AYUDA
      case 'c':
      case 'C':
        printControls();
        break;
      
      // INFO DEL SISTEMA
      case 'q':
      case 'Q':
        keyboard.throttle = 1000;
        keyboard.armed = false;
        Serial.println("*** PARADA DE EMERGENCIA ***");
        break;
        
      default:
        Serial.println("Tecla no reconocida. Presiona 'C' para ver controles.");
        break;
    }
  }
}

void updateKeyboardControls() {
  // Retorno automático al centro (excepto throttle)
  if(millis() - lastKeyboardUpdate > 50) {  // Cada 50ms
    // Roll hacia el centro
    if(keyboard.roll > 1500) {
      keyboard.roll = max(1500, keyboard.roll - keyboard.CONTROL_RETURN);
    } else if(keyboard.roll < 1500) {
      keyboard.roll = min(1500, keyboard.roll + keyboard.CONTROL_RETURN);
    }
    
    // Pitch hacia el centro
    if(keyboard.pitch > 1500) {
      keyboard.pitch = max(1500, keyboard.pitch - keyboard.CONTROL_RETURN);
    } else if(keyboard.pitch < 1500) {
      keyboard.pitch = min(1500, keyboard.pitch + keyboard.CONTROL_RETURN);
    }
    
    // Yaw hacia el centro
    if(keyboard.yaw > 1500) {
      keyboard.yaw = max(1500, keyboard.yaw - keyboard.CONTROL_RETURN);
    } else if(keyboard.yaw < 1500) {
      keyboard.yaw = min(1500, keyboard.yaw + keyboard.CONTROL_RETURN);
    }
    
    lastKeyboardUpdate = millis();
  }
}

void printStatus() {
  if(millis() - lastStatusPrint > 2000) {  // Cada 2 segundos
    Serial.printf("[%s] T:%d R:%d P:%d Y:%d | Ángulos R:%.1f° P:%.1f° | Motores %d/%d/%d/%d\n",
                  keyboard.armed ? "ARM" : "DIS",
                  keyboard.throttle, keyboard.roll, keyboard.pitch, keyboard.yaw,
                  angleRoll, anglePitch,
                  esc1, esc2, esc3, esc4);
    lastStatusPrint = millis();
  }
}

//==============================================================================
// FUNCIONES MPU6050
//==============================================================================
void setupMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0x00);  // Despertar MPU6050
  Wire.endTransmission();
  
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);  // GYRO_CONFIG
  Wire.write(0x08);  // ±500°/s
  Wire.endTransmission();
  
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C);  // ACCEL_CONFIG
  Wire.write(0x10);  // ±8g
  Wire.endTransmission();
  
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1A);  // CONFIG
  Wire.write(0x03);  // Filtro pasa-bajas ~43Hz
  Wire.endTransmission();
}

void readMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  Wire.endTransmission();
  Wire.requestFrom(MPU6050_ADDR, 14);
  
  accX = Wire.read() << 8 | Wire.read();
  accY = Wire.read() << 8 | Wire.read();
  accZ = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // Temperatura (no usada)
  gyroX = Wire.read() << 8 | Wire.read();
  gyroY = Wire.read() << 8 | Wire.read();
  gyroZ = Wire.read() << 8 | Wire.read();
}

void calibrateMPU6050() {
  Serial.println("Calibrando MPU6050... Mantén el dron inmóvil");
  
  gyroRollCalibration = 0;
  gyroPitchCalibration = 0;
  gyroYawCalibration = 0;
  
  for(int i = 0; i < 2000; i++) {
    if(i % 125 == 0) {
      Serial.print(".");
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    }
    
    readMPU6050();
    gyroRollCalibration += gyroX;
    gyroPitchCalibration += gyroY;
    gyroYawCalibration += gyroZ;
    delay(3);
  }
  
  gyroRollCalibration /= 2000;
  gyroPitchCalibration /= 2000;
  gyroYawCalibration /= 2000;
  
  digitalWrite(PIN_LED, LOW);
  Serial.println(" ¡Calibración completada!");
}

void calculateAngles() {
  readMPU6050();
  
  // Aplicar calibración
  gyroX -= gyroRollCalibration;
  gyroY -= gyroPitchCalibration;
  gyroZ -= gyroYawCalibration;
  
  // Convertir a grados/segundo
  gyroRollInput = gyroRollInput * 0.7 + (gyroX / 65.5) * 0.3;
  gyroPitchInput = gyroPitchInput * 0.7 + (gyroY / 65.5) * 0.3;
  gyroYawInput = gyroYawInput * 0.7 + (gyroZ / 65.5) * 0.3;
  
  // Cálculo de ángulos con giroscopio
  angleRoll += gyroX * 0.0000611;  // 1/(250Hz * 65.5)
  anglePitch += gyroY * 0.0000611;
  
  // Corrección por yaw
  anglePitch -= angleRoll * sin(gyroZ * 0.000001066);
  angleRoll += anglePitch * sin(gyroZ * 0.000001066);
  
  // Ángulos del acelerómetro
  long accTotalVector = sqrt((accX*accX) + (accY*accY) + (accZ*accZ));
  
  if(abs(accY) < accTotalVector) {
    float anglePitchAcc = asin((float)accY / accTotalVector) * 57.296;
    anglePitch = anglePitch * 0.9996 + anglePitchAcc * 0.0004;
  }
  
  if(abs(accX) < accTotalVector) {
    float angleRollAcc = asin((float)accX / accTotalVector) * -57.296;
    angleRoll = angleRoll * 0.9996 + angleRollAcc * 0.0004;
  }
  
  // Ajustes de nivelación
  pitchLevelAdjust = anglePitch * 15;
  rollLevelAdjust = angleRoll * 15;
}

//==============================================================================
// FUNCIONES PID
//==============================================================================
void calculatePID() {
  // Setpoints del teclado (convertir de 1000-2000 a -164 a +164)
  pidRollSetpoint = 0;
  if(keyboard.roll > 1508) pidRollSetpoint = keyboard.roll - 1508;
  else if(keyboard.roll < 1492) pidRollSetpoint = keyboard.roll - 1492;
  pidRollSetpoint -= rollLevelAdjust;
  pidRollSetpoint /= 3.0;
  
  pidPitchSetpoint = 0;
  if(keyboard.pitch > 1508) pidPitchSetpoint = keyboard.pitch - 1508;
  else if(keyboard.pitch < 1492) pidPitchSetpoint = keyboard.pitch - 1492;
  pidPitchSetpoint -= pitchLevelAdjust;
  pidPitchSetpoint /= 3.0;
  
  pidYawSetpoint = 0;
  if(keyboard.throttle > 1050) {  // Solo yaw si hay throttle
    if(keyboard.yaw > 1508) pidYawSetpoint = (keyboard.yaw - 1508) / 3.0;
    else if(keyboard.yaw < 1492) pidYawSetpoint = (keyboard.yaw - 1492) / 3.0;
  }
  
  // PID Roll
  float pidErrorTemp = gyroRollInput - pidRollSetpoint;
  pidIMemRoll += pidErrorTemp;
  if(pidIMemRoll > PID_MAX_ROLL) pidIMemRoll = PID_MAX_ROLL;
  else if(pidIMemRoll < -PID_MAX_ROLL) pidIMemRoll = -PID_MAX_ROLL;
  
  pidOutputRoll = PID_P_GAIN_ROLL * pidErrorTemp + PID_I_GAIN_ROLL * pidIMemRoll + PID_D_GAIN_ROLL * (pidErrorTemp - pidLastRollDError);
  if(pidOutputRoll > PID_MAX_ROLL) pidOutputRoll = PID_MAX_ROLL;
  else if(pidOutputRoll < -PID_MAX_ROLL) pidOutputRoll = -PID_MAX_ROLL;
  pidLastRollDError = pidErrorTemp;
  
  // PID Pitch
  pidErrorTemp = gyroPitchInput - pidPitchSetpoint;
  pidIMemPitch += pidErrorTemp;
  if(pidIMemPitch > PID_MAX_ROLL) pidIMemPitch = PID_MAX_ROLL;
  else if(pidIMemPitch < -PID_MAX_ROLL) pidIMemPitch = -PID_MAX_ROLL;
  
  pidOutputPitch = PID_P_GAIN_ROLL * pidErrorTemp + PID_I_GAIN_ROLL * pidIMemPitch + PID_D_GAIN_ROLL * (pidErrorTemp - pidLastPitchDError);
  if(pidOutputPitch > PID_MAX_ROLL) pidOutputPitch = PID_MAX_ROLL;
  else if(pidOutputPitch < -PID_MAX_ROLL) pidOutputPitch = -PID_MAX_ROLL;
  pidLastPitchDError = pidErrorTemp;
  
  // PID Yaw
  pidErrorTemp = gyroYawInput - pidYawSetpoint;
  pidIMemYaw += pidErrorTemp;
  if(pidIMemYaw > PID_MAX_YAW) pidIMemYaw = PID_MAX_YAW;
  else if(pidIMemYaw < -PID_MAX_YAW) pidIMemYaw = -PID_MAX_YAW;
  
  pidOutputYaw = PID_P_GAIN_YAW * pidErrorTemp + PID_I_GAIN_YAW * pidIMemYaw + PID_D_GAIN_YAW * (pidErrorTemp - pidLastYawDError);
  if(pidOutputYaw > PID_MAX_YAW) pidOutputYaw = PID_MAX_YAW;
  else if(pidOutputYaw < -PID_MAX_YAW) pidOutputYaw = -PID_MAX_YAW;
  pidLastYawDError = pidErrorTemp;
}

//==============================================================================
// FUNCIONES ESC
//==============================================================================
void setupESCs() {
  ledcSetup(PWM_CHANNEL_1, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcSetup(PWM_CHANNEL_2, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcSetup(PWM_CHANNEL_3, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcSetup(PWM_CHANNEL_4, PWM_FREQUENCY, PWM_RESOLUTION);
  
  ledcAttachPin(PIN_ESC_1, PWM_CHANNEL_1);
  ledcAttachPin(PIN_ESC_2, PWM_CHANNEL_2);
  ledcAttachPin(PIN_ESC_3, PWM_CHANNEL_3);
  ledcAttachPin(PIN_ESC_4, PWM_CHANNEL_4);
  
  // Inicializar ESCs con señal mínima
  for(int i = 0; i < 1000; i++) {
    ledcWrite(PWM_CHANNEL_1, 1000 * MAX_DUTY_CYCLE / 2000);
    ledcWrite(PWM_CHANNEL_2, 1000 * MAX_DUTY_CYCLE / 2000);
    ledcWrite(PWM_CHANNEL_3, 1000 * MAX_DUTY_CYCLE / 2000);
    ledcWrite(PWM_CHANNEL_4, 1000 * MAX_DUTY_CYCLE / 2000);
    delayMicroseconds(1000);
  }
}

void calculateMotorOutputs() {
  throttle = keyboard.throttle;
  
  if(keyboard.armed && throttle > 1050) {
    if(throttle > 1800) throttle = 1800;  // Limitar throttle máximo
    
    esc1 = throttle - pidOutputPitch + pidOutputRoll - pidOutputYaw;  // Frontal Derecho
    esc2 = throttle + pidOutputPitch + pidOutputRoll + pidOutputYaw;  // Trasero Derecho
    esc3 = throttle + pidOutputPitch - pidOutputRoll - pidOutputYaw;  // Trasero Izquierdo
    esc4 = throttle - pidOutputPitch - pidOutputRoll + pidOutputYaw;  // Frontal Izquierdo
    
    // Mantener motores girando mínimo
    if(esc1 < 1100) esc1 = 1100;
    if(esc2 < 1100) esc2 = 1100;
    if(esc3 < 1100) esc3 = 1100;
    if(esc4 < 1100) esc4 = 1100;
    
    // Limitar máximo
    if(esc1 > 2000) esc1 = 2000;
    if(esc2 > 2000) esc2 = 2000;
    if(esc3 > 2000) esc3 = 2000;
    if(esc4 > 2000) esc4 = 2000;
  } else {
    esc1 = 1000;
    esc2 = 1000;
    esc3 = 1000;
    esc4 = 1000;
  }
  
  // Enviar señales a ESCs
  ledcWrite(PWM_CHANNEL_1, esc1 * MAX_DUTY_CYCLE / 2000);
  ledcWrite(PWM_CHANNEL_2, esc2 * MAX_DUTY_CYCLE / 2000);
  ledcWrite(PWM_CHANNEL_3, esc3 * MAX_DUTY_CYCLE / 2000);
  ledcWrite(PWM_CHANNEL_4, esc4 * MAX_DUTY_CYCLE / 2000);
}

//==============================================================================
// SETUP
//==============================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n🚁 CONTROLADOR DE VUELO ESP32 + MPU6050");
  Serial.println("📱 CONTROL POR TECLADO");
  
  // Configurar pines
  pinMode(PIN_LED, OUTPUT);
  
  // LED
  ledcSetup(PWM_LED_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcAttachPin(PIN_LED, PWM_LED_CHANNEL);
  
  // I2C
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  
  // Configurar MPU6050
  Serial.println("🔧 Configurando MPU6050...");
  setupMPU6050();
  delay(250);
  
  // Calibrar MPU6050
  calibrateMPU6050();
  
  // Configurar ESCs
  Serial.println("⚙️ Configurando ESCs...");
  setupESCs();
  
  digitalWrite(PIN_LED, LOW);
  Serial.println("✅ ¡Sistema listo!");
  
  printControls();
  
  loopTimer = micros();
}

//==============================================================================
// LOOP PRINCIPAL
//==============================================================================
void loop() {
  // Procesar entrada del teclado
  processKeyboardInput();
  
  // Actualizar controles (retorno al centro)
  updateKeyboardControls();
  
  // Calcular ángulos y giroscopio
  calculateAngles();
  
  // Calcular PID
  calculatePID();
  
  // Calcular salidas de motores
  calculateMotorOutputs();
  
  // Mostrar estado periódicamente
  printStatus();
  
  // Indicador de sobrecarga del loop
  if(micros() - loopTimer > 4050) {
    digitalWrite(PIN_LED, HIGH);
  } else {
    digitalWrite(PIN_LED, LOW);
  }
  
  // Mantener frecuencia de 250Hz (4000us por loop)
  while(micros() - loopTimer < 4000);
  loopTimer = micros();
}