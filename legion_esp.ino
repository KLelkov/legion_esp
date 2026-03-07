#include <Arduino.h>           // Для ESP32 необходимо подключить заголовочный файл Arduino
#include "MessageFormatter.h"  // Подключаем формирователь сообщений

#define PI 3.1415926

// ========================================================
// Установление пинов управления моторами
// ========================================================

const byte MOTOR_R_PWM = 1;  // PWM пин переднего левого мотора
const byte MOTOR_R = 2;      // Направление переднего левого мотора

const byte MOTOR_L_PWM = 42;  // PWM пин переднего правого мотора
const byte MOTOR_L = 41;      // Направление переднего правого мотора

// ----- Передний левый энкодер -----
const byte ENCODER_PIN_A_LEFT = 5;
const byte ENCODER_PIN_B_LEFT = 6;

volatile int pulseCount_LEFT = 0;
volatile byte lastStateA_LEFT = LOW;
volatile bool direction_LEFT = true;

// ----- Передний правый энкодер -----
const byte ENCODER_PIN_A_RIGHT = 7;
const byte ENCODER_PIN_B_RIGHT = 15;

volatile int pulseCount_RIGHT = 0;
volatile byte lastStateA_RIGHT = LOW;
volatile bool direction_RIGHT = true;

// Количество импульсов на один оборот колеса
const int ENCODER_PPR_FRONT = 1240;

// Глобальное время последнего измерения
unsigned long lastTime = 0;

// Предыдущие значения счётчиков энкодеров
int pulseCountPrev[2] = {0};  

// Период основного цикла отправки данных (мс)
const float rps_2_encoder = ENCODER_PPR_FRONT / (2.0 * PI * 100.0);
const unsigned long CYCLE_TIME = 10;
unsigned long previousMillis = 0;
unsigned long previousFBMillis = 0;

// --------------------------------------------------------------------
// Прототипы функций прерываний
void wheelSpeed_LEFT();
void wheelSpeed_RIGHT();

struct WheelRates {
  float left;  // rad/s
  float right; // rad/s
};


void setup() {
  Serial.begin(115200);  // Инициализация UART
  while (!Serial);       // Ждём, пока подключится последовательный порт
  Serial.println("Arduino запущена и готова к работе.");

// Настройка пинов управления моторами на выход
  pinMode(MOTOR_L, OUTPUT);
  pinMode(MOTOR_R, OUTPUT);
  pinMode(MOTOR_L_PWM, OUTPUT);
  pinMode(MOTOR_R_PWM, OUTPUT);

  // Настройка энкодеров и прерываний
  // Левый передний
  pinMode(ENCODER_PIN_A_LEFT, INPUT);
  pinMode(ENCODER_PIN_B_LEFT, INPUT);
  lastStateA_LEFT = digitalRead(ENCODER_PIN_A_LEFT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A_LEFT), wheelSpeed_LEFT, CHANGE);

  // Правый передний
  pinMode(ENCODER_PIN_A_RIGHT, INPUT);
  pinMode(ENCODER_PIN_B_RIGHT, INPUT);
  lastStateA_RIGHT = digitalRead(ENCODER_PIN_A_RIGHT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A_RIGHT), wheelSpeed_RIGHT, CHANGE);

}

float targetWheelSpeeds[2] = { 0.0 };
float left_int = 0.0;
float right_int = 0.0;
float left_last = 0.0;
float right_last = 0.0;

void loop() {

  // Получение данных от Python через Serial
  if (Serial.available() > 0) {
    String receivedLine = Serial.readStringUntil('\n');
    if (receivedLine.length() > 0) {
      int velocity10 = 0, rate10 = 0;
      if (parseReceivedMessage(receivedLine, velocity10, rate10)) {
        
        Serial.print("Получено от Python: velocity*10 = ");
        Serial.print(velocity10);
        Serial.print(", rate*10 = ");
        Serial.println(rate10);

        // Задание требуемых скоростей для каждого колеса
        WheelRates WR = calculateWheelSpeeds(velocity10 / 10.0, rate10 / 10.0);
        targetWheelSpeeds[0] = WR.left;
        targetWheelSpeeds[1] = WR.right;

        left_int = 0;
        right_int = 0;


      } else {
        Serial.print("Ошибка разбора сообщения: ");
        Serial.println(receivedLine);
      }
    }
  }
  
  int lfCount = 0;
  int rfCount = 0;
  
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= CYCLE_TIME) { 
    previousMillis = currentMillis;

    noInterrupts(); // Защита от прерываний

    lfCount = pulseCount_LEFT;
    rfCount = pulseCount_RIGHT;


    // Сброс счетчиков для следующего цикла
    pulseCount_LEFT = 0;
    pulseCount_RIGHT = 0;

    interrupts();

    int desired_encoder_rate_left = targetWheelSpeeds[0] * rps_2_encoder;
    int desired_encoder_rate_right = targetWheelSpeeds[1] * rps_2_encoder;
  
    // Вычисление управляющих воздействий PID-регулятором
    int controlSignals[2];
  
    float left_error = desired_encoder_rate_left - lfCount;
    controlSignals[0] = int(2.5 * left_error + 0.2 * (left_error - left_last) + 1.1 * left_int);
    left_int = left_int + left_error;
    left_last = left_error;
    left_int = constrain(left_int, -1000, 1000);

    float right_error = desired_encoder_rate_right - rfCount;
    controlSignals[1] = -int(2.5 * right_error + 0.2 * (right_error - right_last) + 1.1 * right_int); 
    right_int = right_int + right_error;
    right_last = right_error;
    right_int = constrain(right_int, -1000, 1000);

    // Применение управляющих сигналов к моторам
    applyMotorControl(controlSignals);

    // Отправка данных на Python с заданной периодичностью
    if (currentMillis - previousFBMillis >= 200)
    {
      previousFBMillis = currentMillis;
      // Формирование сообщения с помощью функции createMessage()
      String message = createMessage(lfCount / rps_2_encoder, rfCount / rps_2_encoder);
      // Отправка сформированного сообщения
      Serial.write(message.c_str());
    }
  }

}


// Функция для управления направлением и скоростью моторов
void applyMotorControl(const int controlSignals[2]) {

  // Управление направлением вращения
  if (controlSignals[0] > 0)
  {
    digitalWrite(MOTOR_L,  LOW);
    analogWrite(MOTOR_L_PWM, (int)constrain(abs(controlSignals[0]), 0, 255));
  }
  else
  {
    digitalWrite(MOTOR_L,  HIGH);
    analogWrite(MOTOR_L_PWM, (int)constrain(255 - abs(controlSignals[0]), 0, 255));
  }
  
  if (controlSignals[1] > 0)
  {
    digitalWrite(MOTOR_R,  LOW);
    analogWrite(MOTOR_R_PWM, (int)constrain(abs(controlSignals[1]), 0, 255));
  }
  else
  {
    digitalWrite(MOTOR_R,  HIGH);
    analogWrite(MOTOR_R_PWM, (int)constrain(255 - abs(controlSignals[1]), 0, 255));
  }
}

// ========================================================
// Прерывания для энкодеров 
// ========================================================

// Левый передний
void wheelSpeed_LEFT() {
  byte currentStateA = digitalRead(ENCODER_PIN_A_LEFT);

  // Определение направления по фронту и состоянию канала B
  if (lastStateA_LEFT == LOW && currentStateA == HIGH) {
    int stateB = digitalRead(ENCODER_PIN_B_LEFT);
    direction_LEFT = (stateB == LOW);
  } else if (lastStateA_LEFT == HIGH && currentStateA == LOW) {
    int stateB = digitalRead(ENCODER_PIN_B_LEFT);
    direction_LEFT = (stateB == HIGH);
  }

  lastStateA_LEFT = currentStateA;

  // Обновление счетчика импульсов на основе флага направления
  if (direction_LEFT)
    pulseCount_LEFT++;
  else
    pulseCount_LEFT--;
}


// Правый передний
void wheelSpeed_RIGHT() {
  byte currentStateA = digitalRead(ENCODER_PIN_A_RIGHT);

  if (lastStateA_RIGHT == LOW && currentStateA == HIGH) {
    int stateB = digitalRead(ENCODER_PIN_B_RIGHT);
    direction_RIGHT = (stateB == LOW);
  } else if (lastStateA_RIGHT == HIGH && currentStateA == LOW) {
    int stateB = digitalRead(ENCODER_PIN_B_RIGHT);
    direction_RIGHT = (stateB == HIGH);
  }

  lastStateA_RIGHT = currentStateA;

  if (direction_RIGHT)
    pulseCount_RIGHT--;
  else
    pulseCount_RIGHT++;
}


WheelRates calculateWheelSpeeds(float vel, float rate)
{
  float lb = 0.185;
  float r = 0.068 / 2.0;
  float v_left = vel - (rate * lb / 2.0);
  float v_right = vel + (rate * lb / 2.0);

  float rad_s_left = v_left / r;
  float rad_s_right = v_right / r;
  Serial.print("Calculated the rates: ");
  Serial.print(rad_s_left);
  Serial.print(" ");
  Serial.println(rad_s_right);

  WheelRates out;
  out.left = rad_s_left;
  out.right = rad_s_right;
  return out;
}


// ------------- Расчёт угловых скоростей (рад/с) -----------------
float calculateWheelSpeeds1(float wheelSpeeds[2]) {
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0f;  // Преобразуем в секунды
  lastTime = currentTime;

  // Проверка на минимальный интервал времени
  if (dt <= 0.001f) {  // 1 мс минимальный интервал
    for (int i = 0; i < 2; i++) wheelSpeeds[i] = 0.0f;
    return 0;
  }

  // Коэффициенты преобразования (импульсы -> радианы)
  const float front_conv = 2.0f * M_PI / ENCODER_PPR_FRONT;

  int currentPulseCount[2] = {
    pulseCount_LEFT,
    pulseCount_RIGHT
  };

  // Расчёт для передних колёс (LF, RF)
  for (int i = 0; i < 2; i++) {
    int delta = currentPulseCount[i] - pulseCountPrev[i];
    wheelSpeeds[i] = delta * front_conv / dt;
    pulseCountPrev[i] = currentPulseCount[i];
  }

  return 0;
}
