#include <Arduino.h>           // Для ESP32 необходимо подключить заголовочный файл Arduino
#include "MessageFormatter.h"  // Подключаем формирователь сообщений

// ========================================================
// Установление пинов управления моторами
// ========================================================

const byte MOTOR_L_PWM = 1;  // PWM пин переднего левого мотора
const byte MOTOR_L = 2;      // Направление переднего левого мотора

const byte MOTOR_R_PWM = 42;  // PWM пин переднего правого мотора
const byte MOTOR_R = 41;      // Направление переднего правого мотора

// LEDC PWM configuration
// we’ll use timer 0, 8-bit resolution, ~5 kHz frequency
//const int PWM_FREQ    = 20000;
//const int PWM_CHANNEL_L = 0;
//const int PWM_CHANNEL_R = 1;
//const int PWM_RESOLUTION = 8;   // 0–255 duty

// ========================================================
// Настройка энкодеров для четырёх колёс
// ENCODER_PIN_A_* - Пин A
// ENCODER_PIN_B_* - Пин B
// pulseCount_*    - Счетчик импульсов
// lastStateA_*    - Последнее состояние канала A
// direction_*     - Флаг направления: true для прямого, false для обратного
// ========================================================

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
const int ENCODER_PPR_FRONT = 470;


// Глобальное время последнего измерения
unsigned long lastTime = 0;

// Предыдущие значения счётчиков энкодеров
int pulseCountPrev[2] = {0};  

// Период основного цикла отправки данных (мс)
const unsigned long CYCLE_TIME = 100;
unsigned long previousMillis = 0;

// PID-коэффициенты [P, I, D] для каждого колеса
const float coefs[2][3] = {
    {1.0, -0.1, 0.00},  // L
    {1.0, -0.1, 0.00}   // R
};

// Хранение состояния PID-контроллера
float previous_error[2] = { 0 };  // Предыдущая ошибка для каждого колеса
float integral[2] = { 0 };        // Интегральная составляющая для каждого колеса

// --------------------------------------------------------------------
// Прототипы функций прерываний
void wheelSpeed_LEFT();
void wheelSpeed_RIGHT();
//void IRAM_ATTR wheelISR_LEFT();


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
  //pinMode(ENCODER_PIN_A_LEFT, INPUT_PULLUP);
  //pinMode(ENCODER_PIN_B_LEFT, INPUT_PULLUP);
  lastStateA_LEFT = digitalRead(ENCODER_PIN_A_LEFT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A_LEFT), wheelSpeed_LEFT, CHANGE);
  //attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A_LEFT), wheelISR_LEFT, CHANGE);


  // Правый передний
  pinMode(ENCODER_PIN_A_RIGHT, INPUT);
  pinMode(ENCODER_PIN_B_RIGHT, INPUT);
  lastStateA_RIGHT = digitalRead(ENCODER_PIN_A_RIGHT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A_RIGHT), wheelSpeed_RIGHT, CHANGE);


  //ledcAttach(PWM_CHANNEL_L, PWM_FREQ, PWM_RESOLUTION);
  //ledcWrite(MOTOR_L_PWM, 0);

  //ledcAttach(PWM_CHANNEL_R, PWM_FREQ, PWM_RESOLUTION);
  //ledcWrite(MOTOR_R_PWM, 0);

}

int targetWheelSpeeds[2] = { 0 };
float left_int = 0.0;

void loop() {

  int speedRight = 0, speedLeft = 0;
  

  // Получение данных от Python через Serial
  if (Serial.available() > 0) {
    String receivedLine = Serial.readStringUntil('\n');
    if (receivedLine.length() > 0) {
      if (parseReceivedMessage(receivedLine, speedLeft, speedRight)) {
        Serial.print("Получено от Python: speedRight = ");
        Serial.print(speedLeft);
        Serial.print(", speedLeft = ");
        Serial.println(speedRight);

        int controlSignals[2];
        controlSignals[0] = speedLeft;
        controlSignals[1] = speedRight;
        //applyMotorControl(controlSignals);
        //left_int = 0;

        // Задание требуемых скоростей для каждого колеса
        targetWheelSpeeds[0] = speedLeft;
        targetWheelSpeeds[1] = speedRight;

      } else {
        Serial.print("Ошибка разбора сообщения: ");
        Serial.println(receivedLine);
      }
    }
  }

  
  int lfCount = 0;
  int rfCount = 0;
  // Отправка данных на Python с заданной периодичностью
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

    // Расчёт текущих угловых скоростей колёс
    float wheelSpeeds[2];
    wheelSpeeds[0] = lfCount;
    wheelSpeeds[1] = rfCount; 
    //calculateWheelSpeeds(wheelSpeeds);
  
    // Вычисление управляющих воздействий PID-регулятором
    int controlSignals[2];
    //calculatePID(wheelSpeeds, targetWheelSpeeds, controlSignals);
    float left_error = targetWheelSpeeds[0] - lfCount;
    controlSignals[1] = int(1.5 * left_error + 0.2 * left_int); // TODO: Тут перепутал - нужно чтобы везде первый элемент массива отвечал за ЛЕВО (двигатель, энкодер и т.п.)
    left_int = left_int + left_error;

  // Применение управляющих сигналов к моторам
  applyMotorControl(controlSignals);

    // Формирование сообщения с помощью функции createMessage()
    String message = createMessage(lfCount, rfCount);
    // Отправка сформированного сообщения
    Serial.write(message.c_str());
    Serial.print(" -> ");
    Serial.println(left_error);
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
    pulseCount_RIGHT++;
  else
    pulseCount_RIGHT--;
}


// ---------------------- PID-регулятор --------------------------
void calculatePID(const float current_vel[2], const int requir_vel[2], int control_input[2]) {
  // Временная переменная для производной составляющей
  float derivative;
  float required_vel[2];

  required_vel[0] = (float)requir_vel[0];
  required_vel[1] = (float)requir_vel[1];

  // Цикл по всем 2 колесам
  for (int i = 0; i < 2; i++) {
    // Рассчитываем ошибку регулирования
    float error = required_vel[i] - current_vel[i];

    // Обновляем интегральную составляющую (с насыщением)
    integral[i] += error;
    // Ограничение интегральной составляющей (антивиндкап)
    if (integral[i] > 100) integral[i] = 100;
    if (integral[i] < -100) integral[i] = -100;

    // Рассчитываем производную составляющую
    derivative = error - previous_error[i];

    // Сохраняем текущую ошибку для следующей итерации
    previous_error[i] = error;

    // Вычисляем управляющее воздействие (ПИД-закон)
    control_input[i] = coefs[i][0] * error +        // Пропорциональная
                       coefs[i][1] * integral[i] +  // Интегральная
                       coefs[i][2] * derivative;    // Дифференциальная

    // Ограничение выходного сигнала (по необходимости)
    if (control_input[i] > 255) control_input[i] = 255;
    if (control_input[i] < -255) control_input[i] = -255;
  }
}


// ------------- Расчёт угловых скоростей (рад/с) -----------------
float calculateWheelSpeeds(float wheelSpeeds[2]) {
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
