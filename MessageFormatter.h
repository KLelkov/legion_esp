#ifndef MESSAGE_FORMATTER_H // Защита от повторного включения заголовочного файла
#define MESSAGE_FORMATTER_H

#include <Arduino.h> // Подключение базовой Arduino библиотеки

// Функция для создания строки сообщения из четырех чисел
// Параметры:
//   a, b, c, d - целые числа для объединения в строку
// Возвращает:
//   Строку вида "a b c d\n" (числа разделены пробелами, в конце перевод строки)
String createMessage(float a, float b) {
  return String(a) + " " + String(b) + "\n";
}

// Функция для разбора полученного сообщения
// Параметры:
//   msg - строка с сообщением для разбора
//   num1, num2 - ссылки на переменные для сохранения распарсенных чисел
// Возвращает:
//   true - если разбор прошел успешно
//   false - если сообщение имеет неверный формат
bool parseReceivedMessage(const String &msg, int &num1, int &num2) {
  String trimmed = msg; // Создаем копию строки
  trimmed.trim(); // Удаляем пробелы в начале и конце строки
  
  // Ищем позицию разделителя (пробела) между числами
  int spaceIndex = trimmed.indexOf(' ');
  if (spaceIndex == -1) { // Если разделитель не найден
    return false; // Сообщение имеет неверный формат
  }

  // Выделяем подстроки с числами
  String strNum1 = trimmed.substring(0, spaceIndex); // Первое число
  String strNum2 = trimmed.substring(spaceIndex + 1); // Второе число

  // Преобразуем строки в целые числа
  num1 = strNum1.toInt();
  num2 = strNum2.toInt();
  
  return true; // Успешный разбор сообщения
  }

#endif // MESSAGE_FORMATTER_H // Конец защиты от повторного включения
