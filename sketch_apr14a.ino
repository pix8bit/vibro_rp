#include <SPI.h>
#include <Adafruit_NeoPixel.h>
#include <SdFat.h>
SdFs sd;
FsFile dataFile;

// Пины SD-карты (SPI0)
#define SD_SCK  2
#define SD_MOSI 3   // DI
#define SD_MISO 4   // DO
#define SD_CS   5

// --- RGB светодиод ---
#define LED_PIN 16
#define NUM_LEDS 1
Adafruit_NeoPixel pixel(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

// --- Пин CS для датчика IIS3DWB (GP13) ---
#define SENSOR_CS_PIN 13

// --- Регистры датчика ---
#define IIS3DWB_WHO_AM_I    0x0F
#define IIS3DWB_CTRL1_XL    0x10
#define IIS3DWB_CTRL6_XL    0x15
#define IIS3DWB_OUTX_L_A    0x28
#define READ_BIT            0x80
#define WRITE_BIT           0x00

const float SENSITIVITY_2G = 0.061;  // mg/LSB для ±2g
float offsetX = 0, offsetY = 0, offsetZ = 0;

// Тайминг теперь в микросекундах
unsigned long startMicros;                // время старта (setup)
unsigned long lastSampleMicros = 0;      // время последнего семпла
const unsigned long sampleIntervalUs = 10000; // 10 мс = 10000 мкс
const unsigned long recordDurationUs = 7000000; // 7 с = 7 000 000 мкс
bool isRecording = false;
unsigned long recordStartUs = 0;         // момент начала записи (мкс)

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 20 && !Serial; i++) delay(100);
  
  startMicros = micros();   // запоминаем время запуска

  pixel.begin();
  pixel.clear();
  pixel.show();

  // Белая вспышка при старте
  pixel.setPixelColor(0, pixel.Color(50, 50, 50));
  pixel.show();
  delay(200);
  pixel.clear();
  pixel.show();

  SPI1.setRX(12);
  SPI1.setTX(11);
  SPI1.setSCK(10);
  pinMode(SENSOR_CS_PIN, OUTPUT);
  digitalWrite(SENSOR_CS_PIN, HIGH);
  SPI1.begin();

  if (readSensorRegister(IIS3DWB_WHO_AM_I) != 0x7B) {
    Serial.println("Ошибка: Датчик не найден!");
    while (1) {
      pixel.setPixelColor(0, pixel.Color(128, 0, 0));
      pixel.show();
      delay(200);
      pixel.clear();
      pixel.show();
      delay(200);
    }
  }

  writeSensorRegister(IIS3DWB_CTRL1_XL, 0xA0);
  writeSensorRegister(IIS3DWB_CTRL6_XL, 0x00);

  // Инициализация SD-карты
  SPI.setRX(SD_MISO);
  SPI.setTX(SD_MOSI);
  SPI.setSCK(SD_SCK);

    delay(500); // Даём время питанию устаканиться

  if (!sd.begin(SdSpiConfig(SD_CS, SHARED_SPI, SD_SCK_MHZ(1), &SPI))) {  // Запуск SD на пониженной скорости: вместо 4 мГц будет 1 мГц 
    // Ошибка – мигаем красным и уходим в бесконечный цикл
    while (1) {
        pixel.setPixelColor(0, pixel.Color(80, 40, 50)); // теперь мигает КОРИЧНЕВЫМ
        pixel.show(); delay(200);
        pixel.clear(); pixel.show(); delay(200);
      }
  }
  Serial.println("SD-карта готова.");

  Serial.println("Калибровка... держите датчик неподвижно.");
  calibrateSensor();
  Serial.println("Калибровка завершена.");

  // Создание файла на SD
  char filename[] = "vibro_log.txt";  // Теперь файл просто с фиксированным временем без RTC
  dataFile.close();
  if (!dataFile.open(filename, O_RDWR | O_CREAT | O_TRUNC)) {
      Serial.println("Не удалось создать файл на SD!");
      while (1) {
          pixel.setPixelColor(0, pixel.Color(138, 43, 226)); // теперь мигает ФИОЛЕТОВЫМ
          pixel.show(); delay(200);
          pixel.clear(); pixel.show(); delay(200);
        }  
  }
  Serial.print("Запись в файл: ");
  Serial.println(filename);

  Serial.println("Начало записи (7 секунд)...");
  isRecording = true;
  recordStartUs = micros();
  lastSampleMicros = recordStartUs;

}

void loop() {
  unsigned long currentMicros = micros();

  // Мигание синим светодиодом (по миллисекундам для простоты)
  static unsigned long lastBlink = 0;
  static bool ledState = false;
  if (millis() - lastBlink >= 1000) {
    lastBlink = millis();
    ledState = !ledState;
    pixel.setPixelColor(0, ledState ? pixel.Color(0, 0, 128) : pixel.Color(0, 0, 0));
    pixel.show();
  }

  if (isRecording) {
    if (currentMicros - recordStartUs >= recordDurationUs) {
      isRecording = false;
      Serial.println("---END---"); // убрал --END-- из самого файла, оставил только в мониторе порта
      dataFile.close(); 
      Serial.println("Файл закрыт.");
      pixel.setPixelColor(0, pixel.Color(50, 250, 50)); // постоянное свечение ЗЕЛЕНЫМ, вместо мигания
      pixel.show();
      while (1) {
        // бесконечный цикл, ничего не делает. процессор можно оставить в покое, но для надёжности пусть крутится
      }
    }

    if (currentMicros - lastSampleMicros >= sampleIntervalUs) {
      lastSampleMicros = currentMicros;

      int16_t rawX = (readSensorRegister(IIS3DWB_OUTX_L_A + 1) << 8) | readSensorRegister(IIS3DWB_OUTX_L_A);
      int16_t rawY = (readSensorRegister(IIS3DWB_OUTX_L_A + 3) << 8) | readSensorRegister(IIS3DWB_OUTX_L_A + 2);
      int16_t rawZ = (readSensorRegister(IIS3DWB_OUTX_L_A + 5) << 8) | readSensorRegister(IIS3DWB_OUTX_L_A + 4);

      float gX = (rawX * SENSITIVITY_2G / 1000.0) - offsetX;
      float gY = (rawY * SENSITIVITY_2G / 1000.0) - offsetY;
      float gZ = (rawZ * SENSITIVITY_2G / 1000.0) - offsetZ;

      // Вычисление времени в новом формате
      unsigned long elapsedUs = currentMicros - startMicros;
      unsigned long h = elapsedUs / 3600000000UL;
      unsigned long rem1 = elapsedUs % 3600000000UL;
      unsigned long m = rem1 / 60000000UL;
      unsigned long rem2 = rem1 % 60000000UL;
      unsigned long s = rem2 / 1000000UL;
      unsigned long rem3 = rem2 % 1000000UL;
      unsigned long ms = rem3 / 1000UL;
      unsigned long us = rem3 % 1000UL;

      char buf[100];
      sprintf(buf, "X: %+5.2f Y: %+5.2f Z: %+5.2f G - %02lu:%02lu:%02lu:%03lu:%03lu",
              gX, gY, gZ, h, m, s, ms, us);
      Serial.println(buf);
      dataFile.println(buf);
      dataFile.flush();   // чтобы данные не терялись при сбое питания
    }
  }
}

// --- Функция калибровки (без изменений) ---
void calibrateSensor() {
  const int n = 200;
  long sumX = 0, sumY = 0, sumZ = 0;
  for (int i = 0; i < n; i++) {
    int16_t rx = (readSensorRegister(IIS3DWB_OUTX_L_A + 1) << 8) | readSensorRegister(IIS3DWB_OUTX_L_A);
    int16_t ry = (readSensorRegister(IIS3DWB_OUTX_L_A + 3) << 8) | readSensorRegister(IIS3DWB_OUTX_L_A + 2);
    int16_t rz = (readSensorRegister(IIS3DWB_OUTX_L_A + 5) << 8) | readSensorRegister(IIS3DWB_OUTX_L_A + 4);
    sumX += rx; sumY += ry; sumZ += rz;
    delay(10);
  }
  float avgX = (float)sumX / n;
  float avgY = (float)sumY / n;
  float avgZ = (float)sumZ / n;
  offsetX = avgX * SENSITIVITY_2G / 1000.0;
  offsetY = avgY * SENSITIVITY_2G / 1000.0;
  offsetZ = avgZ * SENSITIVITY_2G / 1000.0;
  offsetZ -= 1.0;
}

// --- SPI1 хелперы (без изменений) ---
void writeSensorRegister(uint8_t reg, uint8_t value) {
  SPI1.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));
  digitalWrite(SENSOR_CS_PIN, LOW);
  SPI1.transfer(reg & ~READ_BIT);
  SPI1.transfer(value);
  digitalWrite(SENSOR_CS_PIN, HIGH);
  SPI1.endTransaction();
}

uint8_t readSensorRegister(uint8_t reg) {
  SPI1.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));
  digitalWrite(SENSOR_CS_PIN, LOW);
  SPI1.transfer(reg | READ_BIT);
  uint8_t value = SPI1.transfer(0x00);
  digitalWrite(SENSOR_CS_PIN, HIGH);
  SPI1.endTransaction();
  return value;
}
