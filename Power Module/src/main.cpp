#include<var.h>
#include <Arduino.h>
#include <i2c_driver.h>
#include <i2c_driver_wire.h>
#include <Adafruit_NeoPixel.h>
#include <OneWire.h>
#include <DallasTemperature.h>

//Always keep the led in odd nos
//pixels.setPixelColor(pStart, pixels.Color(255, 165, 0)); Yellow
//TODO: Impoerment Temoerature Sensor and Update the Boards!!!

#define SENSOR1_PIN 10 //Motor_L temperature sensor
#define SENSOR2_PIN 11 //Motor_R temperature sensor
#define SENSOR3_PIN 12 //Drive_Temperatur Sensor.

#define LED_BRIGHTNESS 250 //NeoPixel brightness 0-255

int SLAVE_ADDRESS = 0x71;

OneWire oneWire1(SENSOR1_PIN);
OneWire oneWire2(SENSOR2_PIN);
OneWire oneWire3(SENSOR3_PIN);

DallasTemperature sensor1(&oneWire1);
DallasTemperature sensor2(&oneWire2);
//DallasTemperature sensor3(&oneWire3);

//Relay Control Pin
int pin_1 = 3; //Cooling
int pin_2 = 2; // BackLight
int pin_3 = 4; //FrontLight, toggled with I2C 'b'

int statusPin_1 = false;
int statusPin_2 = false;
int statusPin_3 = false;

int backLedPin = 7; //BACK Pin 1 -> 8 //BACK Pin 2 -> 7
int maxbackLedPix = 23; //Change as per led NO.

int data = -1;
int preData = -1;

bool printAlter = false; //Handle Print Variable
bool startAlter = true;
int pStart = 0;
int pEnd = maxbackLedPix - 1;
int pTurn = 0;

//Time Variable
float timeConstant = 50; //MilliSecond 100 | 10 ONLY -> Function-> handletime
float startTime, elaspedTime = 0, currentTime;

float timeConstant_S = 300; //MilliSecond 100 | 10 ONLY -> Function-> handletime
float startTime_S, elaspedTime_S = 0, currentTime_S;

Adafruit_NeoPixel pixels(maxbackLedPix, backLedPin, NEO_GRB + NEO_KHZ800);

unsigned long lastTempRequest = 0;
bool tempRequested = false;

// Temperature function declaration
void handleTemperature(unsigned long currentMillis);


void setup() {

  //Serial and Wire Begin
  Serial.begin(115200);
  Wire.begin(SLAVE_ADDRESS);

  //Initialise Pin
  pinMode(pin_1,OUTPUT);
  pinMode(pin_2,OUTPUT);
  pinMode(pin_3,OUTPUT);

  //Time Setup
  startTime = millis();
  startTime_S = millis();

  //Temperature sensor initiallization
  sensor1.begin();
  sensor2.begin();
 // sensor3.begin();
 sensor1.setResolution(9);
 sensor2.setResolution(9);

  sensor1.setWaitForConversion(false);
  sensor2.setWaitForConversion(false);

  //Start Pixel
  pixels.begin();
  pixels.setBrightness(LED_BRIGHTNESS);
  pixels.clear();

  delay(1000);
  statusPin_1 =  handlePin(statusPin_1, pin_1);
  delay(1000);
  statusPin_2 =  handlePin(statusPin_2, pin_2);
  //delay(1000);
 // statusPin_3 =  handlePin(statusPin_3, pin_3);
}

unsigned long lastTempRead = 0;
float MotorL_temp = 0, MotorR_temp = 0;
unsigned long lastRequestTime = 0;
bool tempConversionRequested = false;

void loop() {
   unsigned long currentMillis = millis();
   handleTemperature(currentMillis);

  //Handle  Time
  currentTime = millis();
  elaspedTime = currentTime - startTime;

  currentTime_S = millis();
  elaspedTime_S = currentTime_S - startTime_S;

  Wire.onReceive(receiveEvent);

  // Reset animation state on command change
  if(data != preData) {
   preData = data;
   pStart = 0;
   pEnd = maxbackLedPix - 1;
   pTurn = 0;
  }

  // Serial parser: accumulates digits, commits on newline. Single-letter specials (m/z/p/b) act immediately.
  if (Serial.available()) {
      static char serBuf[8];
      static int  serIdx = 0;
      int _data = Serial.read();
      if(_data == 'm') {
         Serial.print(getTeensySerial());
         Serial.print(" | ");
         Serial.println("Power Module");
         data = 0;
         serIdx = 0;
      } else if(_data == 'z') {
         Serial.print(MotorL_temp);
         Serial.print(" | ");
         Serial.println(MotorR_temp);
         data = 0;
         serIdx = 0;
      } else if(_data == 'p') {
         printAlter = !printAlter;
      } else if(_data == 'b') {
         //statusPin_3 = handlePin(statusPin_3, pin_3);
      } else if(_data >= '0' && _data <= '9') {
         if(serIdx < (int)sizeof(serBuf) - 1) serBuf[serIdx++] = (char)_data;
      } else if(_data == '\n' || _data == '\r') {
         if(serIdx > 0) {
            serBuf[serIdx] = '\0';
            data = atoi(serBuf);
            serIdx = 0;
         }
      }
   }

   if(data == 1 || (data >= 120 && data <= 130)) {
      pixels.clear();
      for(int i = 0; i <= maxbackLedPix - 1;  i++) {
         pixels.setPixelColor(i, pixels.Color(120, 0, 0));
      }
      pixels.show();
   } else if(data == 2 || (data >= 220 && data <= 230)) {
      pixels.clear();
      for(int i = 0; i <= maxbackLedPix - 1;  i++) {
         pixels.setPixelColor(i, pixels.Color(255, 0, 0));
      }
      pixels.show();
   } else if(data == 0 && elaspedTime_S > 100) {
      startTime_S = currentTime_S;
      handlePixel();
      if(startAlter == true) {
         pixels.setPixelColor(pStart, pixels.Color(0, 255, 0)); //Shivashish Code:
         pixels.setPixelColor(pEnd, pixels.Color(0, 255, 0)); //Shivashish Code:
         pixels.show();
         pixels.clear();
         pStart++;
         pEnd--;
      } else {
         pixels.setPixelColor(pStart, pixels.Color(0, 255, 0));
         pixels.setPixelColor(pEnd, pixels.Color(0, 255, 0));
         pixels.show();
         pixels.clear();
         pStart--;
         pEnd++;
      }
   } else if(data >= 21 && data <= 30 && elaspedTime_S > 75) {
      startTime_S = currentTime_S;
      handleTurnPixel();
      if(startAlter == true) {
         pixels.setPixelColor(pStart, pixels.Color(255, 200, 0)); //Shivashish Code:
         pixels.show();
         //pixels.clear();
         pStart++;
      } else {
         pStart = 0;
         pixels.clear();
      }
   } else if(data >= 11 && data <= 20 && elaspedTime_S > 75) {
      startTime_S = currentTime_S;
      handleTurnPixel();
      if(startAlter == true) {
        pStart = maxbackLedPix - 1;
        pixels.clear();
      } else {
         pixels.setPixelColor(pStart, pixels.Color(255, 200, 0)); //Shivashish Code:
         pixels.show();
         //pixels.clear();
         pStart--;
      }
   } else {
      if(elaspedTime_S > 200) {
         startTime_S = currentTime_S;
         handlePixel();
         if(startAlter == true) {
            pixels.setPixelColor(pStart, pixels.Color(242, 50, 0)); //Shivashish Code:
            pixels.setPixelColor(pEnd, pixels.Color(242, 50, 0)); //Shivashish Code:
            pixels.show();
            pStart++;
            pEnd--;
         } else {
            pixels.setPixelColor(pStart, pixels.Color(0, 0, 0));
            pixels.setPixelColor(pEnd, pixels.Color(0, 0, 0));
            pixels.show();
            pStart--;
            pEnd++;
         }
      }
   }

   if (elaspedTime > timeConstant) {
      startTime = currentTime;
      if(printAlter == true) {
      Serial.print(data);
      Serial.print(" | ");
      Serial.print(statusPin_1);
      Serial.print(" | ");
      Serial.print(statusPin_2);
      Serial.print(" | ");
      Serial.print(statusPin_3);
      Serial.print(" | ");
      Serial.print(pStart);
      Serial.print(" | ");
      Serial.println(pEnd);
      }
   }
}



void handleTemperature(unsigned long currentMillis) {
  const unsigned long TEMP_INTERVAL = 1000;  // 1 second
  const unsigned long CONVERSION_DELAY = 100; // 94 ms for 9-bit

  if (!tempRequested && (currentMillis - lastTempRequest >= TEMP_INTERVAL)) {
    // Start conversion
    sensor1.requestTemperatures();
    sensor2.requestTemperatures();
    tempRequested = true;
    lastTempRequest = currentMillis;
  }

  // After 100 ms, read temperatures
  if (tempRequested && (currentMillis - lastTempRequest >= CONVERSION_DELAY)) {
    MotorL_temp = sensor1.getTempCByIndex(0);
    MotorR_temp = sensor2.getTempCByIndex(0);
    tempRequested = false;
  }
}
