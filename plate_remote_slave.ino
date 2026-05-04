#include <Arduino.h>
#include <ESP32Servo.h>

// ================= 硬體腳位定義 =================
Servo myServo;
const int servoPin = 26;

Servo esc;
const int escPin = 27;

// ================= 伺服馬達平滑與高速控制變數 =================
int currentAngle = 260;
int targetAngle = 260;    
unsigned long lastServoMoveTime = 0; 

const int servoStepDelay = 15; // 每 15 毫秒更新一次 (約 66Hz 刷新率)
const int servoStepSize = 8;   // 每次更新跨出的度數。數值越大轉越快

// ================= 函道風扇 (ESC) 控制變數 =================
const int MIN_PULSE = 1000;
const int MAX_PULSE = 2000;
int targetThrottle = 1500;
int currentThrottle = MIN_PULSE;
int accelerationStep = 10;
const int accelerationDelay = 50;

enum EscState { LOCKED, UNLOCKING, READY };
EscState escState = LOCKED;
unsigned long unlockStartTime = 0;
unsigned long lastFanMoveTime = 0;
bool isFanRunning = false;

// --- 將 0~270度 映射為微秒---
void writeServoSafe(int angle) {
  // 將 0 ~ 270 映射到 500 ~ 2500 微秒的 PWM 訊號
  int pulse = map(angle, 0, 270, 500, 2500);
  myServo.writeMicroseconds(pulse);
}

// ================= 初始化 =================
void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, 16, 17); 

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  
  // 伺服馬達設定
  myServo.setPeriodHertz(50);
  myServo.attach(servoPin, 500, 2500);
  writeServoSafe(currentAngle); 
  
  // ESC 函道風扇設定
  esc.setPeriodHertz(50);
  esc.attach(escPin, MIN_PULSE, MAX_PULSE);
  esc.writeMicroseconds(MIN_PULSE);

  Serial.println("Slave Ready. Smooth Fast Servo & ESC Fan Mode Active.");
}

void loop() {
  unsigned long currentMillis = millis();

  // --- 1. 處理 Master 傳來的 UART 指令 ---
  if (Serial2.available() > 0) {
    String input = Serial2.readStringUntil('\n');
    input.trim();
    
    if (input.length() > 0) {
      if (input.startsWith("S:")) {
        // 解析伺服馬達角度
        String angleStr = input.substring(2);
        targetAngle = constrain(angleStr.toInt(), 0, 270);
        Serial.printf("Received Servo target: %d degrees\n", targetAngle);
        
      } else if (input.startsWith("F:")) {
        // 解析風扇指令
        char cmd = input.charAt(2);
        
        if (cmd == 'E' && escState == LOCKED) {
          escState = UNLOCKING;
          unlockStartTime = currentMillis;
          esc.writeMicroseconds(MIN_PULSE);
          Serial.println(">>> 收到指令：開始 ESC 解鎖 (請等候 5 秒)...");
          
        } else if (cmd == 'R') {
          if (escState == READY) {
            isFanRunning = true;
            Serial.println(">>> 收到指令：風扇開始轉動 <<<");
          } else {
            Serial.println(">>> 警告：風扇尚未解鎖，請先按 口 鍵 <<<");
          }
          
        } else if (cmd == 'S') {
          isFanRunning = false;
          currentThrottle = MIN_PULSE;
          esc.writeMicroseconds(MIN_PULSE);
          Serial.println(">>> [攔截] 緊急停止！風扇已關閉 <<<");
        }
      }
    }
  }

  // --- 2. 伺服馬達高速且平滑追蹤邏輯 ---
  if (currentAngle != targetAngle) {
    if (currentMillis - lastServoMoveTime >= servoStepDelay) {
      
      // 計算剩餘的誤差
      if (abs(targetAngle - currentAngle) <= servoStepSize) {
        // 如果距離目標小於一步的距離，直接對齊目標 (防止抖動)
        currentAngle = targetAngle;
      } else if (currentAngle < targetAngle) {
        currentAngle += servoStepSize;
      } else {
        currentAngle -= servoStepSize;
      }
      
      // 輸出轉換後的微秒訊號
      writeServoSafe(currentAngle);
      lastServoMoveTime = currentMillis;
    }
  }

  // --- 3. ESC 非阻塞式解鎖邏輯 ---
  if (escState == UNLOCKING) {
    if (currentMillis - unlockStartTime >= 5000) {
      escState = READY;
      Serial.println(">>> ESC 解鎖完成，請按 △ 鍵開始轉動 <<<");
    }
  }

  // --- 4. 函道風扇平滑加速邏輯 ---
  if (isFanRunning && escState == READY) {
    if (currentMillis - lastFanMoveTime >= accelerationDelay) {
      if (currentThrottle < targetThrottle) {
        currentThrottle += accelerationStep;
        if (currentThrottle > targetThrottle) {
          currentThrottle = targetThrottle;
        }
        esc.writeMicroseconds(currentThrottle);
        Serial.printf("風扇加速中... 目前油門: %d\n", currentThrottle);
      }
      lastFanMoveTime = currentMillis;
    }
  }
}