#include <Arduino.h>
#include "cytron_dcmd.hpp"

#include <MadgwickAHRS.h>

#include <Wire.h>
#define MPU_ADDR 0x68



//MPU6500レジスタ直読み

//書き込み関数

void RegWrite(uint8_t addr, uint8_t data){
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(addr);
  Wire.write(data);
  Wire.endTransmission();
}

//読み取り関数

byte RegRead(uint8_t addr, uint8_t readDataLength){
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(addr);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, readDataLength, true);

  if(Wire.available() == readDataLength) return Wire.read();

  return 0xFF;
}

void beginMPU(int SCL_PIN, int SDA_PIN){
  Wire.begin(SDA_PIN, SCL_PIN);

  Wire.beginTransmission(MPU_ADDR);
  // WHO_AM_I レジスタ
  Wire.write(0x75);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 1, true);

  if (Wire.available()) {
    byte c = Wire.read();
    Serial.print("WHO_AM_I = 0x");
    Serial.println(c, HEX);
  } else {
    Serial.println("Failed to read WHO_AM_I");
  }

  RegWrite(0x6B, 0x00);
}

void setRange(){
  RegWrite(0x1B, 0x08);
  RegWrite(0x1c, 0x00);

  RegWrite(0x1A, 0x05);
  RegWrite(0x1D, 0x05);
}

const float TEMP_SENS = 333.87f; // LSB/°C (データシートより)

float ax, ay, az, gx, gy, gz;

void readData(){

  //加速度と角速度は上位1バイトと下位1バイトを併せて16ビットの数値として扱う

  int16_t temp, rax, ray, raz, rgx, rgy, rgz;

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x3B);  // デバイス内部の読み出し開始レジスタ番地を指定
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true);

  if (Wire.available() != 14) return;

  rax = (Wire.read() << 8) | Wire.read();
  ray = (Wire.read() << 8) | Wire.read();
  raz = (Wire.read() << 8) | Wire.read();

  temp = (Wire.read() << 8) | Wire.read();
  temp = (temp / TEMP_SENS) + 21.0f; // データシートより

  rgx = (Wire.read() << 8) | Wire.read(); // GYRO_XOUT_H, GYRO_XOUT_L
  rgy = (Wire.read() << 8) | Wire.read(); // GYRO_YOUT_H, GYRO_YOUT_L
  rgz = (Wire.read() << 8) | Wire.read(); // GYRO_ZOUT_H, GYRO_ZOUT_L

  ax = rax / 16384.0f;
  ay = ray / 16384.0f;
  az = raz / 16384.0f;

  gx = rgx / 65.5f;
  gy = rgy / 65.5f;
  gz = rgz / 65.5f;

  /*
  Serial.print("  AX : "); Serial.print(ax);
  Serial.print("  AY : "); Serial.print(ay);
  Serial.print("  AZ : "); Serial.print(az);

  Serial.print(" TEMP : "); Serial.print(temp);

  Serial.print("  GX : "); Serial.print(gx);
  Serial.print("  GY : "); Serial.print(gy);
  Serial.print("  GZ : "); Serial.println(gz);
  */

}


class Pid {
  public:
  Pid(double Kp, double Ki, double Kd) {
    this->Kp = Kp;      
    this->Ki = Ki;
    this->Kd = Kd;
    this->target       = 0;
    this->currentValue = 0;
    this->error        = 0;
    this->prevError    = 0;
    this->integral     = 0;
    this->derivative   = 0;
    this->output       = 0;
  }
  void setTarget(double target) {
    this->target = target;
  }
  //dt[ms]
  void update(double currentValue, double dt) {
    this->error = this->target - currentValue;
    this->integral += this->error * dt / 1000;
    this->derivative = (this->error - this->prevError) / dt * 1000;
    this->output  = this->Kp * this->error 
                  + this->Ki * this->integral 
                  + this->Kd * this->derivative;
    this->prevError = this->error; 
  }
  double getOutput() {
    return this->output;
  }
  private:
  double Kp, Ki, Kd;       // ゲイン
  double target;           // 目標値
  double currentValue;     // 実際の値
  double error;            // 偏差
  double prevError;        // 前回の偏差
  double integral;         // 積分項
  double derivative;       // 微分項
  double output;           // 出力
};


//Pid pid(5, 4, 0.1);

Pid pid(5, 4, 0.1);


CytronDCMD L(16,4,0);
CytronDCMD R(17, 5, 1);

Madgwick mad;


uint32_t urhz = 100;
uint32_t uri = 1000000 / urhz;
uint32_t lastU = 0;

float pitchE=0, rollE=0;

void setup() {
  Serial.begin(115200);
  mad.begin(100);

  L.begin();
  R.begin();
  
  lastU = micros();
  pid.setTarget(0);

  beginMPU(22, 23);
  setRange();

  delay(100);

  
  //初期化時の状態を0度として設定
  Serial.println("キャリブレーション中...動かさないでください");
  for(int i=0;i<100;i++){
    readData();
    mad.updateIMU(gx, gy, gz, ax, ay, az);
    delay(10);
  }
  pitchE = -mad.getPitch();
  rollE = -mad.getRoll();
  Serial.println("キャリブレーション完了！");
  
}

float roll, pitch;

void loop() {
  uint32_t now = micros();

  if (now - lastU >= uri) {
    lastU += uri;

    readData();

    mad.updateIMU(gx, gy, gz, ax, ay, az);

    roll = mad.getRoll()+rollE;
    pitch = mad.getPitch()+pitchE;

    Serial.println(pitch);
    //Serial.printf("%d : %d\n", pitch, roll);

    pid.update(pitch, uri/1000.0);

    
    float pwm = pid.getOutput();

    if (pwm > 100) pwm = 100;
    if (pwm < -100) pwm = -100;

    L.run(pwm);
    R.run(-pwm);

    //Serial.println(pid.getOutput());
  }
}
