# touritusinsi
倒立振子

## 機体の構成
モーター
385 x2(12V)
---
モータードライバー
cytron MD10A rev2.0
---
マイコン
ESP32
---
IMU
MPU6500(i²c)

## プログラムの仕様
setup:シリアル、モーター、pid,madgwick、IMUの初期化
loop: IMUから生データを物理量に変換して、Madgwickフィルタに渡して姿勢推定、その結果の角度をもとにPIDして出力をモーターに流す
