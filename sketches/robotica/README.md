# Robótica con ESP32 y MPU6050

Estos sketches leen el MPU6050 y controlan un robot con motores L298N. Hay versiones por comunicación serial y Bluetooth, y ejemplos para seguir rutas.

- `robot_esp32_mpu6050_serial.ino` y `robot_esp32_mpu6050_serial_v2.ino`: conexión Serial con MATLAB.
- `robot_esp32_mpu6050_bluetooth_comentado.ino`: firmware Bluetooth con comentarios de estudio.
- `robot_esp32_mpu6050_bluetooth_rutas_v1.ino` y `robot_esp32_mpu6050_bluetooth_rutas_v2.ino`: versiones Bluetooth para enviar trayectorias.

Las parejas de controlador MATLAB y firmware se describen en [integraciones-matlab-arduino](https://github.com/MrSirBeta/integraciones-matlab-arduino). Comprueba placa, sensor, motores y canal de comunicación antes de ejecutar.
