# Sensores

Sketches para medir temperatura y distancia y leer sensores inerciales. Cada programa es independiente.

- `monitor_temperatura_lm35_hmi.ino` envía la lectura del LM35 por Serial para la interfaz MATLAB asociada.
- `control_robot_esp32_mma845x_serial.ino` lee el MMA845x y recibe comandos de MATLAB para controlar el robot.
- `medicion_distancia_hcsr04_con_alerta_led.ino` mide distancia con HC-SR04, la envía por Serial y enciende un LED cerca del sensor.

Las parejas MATLAB y Arduino que se usan juntas también están reunidas en [integraciones-matlab-arduino](https://github.com/MrSirBeta/integraciones-matlab-arduino).
