# Comunicación serial y MATLAB

Sketches para intercambiar comandos, valores PWM, datos de motores y texto con MATLAB o Bluetooth. Cada `.ino` es independiente.

- `control_pwm_arduino_serial.ino` recibe de MATLAB el valor PWM y lo aplica al pin 9.
- `control_salida_digital_serial_esp32.ino` recibe comandos de activación por Serial.
- `control_giro_velocidad_motor_dc_serial.ino` controla el giro y velocidad de un motor DC desde MATLAB.
- `recepcion_serial_pantalla_lcd_i2c.ino` muestra en la LCD texto recibido por Serial.
- `control_carro_esp32_bluetooth_comandos_velocidad.ino` recibe por Bluetooth dirección y velocidad para dos motores.
- `control_led_esp32_bluetooth_comandos_texto.ino` conmuta una salida mediante comandos Bluetooth.
- `puente_serial_bluetooth_esp32.ino` reenvía datos entre Serial y Bluetooth.

Las parejas Arduino–MATLAB están descritas en [integraciones-matlab-arduino](https://github.com/MrSirBeta/integraciones-matlab-arduino).
