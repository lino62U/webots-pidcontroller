# 🚗 Controlador PID para Seguimiento de Línea en Webots

Este proyecto implementa un **controlador PID (Proporcional–Integral–Derivativo)** en el entorno de simulación **Webots**, utilizando el robot **Pioneer 3-DX** y **e-puck**.  
El objetivo es lograr que el robot siga una **línea negra** sobre un fondo claro mediante **sensores infrarrojos (IR)** orientados hacia el suelo.

---

## 🧭 Descripción General

El proyecto forma parte del curso de **Ciberseguridad y Control de Robots** en la **Universidad Nacional de San Agustín de Arequipa**.  
El robot fue programado en **lenguaje C**, dentro del entorno de desarrollo de Webots, utilizando las API nativas de control de motores y sensores.

El trabajo incluye:

- Configuración de sensores infrarrojos para detección de línea.  
- Implementación de un **controlador PID** para control diferencial de motores.  
- Pruebas en dos tipos de pistas:  
  - Una pista importada en formato `.proto` (predefinida).  
  - Una pista personalizada diseñada en **Tinkercad**.  
- Análisis del comportamiento del robot frente a curvas, errores y oscilaciones.  

---

## 🎯 Objetivos

### Objetivo General
Implementar un sistema de seguimiento de línea para el robot **Pioneer 3-DX / e-puck** mediante un **controlador PID programado en C** dentro de Webots.

### Objetivos Específicos
- Configurar sensores infrarrojos para la detección del contraste de la línea.  
- Implementar el cálculo del error y la corrección del PID.  
- Ajustar los parámetros `Kp`, `Ki`, `Kd` para una respuesta estable.  
- Evaluar el rendimiento del sistema en diferentes tipos de pistas.  

---

## ⚙️ Metodología

1. **Selección del robot:** se utilizó el modelo **Pioneer 3-DX** o **e-puck** por su compatibilidad con sensores de distancia y facilidad de control.  
2. **Instalación de sensores IR:** se añadieron dos sensores (`left` y `right`) orientados hacia el suelo, ubicados simétricamente respecto al eje del robot.  
3. **Diseño de pistas:**  
   - Pista predefinida `.proto` importada en Webots.  
   - Pista personalizada exportada desde **Tinkercad** con curvas y rectas.  
4. **Implementación del controlador PID:**  
   El controlador calcula el error entre los sensores, acumula el error integral y calcula la derivada temporal para obtener la corrección de velocidad:  

   \[
   u(t) = K_p e(t) + K_i \int e(t) dt + K_d \frac{de(t)}{dt}
   \]

5. **Simulación y ajuste:** se realizaron pruebas con diferentes combinaciones de parámetros PID hasta obtener un seguimiento estable sin oscilaciones.

---

## 💻 Código Fuente (C)

```c
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <stdio.h>

#define TIME_STEP 64
#define MAX_SPEED 6.28
#define BASE_SPEED (MAX_SPEED * 0.4)

int main() {
  wb_robot_init();

  // Motores
  WbDeviceTag left_motor = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  // Sensores IR hacia el suelo
  WbDeviceTag ir_left = wb_robot_get_device("left");
  WbDeviceTag ir_right = wb_robot_get_device("right");
  wb_distance_sensor_enable(ir_left, TIME_STEP);
  wb_distance_sensor_enable(ir_right, TIME_STEP);

  // Parámetros PID
  double Kp = 1.0, Ki = 0.0, Kd = 0.2;
  double integral = 0, previous_error = 0;

  printf("=== PID para e-puck ===\n");

  while (wb_robot_step(TIME_STEP) != -1) {
    double left_val = 1000 - wb_distance_sensor_get_value(ir_left);
    double right_val = 1000 - wb_distance_sensor_get_value(ir_right);

    double error = right_val - left_val;
    integral += error;
    double derivative = error - previous_error;
    previous_error = error;

    double correction = Kp * error + Ki * integral + Kd * derivative;

    double left_speed = BASE_SPEED - correction;
    double right_speed = BASE_SPEED + correction;

    // Limitar velocidades
    if (left_speed > MAX_SPEED) left_speed = MAX_SPEED;
    if (right_speed > MAX_SPEED) right_speed = MAX_SPEED;
    if (left_speed < -MAX_SPEED) left_speed = -MAX_SPEED;
    if (right_speed < -MAX_SPEED) right_speed = -MAX_SPEED;

    wb_motor_set_velocity(left_motor, left_speed);
    wb_motor_set_velocity(right_motor, right_speed);

    printf("IR Left: %.2f | IR Right: %.2f | Err: %.2f | Corr: %.2f\n",
           left_val, right_val, error, correction);
  }

  wb_robot_cleanup();
  return 0;
}
