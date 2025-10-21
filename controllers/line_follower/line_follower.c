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

  // PID
  double Kp = 1.0, Ki = 0.0, Kd = 0.2;
  double integral = 0, previous_error = 0;

  printf("=== PID para e-puck ===\n");

  while (wb_robot_step(TIME_STEP) != -1) {
    // Lecturas invertidas (negro -> valor alto)
    double left_val = 1000 - wb_distance_sensor_get_value(ir_left);
    double right_val = 1000 - wb_distance_sensor_get_value(ir_right);

    double error = right_val - left_val;
    integral += error;
    double derivative = error - previous_error;
    previous_error = error;

    double correction = Kp * error + Ki * integral + Kd * derivative;

    double left_speed = BASE_SPEED - correction;
    double right_speed = BASE_SPEED + correction;

    // Saturar velocidades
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
