//
// lever arm module - public interface
//
// - the board sits on the dash, not at the car's centre of gravity. when the
//   car turns, pitches or rolls, a point away from the centre gets pushed
//   extra - the outside of a merry-go-round, not the middle
// - this takes that extra push off the accelerometer, so trip and the
//   G-meter see what the centre of the car feels
// - two parts, a = a_sensor - (spin change x r) - (spin x (spin x r)):
//     spin change   how fast the gyro rate is changing, from a smoothed gyro
//     spin          the gyro rate itself, squared through the cross products
// - r is where the sensor sits from the centre of gravity, car axes (X
//   forward, Y left, Z up), in metres; all zero switches it off
// - no HAL and no hardware, runs on the mac
//

#ifndef LEVER_H
#define LEVER_H

// set the sensor's offset from the centre of gravity and clear the filter
void lever_init(float rx_m, float ry_m, float rz_m);

// take the lever arm push off one sample, in place; accel in g and gyro in
// deg/s, both in car axes with the gyro bias already out - straight from
// attitude_get_car_axes. dt is the time since the last sample
void lever_correct(float accel_g[3], const float gyro_dps[3], float dt_s);

// the biggest correction over the last full second, in g - for the CSV
float lever_peak_g(void);

#endif // LEVER_H
