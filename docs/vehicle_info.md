# vehicle info

everything the firmware knows about the car. it all lives in one file,
App/fusion/vehicle_axes.h, so moving to a different car is that file and a
rebuild. nothing else in App/ has a car-specific number in it.

  axis map       which sensor axis points which way in the car
  calibration    what the board reads at rest, measured
  car specs      wheelbase, track, cog height - data sheet or estimate
  sensor place   where the board sits in the car
  temperature    how much warmer the BME680 runs than the air


## the axis map

the firmware works in car axes: X forward, Y left, Z up (ISO 8855, what the car
industry uses). the LSM6DSO has its own X/Y/Z, fixed by how the chip sits on
the board. the map says which sensor number goes where and whether it needs a
minus. no maths.

how i filled it in, board flat on the table, forward = the edge opposite USB-C:

  flat board       sensor Z reads -0.990. an accelerometer reads +1 g on the
                   axis pointing UP, so sensor +Z points at the table
  front edge up    sensor X goes to +0.71, so sensor +X points forward
  right edge down  sensor Y goes to -0.61, so sensor +Y points right, and car
                   Y is left

so:

  car X = + sensor X
  car Y = - sensor Y
  car Z = - sensor Z

why two flips: the IMU is on the underside of the board. turn a board over
front-to-front and up becomes down and left becomes right, forward stays.
flipping only one axis would be a mirror, which no real rotation can do. quick
check: multiply the three signs, (+1)(-1)(-1) = +1 is a rotation, -1 is a
mistake.

that is the board as made. the KiCad files now have the IMU on the top side. a
board built from them needs:

  car X = - sensor X
  car Y = - sensor Y
  car Z = + sensor Z


## checking it

the three real readings, run back through vehicle_map() on the mac:

  flat              car +0.000 +0.005 +0.990    pitch  +0.0   roll  +0.3
  nose up           car +0.710 +0.050 +0.680    pitch +46.2   roll  +4.2
  right side down   car -0.027 +0.610 +0.780    pitch  -1.6   roll +38.0

pitch + is nose up, roll + is right side down, so all good. forget the Y minus
and roll reads -38, and the display leans the wrong way while everything still
looks fine.

the map only does quarter turns and flips. the angle the board is mounted at is
not in here, it is in the rest reading below.


## the calibration

two numbers, both taken with the board still, both after the axis map.

VEHICLE_REST_ACCEL_X/Y/Z - the accelerometer at rest. the firmware turns it
into the rotation that cancels the mount's tilt. measured once and stored, not
redone at every boot: the ignition may come on while parked on a hill, and that
hill would be "level" for the whole drive.

VEHICLE_GYRO_BIAS_X/Y/Z - what the gyro reads standing still, in deg/s. it does
not care how the board sits, so the bench value is the real one everywhere.

there are two rest sets, one active and one in a comment, swapped by hand:

  flat   for the table
  car    for the dash - this one is in now

check which one is in before a drive. with the wrong one the board reads 43 deg
off or more.


## the flat set, 3 oct

board in the printed tray on a wooden table, ~18 min warm, three runs of 500
samples:

  rest accel   +0.01448   -0.01117   +0.99091  g
  gyro bias    +0.4460    -0.5069    +0.1804   dps

runs agreed to 0.0001 g and 0.004 dps.

an earlier try with the bare board gave about 1 deg of error in the tray. two
reasons: the board had been resting on its solder tails, not flat, and the gyro
bias was a bit off. a wrong bias leaves bias x tau as a standing error, so
0.16 dps x 2 s = 0.33 deg.

checked against a ruler, asin(h/L): pitch 12.22 against 12.18, roll 8.09 against
7.80, and the ruler itself is good to 0.30.


## things that bit

- calibrate on something hard. 0.87 deg of tilt on a mouse pad, 0.43 on wood,
  same board
- warm-up is long. i guessed five minutes, it still drifted at twenty
- gyro X never really settles, +0.42 cold to +0.61 warm. worth about 0.4 deg of
  roll. the car's own temperature swing does 0.8, so i stopped there


## calibrating in the car

1. board fixed in its place, front edge (opposite USB-C) forward and square to
   the car. a tilt is fine, a turn to the left or right is not - gravity looks
   the same after a turn, so the calibration can't see it
2. car on level ground, engine off, nobody moving in it
3. BENCH_CAL 1 in bench_cal.h, flash, laptop on the usb console
4. wait 5 min, take the last 2-3 calibration blocks
5. average the three VEHICLE_REST_ACCEL numbers into vehicle_axes.h. ignore the
   gyro numbers it prints, the bench ones stay
6. BENCH_CAL back to 0, flash

ground not level: do it, turn the car round on the same spot, do it again,
average the two. the slope flips sign, the mount does not.

this build freezes for ~5 s every 20 s while it averages, and gps bytes get
lost. normal, ignore its record.


## the car set, 4 oct

on the dash, slight slope, both ways round on the same spot:

  front up the slope   +0.71401  +0.02540  +0.69531   pitch 45.74  roll 2.09
  turned round         +0.65235  +0.03786  +0.75008   pitch 40.98  roll 2.89
  average              +0.68318  +0.03163  +0.72270   pitch 43.36  roll 2.51

so the mount was 43.4 deg nose up, 2.5 deg roll, and the slope 2.4 deg.

nov: the case sits somewhere else now, about 53 deg nose up. nudged the numbers
from what it read standing still, not a real calibration:

  in use now           +0.79427  +0.02567  +0.59875

it is still only held on with double-sided tape, and it moves. standing still it
reads anywhere from 3 to 13 deg depending on the day. no point calibrating again
until there is a rigid mount.


## the temperature offset

VEHICLE_TEMP_OFFSET_C, 2.0. the gas heater, the MCU, the LDO and the panel all
warm the BME680, so it reads high, and the humidity reads low because it is
measured against that warmer air.

13 oct, balcony, open tray:

  board      18.0 C   53.6 %RH   dew point ~8.5 C
  outside    14 C     70 %RH     dew point ~8 C   (weather service)

the dew points agree, so the water in the air is right and only the temperature
is off, by 4. BSEC takes it off and works the humidity out again. with the case
closed 4 was too much, so it is 2 since nov. depends on the case, not the car.


## the car specs

an audi a4 b6 avant 1.8T 190hp quattro, 2004, 6-speed manual. off its own data
sheet:

  track              1528 mm front, 1526 mm rear    averaged, 1.527 m
  wheelbase          2650 mm
  turning circle     11.1 m                         so the radius is 5.55 m
  length             4548 mm
  width              1772 mm
  height             1428 mm
  kerb weight        1530 kg                        1650 with two people

two numbers no data sheet prints, both estimates:

  cog height         0.53 m   typical for a low car, an SUV is nearer 0.65
  cog to rear axle   1.54 m   about 58% of the weight is on the front axle,
                              so 0.58 x 2.65

track, wheelbase, turning radius and the two cog numbers are used in the maths.
mass and the outside dimensions are only there for reference.


## how much sideways before it tips

  rollover limit = track / (2 x cog height)
                 = 1.527 / (2 x 0.53)
                 = 1.44 g

a normal car is near 1.4, a tall SUV near 1.1, lower tips sooner. it ignores the
suspension leaning and assumes the tyres grip that hard, which they mostly
don't. something to compare cornering against, not a prediction. in the record,
worst_lateral_load_fraction 1.0 would be right at it.

the same thing as angles, standing still:

  side slope   atan(1.44)          = 55 deg
  climb        atan(1.54 / 0.53)   = 71 deg    not used by anything yet


## the turn rate sanity check

the gyro's turn rate gets capped at what the car can physically do, so one bad
sample can't throw the pitch and roll off. two limits, the tighter one wins:

  steering limit   speed / turning radius       slow: the wheels only turn so far
  tipping limit    rollover g x 9.81 / speed    fast: harder than this is a roof

   10 km/h    steering  28.7 dps    tipping  291.4 dps    ->   28.7
   50 km/h    steering 143.4 dps    tipping   58.3 dps    ->   58.3
  100 km/h    steering 286.8 dps    tipping   29.1 dps    ->   29.1

they cross at about 32 km/h.


## the lever arm

the board is on the dash, not at the centre of gravity. when the car pitches or
turns, the dash swings around the centre and feels extra push the car itself
does not. roughly:

  turning steadily   turn rate squared x distance
                     30 dps at 0.7 m         ->  0.02 g
  pitching           how fast the rate changes x distance
                     100 dps per s at 0.86 m ->  0.15 g

since nov lever.c takes it off before the g numbers. the second one needs the
gyro differentiated, which makes noise much bigger, so the gyro is smoothed
first.

it needs to know where the board is, from the centre of gravity:

  VEHICLE_SENSOR_X_M   0.7    forward
  VEHICLE_SENSOR_Y_M   0.0    left
  VEHICLE_SENSOR_Z_M   0.5    up

these are guesses until i measure them: how far the board is behind the front
axle, how far off the middle, how high above the road. all three 0 switches it
off.

the catch: it believes every rotation is the whole car. when the case wobbles on
its tape it sees a very fast rotation and takes off a push that never happened.
the g peaks went from about 0.3 to over 1 on some drives, while the gps speed
said 0.3. another reason for a rigid mount.
