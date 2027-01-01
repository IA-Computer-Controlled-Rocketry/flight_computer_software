# Bench checklist

The flight code has only been tested on a PC. Work through this in order when parts arrive.
Do everything here with **no motor and no pyro charges** anywhere near the board.

## Do not fly until

- [ ] The controls team's orientation code is in `estimate_tilt()` in `PID.c`. Until then tilt is
      always 0 and the servos only react to rotation, so the rocket **cannot** hold itself upright.
- [ ] The PID gains are retuned. The current ones came from a simulation of a 1.2 kg, 20 N rocket.
- [ ] Every box below is ticked.

## 1. Board setup

- [ ] Open `flight_computer_software.ioc` in CubeMX. It was edited by hand, so check that it opens without
      warnings and matches the pins below, then generate code and check that `git diff` shows nothing surprising.
- [ ] Build in STM32CubeIDE, Debug and Release.

| Pin | Use |
| :-- | :-- |
| PA2 / PA3 | radio UART: TX to Heltec GPIO47, RX to Heltec GPIO48 |
| PA4, PA5, PA6, PA7 | flash CS, SCK, MISO, MOSI |
| PB0 / PB1 | X servo / Y servo |
| PB5 | gimbal release servo (reserved, not running yet) |
| PB6 / PB7 | I2C SCL / SDA for the IMU and barometer |
| PC0 | status LED |
| PC5 / PC6 | IMU INT1 / INT2 (inputs, not used by the code yet) |
| PC7 | barometer INT (input, not used by the code yet) |

## 2. First power-up

- [ ] Status LED: slow blink means the IMU, barometer and flash are all working. Fast blink means one failed.
      The laptop program shows which one.
- [ ] No blink at all: the 8 MHz crystal may not be starting.

## 3. Sensors

- [ ] Rocket pointing nose up and still: Z acceleration reads about +1 g, X and Y about 0.
      If not, fix the `IMU_...` settings in `Sensors.h`.
- [ ] Gyro zero: power up with the rocket **still** for the first second, every gyro value then reads within about
      0.5 deg/s of 0. Power up while moving it: it starts anyway, just without the zero.
- [ ] Turn the rocket about each axis by hand: the matching gyro value moves, and its sign follows the right-hand rule.
- [ ] Altitude reads about 0 m, and goes up by about 2 to 3 m one floor up. Do this soon after power-up,
      because the pad altitude slowly re-zeroes in PAD_IDLE.
- [ ] The electronics bay has vent holes. A sealed bay hides altitude changes from the barometer.

## 4. Servos (horns off first)

- [ ] Both servos sit at centre in PAD_IDLE. Fit the horns so the motor points straight.
- [ ] Measure how far the gimbal moves per servo degree and set `SERVO_X_DEG_PER_GIMBAL_DEG` and `SERVO_Y_...`.
- [ ] Check that the gimbal cannot hit the body tube at 5 degrees.
- [ ] Check the steering direction on both axes. While steering, the motor must swing so its thrust pushes
      the rocket **back** against the rotation. If it is backwards, flip `SERVO_X_DIRECTION` or `SERVO_Y_DIRECTION`.
      The servos only steer in POWERED_ASCENT, so lower `LAUNCH_ACCEL_G` in `main.c` for this test and **put it back**.

## 5. Radio and arming

- [ ] Antennas on both Heltecs **before** power.
- [ ] Telemetry arrives at about 20 packets a second with few lost.
- [ ] The rocket always powers up DISARMED.
- [ ] Arm, then disarm. The laptop only shows ARMED after the rocket confirms.
- [ ] Unplug the rocket: the laptop shows CONNECTION LOST and UNKNOWN within about a second.
- [ ] Range test outdoors, farther than the rocket will ever fly.

## 6. Logging

- [ ] Shake test: a false launch starts logging, then returns to PAD_IDLE about 3 seconds after the rocket
      stands still and upright again.
- [ ] Unplug and replug the IMU and the barometer while running: both must come back by themselves.
- [ ] The flash is **never erased automatically** and holds about 45 minutes of logging. Logging stops 5 minutes
      after launch. There is no download tool in this version (the USB one is on the `flight-full` branch), so
      do not erase the chip until the log has been read some other way.
- [ ] Time one pass of the main loop with a scope or logic analyzer. It must stay under 10 ms.

## 7. On the pad

- [ ] The laptop shows PAD_IDLE and every sensor OK. After a bump it takes about 3 seconds to get back to
      PAD_IDLE. If it does not, power cycle the rocket.
