Core Algorithm Code Map
=======================

This is a quick map of ODrive firmware's core control/estimation algorithm code.
It intentionally excludes board bring-up, protocol plumbing, and static configuration fields.

1) Cascaded Position/Velocity/Torque Controller
-----------------------------------------------
- File: ``Firmware/MotorControl/controller.cpp``
- Key algorithmic entrypoint: ``Controller::update()``
- Includes:

  - input shaping/ramping and 2nd-order input filter (``INPUT_MODE_POS_FILTER``)
  - trap trajectory tracking handoff (``INPUT_MODE_TRAP_TRAJ``)
  - position loop -> velocity target generation
  - velocity PI loop + anti-windup
  - gain scheduling, torque limiting, overspeed and spinout checks
  - anticogging feed-forward application

2) Trapezoidal Motion Planner
-----------------------------
- File: ``Firmware/MotorControl/trapTraj.cpp``
- Key algorithmic entrypoints:

  - ``TrapezoidalTrajectory::planTrapezoidal(...)``
  - ``TrapezoidalTrajectory::eval(...)``

- Computes triangular/trapezoidal profile segments (accel/cruise/decel) from bounds and initial state.

3) FOC Current Loop + Coordinate Transforms + SVPWM
----------------------------------------------------
- File: ``Firmware/MotorControl/foc.cpp``
- Key algorithmic entrypoints:

  - ``AlphaBetaFrameController::on_measurement(...)`` (Clarke transform)
  - ``FieldOrientedController::get_alpha_beta_output(...)``
  - ``AlphaBetaFrameController::get_output(...)`` (SVM call)

- Includes:

  - Park/inverse Park transform
  - Id/Iq PI current regulation with saturation and anti-windup
  - voltage feed-forward injection (from outer loops)
  - final modulation vector to three-phase PWM timings via SVM

4) Encoder State Estimation (PLL + interpolation)
--------------------------------------------------
- File: ``Firmware/MotorControl/encoder.cpp``
- Key algorithmic entrypoints:

  - ``Encoder::update_pll_gains()``
  - ``Encoder::update()``

- Includes:

  - mode-specific delta decoding (incremental/hall/sincos/abs SPI)
  - discrete PLL for position/velocity estimate
  - phase interpolation between edges
  - electrical angle and phase velocity synthesis

5) Sensorless PMSM Estimator (nonlinear observer + PLL)
--------------------------------------------------------
- File: ``Firmware/MotorControl/sensorless_estimator.cpp``
- Key algorithmic entrypoint: ``SensorlessEstimator::update()``
- Based on nonlinear flux observer for PM motor flux state + PLL tracking.

6) Motor Torque->Current Mapping and Feedforward
-------------------------------------------------
- File: ``Firmware/MotorControl/motor.cpp``
- Key algorithmic entrypoints:

  - ``Motor::update_current_controller_gains()``
  - ``Motor::effective_current_lim()``
  - ``Motor::update(...)``

- Includes:

  - torque command to Iq conversion
  - Id/Iq 2-norm current limiting (Id priority)
  - ACIM autoflux behavior
  - R + ωL and back-EMF feedforward terms

7) ACIM Flux/Slip Estimator
---------------------------
- File: ``Firmware/MotorControl/acim_estimator.cpp``
- Key algorithmic entrypoint: ``AcimEstimator::update(...)``
- Tracks rotor flux estimate and slip velocity; derives stator phase/velocity.

8) Open-loop Phase/Current/Voltage Ramps
-----------------------------------------
- File: ``Firmware/MotorControl/open_loop_controller.cpp``
- Key algorithmic entrypoint: ``OpenLoopController::update(...)``
- Provides ramp-limited open-loop phase, current, and voltage commands used during startup/calibration flows.
