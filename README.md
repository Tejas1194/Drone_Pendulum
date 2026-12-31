# Quadcopter with a swinging pendulum

A quadcopter carries a pendulum on a free joint. This project swings the pendulum up using only the drone's own motion, locks it at 75°, then steadies the drone with the weight stuck out to one side.

It was my B.Tech project at IIT Bombay (ME 494, 2025), guided by Prof. Vivek Sangwan.

![Pendulum angle, drone pitch and altitude over 15 seconds](images/results.png)

## Result in simulation

- The pendulum reaches 75° and locks at 8.68 s.
- After locking, the pitch peaks at about 3.6° and settles close to zero.
- The drone holds its altitude at 2 m.

## How it works

| Stage | Controller |
|---|---|
| Swing up | Energy shaping: the drone tilts in time with the pendulum to add energy until it can reach 75° |
| Lock | The pendulum and drone become one rigid body, so the model switches to a new mass center and inertia |
| Stabilize | PD control on pitch, plus a feedforward term that cancels the torque from the off-center weight |

The model is planar and nonlinear, integrated at 500 Hz, with the outer control loop at 50 Hz.

## Run it

You need MATLAB. From the `src` folder:

```matlab
run_simulation       % runs the model and saves simulation_results.mat
plot_results         % plots the states and motor forces
animate_simulation   % plays the animation
```

## Files

| File | What it does |
|---|---|
| `src/run_simulation.m` | Parameters, controllers and main loop |
| `src/DronePendulum.m` | Dynamics while the pendulum swings |
| `src/DronePendulum2.m` | Dynamics after it locks |
| `src/plot_results.m`, `src/animate_simulation.m`, `src/save_animation.m` | Plots and video |
| `docs/` | Full write-up and slides |

The report also covers the hardware side: VICON motion capture, MAVROS and PX4, and a comparison of wired and wireless latency.
