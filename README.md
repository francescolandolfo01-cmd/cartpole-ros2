# cartpole-ros2

![CI](https://github.com/francescolandolfo01-cmd/cartpole-ros2/actions/workflows/ci.yml/badge.svg)

A cart-pole balanced by a discrete-time LQR running at 500 Hz in ROS 2 Jazzy.
The plant (nonlinear model, RK4) and the controller are separate `rclcpp` nodes;
the dynamics, discretization and Riccati solver come from the header-only
library [control-core](https://github.com/francescolandolfo01-cmd/control-core).

## Packages

| Package | Contents |
|---|---|
| `cartpole_interfaces` | `CartPoleState.msg` (cart position/velocity, pole angle/rate), `GetMaxAngle.srv` |
| `cartpole_cpp` | `plant_sim_cpp` (nonlinear plant, RK4, 500 Hz), `lqr_controller_cpp` (DLQR), `state_monitor_cpp`, `executor_demo_cpp` (executors and callback groups), launch files, GTest |
| `cartpole_py` | `fake_plant` (sinusoidal test signal, configurable rate), `state_monitor`, `reset_client` |

## Cart-pole LQR at 500 Hz

**Model.** State x = [p, ṗ, θ, θ̇], input F (force on the cart), with M = 1 kg, m = 0.1 kg, l = 0.5 m:

$$\ddot p = \frac{F + m l \dot\theta^2 \sin\theta - m g \sin\theta \cos\theta}{M + m \sin^2\theta}, \qquad \ddot\theta = \frac{g \sin\theta - \ddot p \cos\theta}{l}$$

**Plant node.** Integrates the nonlinear model with RK4 at Ts = 2 ms, publishes
`/cart_pole/state` and subscribes to `/cart_pole/force` (`std_msgs/Float64`).

**Controller node.** Linearizes about the upright equilibrium, discretizes with
zero-order hold (Ts = 2 ms) and solves the discrete Riccati equation at startup:

| Q | R | K |
|---|---|---|
| diag(1, 1, 10, 1) | 0.1 | [-3.1149, -5.6376, -45.5594, -10.2964] |

The control law u = -K x runs in the state callback. Both topics use
`SensorDataQoS` (best effort, keep last 1): at 500 Hz only the latest sample matters,
and retransmissions would only add latency.

![LQR balance: pole angle (top) and force (bottom)](media/balance.png)

Starting from θ₀ = 0.05 rad, the pole is brought to |θ| < 1e-3 rad in about 3 s.

**Startup.** The controller starts commanding only after DDS discovery, so the
first tens of milliseconds are open loop (θ grows as θ₀ cosh(λt), λ ≈ 4.65 s⁻¹).
The delay is not deterministic: 32 ms in the recorded bag, about 0.1 s in another
run. A plant that waits for a subscriber, or lifecycle nodes activated in order,
would make startup deterministic.

## Timing: rclpy vs rclcpp

Inter-arrival times of `/cart_pole/state` at 500 Hz (T = 2 ms), measured from the
receive timestamps of a `ros2 bag` recording (~30 s, ~16k samples each) with
[`tools/jitter.py`](tools/jitter.py). The numbers therefore include timer, executor
and DDS transport: what a subscriber actually sees.

| Publisher | mean | std | p99 | max | late (> 3 ms) |
|---|---|---|---|---|---|
| `fake_plant` (rclpy) | 2.000 ms | 0.104 ms | 2.269 ms | 4.154 ms | 2 |
| `plant_sim_cpp` (rclcpp) | 2.000 ms | 0.117 ms | 2.352 ms | 3.786 ms | 13 |

With a lightweight callback (microseconds against a 2 ms period) the jitter is
dominated by the OS scheduler (WSL2, non-real-time kernel) and by the transport,
not by the language: the two nodes are within run-to-run noise. C++ becomes
necessary when the callback is computationally heavy (MPC, QP-based whole-body
control) or when real-time guarantees are needed (PREEMPT_RT kernel, no
allocations in the loop).

## Testing and CI

- **GTest** (`cartpole_cpp/test/test_lqr_gain.cpp`): the DLQR gain matches the
  reference values and the closed loop is stable (spectral radius of
  Ad - Bd K < 1).
- **ament linters**: flake8, pep257, cppcheck, lint_cmake, xmllint
  (uncrustify disabled: C++ style follows clang-format, as in control-core).
- **GitHub Actions**: `colcon build` + `colcon test` in the official
  `ros:jazzy-ros-base` container on every push and pull request.

## Build & run

Requires ROS 2 Jazzy and Eigen. The controller uses the control-core headers from `~/control-core`:

```bash
git clone https://github.com/francescolandolfo01-cmd/control-core.git ~/control-core
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/francescolandolfo01-cmd/cartpole-ros2.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Balance from θ₀ = 0.05 rad (set in the launch file):
```bash
ros2 launch cartpole_cpp balance.launch.py
```
Tests:

```bash
colcon test && colcon test-result --verbose
```

Timing analysis of a recorded bag:

```bash
ros2 bag record -o ~/bags/jitter /cart_pole/state
python3 tools/jitter.py ~/bags/jitter /cart_pole/state 2.0
```
