# Controller tuning toolkit

Generate reference trajectories, replay recorded GNSS poses, record controller sessions, and visualize tracking. The trajectory emulator, recorder, visualizer, scenario presets, and runners are under [`tuning_toolkit/`](tuning_toolkit). CMake builds the C++ longitudinal PID and Pure Pursuit steering controller.

## Trajectory generation and replay

```sh
python -m pip install '.[trajectory]'
controller-trajectory -gp -ij tuning_toolkit/params/params_circle.json -tf 5 --offline -o circle
tuning_toolkit/runners/do_tuning.sh replay
```

The first command generates a circular reference and exports position and speed CSVs and plots. The replay runner generates a synthetic three-topic MCAP, replays its position data, and saves `replay/comparison.png`. See the [trajectory guide](tuning_toolkit/README.md) for presets, recorded-data requirements, and individual commands.

## Native PID and Pure Pursuit

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
printf '%s\n' '0.2,3,0' '0.2,3,0.6' | ./build/controller 1.0 0.05 0.0
```

The C++ executable takes proportional, integral, and derivative gains. Every input row supplies `dt_s,target_mps,measured_mps`. It returns one requested simulated acceleration in m/s² per row and retains PID state between rows. Applications can link the `controller_pid` CMake target and call `PIDController::Compute`.

Run native curve tracking from a generated reference.

```sh
controller-trajectory -gp -m smooth_path -tp circular -am 10 -de 90 -t 5 -tf 20 --offline -o arc
controller-track arc/arcX_Y.csv --pursuit ./build/controller-pursuit --native-controller ./build/controller --csv arc/state.csv
controller-visualize -igc arc/arcX_Y.csv -itc arc/state.csv -o arc/tracking.png
```

The simulated kinematic bicycle updates lateral position and heading from the native steering output. Tune wheelbase, lookahead, steering gains and steering rate through `controller-track --help`. See the trajectory guide for converting archived eCAL HDF5 measurements and replaying them through the same workflow. [Trajectory tuning guide](tuning_toolkit/README.md)

## Record a simulated session with eCAL

On a system with eCAL 6.1 Python wheels available, run the sender, simulated controller, and recorder together.

```sh
python -m pip install '.[trajectory,ecal]'
tuning_toolkit/runners/recording_tuning.sh session.mcap ./build/controller
```

The runner records `Trajectory`, simulated GNSS `Pose`, and `ControllerOutput`. The [protobuf definitions](schemas/controller_bench.proto) describe the three topics. Omit `./build/controller` to use the built-in proportional controller. Pass `./build/controller-pursuit` as the third argument to run the curved demo and record steering and pose.

## JSON and CSV benchmark

```sh
python -m pip install .
controller-tuning-toolkit --gain 0.8 --csv baseline.csv
controller-tuning-toolkit --sweep-gains 0.4 0.8 1.2
controller-tuning-toolkit --controller my_controller:make_controller --targets speeds.json
```

The factory returns an object with `step(sample)`. The sample provides `time_s`, `dt_s`, `target_mps`, and `measured_mps`. The method returns requested longitudinal acceleration in m/s². Target JSON files contain one speed in m/s per timestep. The benchmark reports RMSE, peak absolute error, and the count of requests limited by the simulated plant. Each sweep starts with a fresh controller.

## Benchmark eCAL adapter

On a machine with eCAL 6.1 Python support, run the worker and then the client in separate terminals.

```sh
python -m pip install '.[ecal]'
controller-tuning-toolkit --ecal worker --topic bench-demo --gain 0.8
controller-tuning-toolkit --ecal client --topic bench-demo --csv remote.csv
```

Use one client and one worker per topic. If discovery fails in a Linux container, set `ECAL_DATA` to the absolute path of this checkout’s `examples` directory in both terminals to use local shared memory registration. The client sends a UTF-8 JSON object with a unique request ID and a `sample` object on `TOPIC/step`. The worker replies with `id` and `acceleration_mps2` on `TOPIC/output`. Locally the harness calls the same controller interface directly. The client retries an unanswered request until its timeout. The worker caches recent responses so a retry uses the same controller result.

[eCAL Python setup](https://eclipse-ecal.github.io/ecal/v6.1/getting_started/howto/setup/python.html)

Run `python tests/smoke.py` after installation to exercise the local bench.

## License

Project-owned code is available under the [MIT License](LICENSE).
