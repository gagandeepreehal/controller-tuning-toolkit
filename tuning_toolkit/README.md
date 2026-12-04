# Trajectory tuning

Generate a reference with `controller-trajectory`, save an eCAL session with `controller-record`, and compare paths with `controller-visualize`. Install from the repository root with `python -m pip install '.[trajectory]'`. The commands are also available as `python -m tuning_toolkit.emulate_trajectory`, `python -m tuning_toolkit.record_output`, and `python -m tuning_toolkit.visualizer`.

## Presets and modes

| Preset | Reference |
| --- | --- |
| `params.json`, `params_const_velocity.json` | Constant speed |
| `params_10km_fall_sudden_rise.json`, `params_15km_fall_sudden_rise.json`, `params_20km_fall_sudden_rise.json` | Falling speed with a sudden rise |
| `params_rise_fall_sigmoid_with_more_points_at_max.json` | Sigmoid rise, hold, and fall |
| `params_circle.json`, `params_eight.json` | Circle and figure eight |
| `params_left_turn.json`, `params_right_turn.json` | Left and right turns |
| `params_sigmoid_sharp_turn_path.json` | Connected sigmoid segments |

Each [preset](params) is a JSON object with a `patterns` array. Segments have their own shape, mode, duration, and shape parameters. Positions remain continuous at segment boundaries. Run `controller-trajectory --help` for available options.

- `velocity` uses the selected curve as a speed profile on a straight line. Use cubic, sinusoidal, or sigmoid.
- `path` samples the selected geometry by distance using an initial speed and constant acceleration.
- `smooth_path` samples the geometry at even parameter intervals and estimates speed from arc length and sample rate.

For example, generate a sinusoidal speed profile without eCAL.

```sh
controller-trajectory -gp -m velocity -tp sinusoidal -am 2 -v 1 -t 10 -tf 5 --offline -o sine
```

`-tf` sets waypoint sampling in Hz. Generated messages publish at the same rate. For MCAP replay, `-pf` sets the publish rate independently. Messages carry up to six future waypoints in the current reference heading, with positive Y forward. Use `-pa` to publish the entire reference in one message or `-kl` to repeat publication.

## Recorded poses and plots

Replay a single protobuf MCAP or a directory of numeric-suffix segments. The selected GNSS topic, `gnss` by default, must have a protobuf timestamp, `enu.east_m`, `enu.north_m`, `orientation.roll_rad`, `orientation.pitch_rad`, and `orientation.yaw_rad`. MCAP decoding uses the descriptor stored in the file and accepts records with those fields from an external producer. The replay subtracts the starting ENU position and rotates into the start heading.

```sh
controller-record --sample -o example.mcap
controller-trajectory --offline -im example.mcap -gn gnss -o replay
controller-visualize -igc replay/replayX_Y.csv -itm example.mcap -o comparison.png
```

The plotter accepts the emulator’s `X,Y` CSV and controller-state CSV with `s_x,s_y`, optional desired `cx,cy`, and optional `east,north,roll,pitch,yaw`.

## Archived eCAL measurements

`controller-convert-ecal` reads the eCAL HDF5 recordings used by the original tuning workflow. It preserves embedded protobuf descriptors, payloads, and send and receive timestamps. Without `--combine`, a directory produces one MCAP per segment. Install `.[trajectory,ecal]` for the public eCAL measurement reader.

```sh
controller-convert-ecal -i capture-folder -o reference.mcap --combine
tuning_toolkit/runners/do_tuning.sh replay reference.mcap ./build/controller-pursuit ./build/controller
```

The runner also accepts a single eCAL `.hdf5` file or a directory of HDF5 segments directly. With the native binaries, it writes the original controller-state columns and a reference-versus-simulation PNG. The native PID argument is optional and defaults to proportional speed control.

## Live eCAL topics

Run the checkout’s [recording runner](runners/recording_tuning.sh) for a complete sample or use separate terminals with the general commands below. Install `.[trajectory,ecal]` and set `ECAL_DATA` to the checkout’s absolute `examples` path in each terminal for local shared-memory discovery.

```sh
controller-record -o session.mcap
controller-simulate --dt 0.2 --frames 14 --discovery-timeout 8
controller-trajectory -gp -t 5 -tf 5 --discovery-timeout 9
```

Recording starts on the first trajectory message and finishes after the trajectory stream goes idle. Use `--trajectory-topic`, `--gnss-topic`, and `--controller-topic` on the recorder and simulator, and `--topic` on the sender, to use a different topic set. Add `--pursuit ./build/controller-pursuit` to `controller-simulate` to calculate steering from incoming waypoints and update both east and north position. The live bench uses the [standalone protobuf types](../schemas/controller_bench.proto). Pose and trajectory keep the field tags used by the original toolkit for their retained fields. External eCAL publishers can target the standalone types by compiling that schema.
