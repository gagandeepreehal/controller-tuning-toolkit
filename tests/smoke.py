from controller_tuning.harness import Proportional, benchmark

rows, metrics = benchmark(Proportional(4), [3.0] * 30, 0.1)
assert rows[0]["applied_mps2"] == 3.0
assert rows[-1]["measured_mps"] > 2.99
assert metrics["limited_steps"] > 0
print("Controller bench tracks target and reports acceleration limiting")
