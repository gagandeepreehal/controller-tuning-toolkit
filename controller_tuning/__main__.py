import argparse
import csv
from importlib import import_module
import json
from pathlib import Path

from .harness import Proportional, benchmark


def main():
    parser = argparse.ArgumentParser(description="Run a simulated longitudinal controller bench")
    parser.add_argument("--gain", type=float, default=1.0)
    parser.add_argument("--sweep-gains", type=float, nargs="+",
                        help="compare fresh built-in controllers by tracking RMSE")
    parser.add_argument("--controller", help="trusted module:factory implementing Controller")
    parser.add_argument("--targets", type=Path, help="JSON array of target speeds in m/s")
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--ecal", choices=["client", "worker"])
    parser.add_argument("--topic", default="controller-bench")
    args = parser.parse_args()
    if args.controller and args.ecal == "client":
        parser.error("configure the controller on the eCAL worker")
    if args.sweep_gains and (args.ecal or args.controller or args.csv):
        parser.error("--sweep-gains uses the local built-in controller and outputs JSON")
    controller = Proportional(args.gain)
    if args.controller:
        module, separator, factory = args.controller.partition(":")
        if not separator:
            parser.error("--controller requires module:factory")
        controller = getattr(import_module(module), factory)()
    ecal = None
    if args.ecal:
        import ecal.nanobind_core as ecal
        from .transport import EcalController, serve
        ecal.initialize("controller-tuning-" + args.ecal)
    try:
        if args.ecal == "worker":
            serve(ecal, args.topic, controller)
            return
        if args.ecal == "client":
            controller = EcalController(ecal, args.topic)
            controller.wait_for_worker()
        targets = (json.loads(args.targets.read_text()) if args.targets else
                   [0.0] * 10 + [3.0] * 50 + [1.0] * 40)
        if args.sweep_gains:
            results = []
            for gain in args.sweep_gains:
                _, metrics = benchmark(Proportional(gain), targets, args.dt)
                results.append({"gain": gain, **metrics})
            print(json.dumps(sorted(results, key=lambda item: item["rmse_mps"]), indent=2))
            return
        rows, metrics = benchmark(controller, targets, args.dt)
        if args.csv:
            with args.csv.open("w", newline="") as output:
                writer = csv.DictWriter(output, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
        print(json.dumps(metrics, indent=2))
    except KeyboardInterrupt:
        pass
    finally:
        if ecal is not None:
            ecal.finalize()


if __name__ == "__main__":
    main()
