"""
Runs a reduced e-MDB experiment, as a user would, for the integration requirement tests.

The experiment is launched with its own ROS 2 launch file (``ros2 launch experiments <launch>``), with a copy of
one of the experiment YAML files of this package, modified by the test (fewer iterations, fewer files...). It runs
in a working directory of its own, where the output files of the LTM are written, and its console output is kept
in ``launch.log``. The run ends when the main loop stops the system (``kill_on_finish``) or at the timeout.

Each run starts a whole system (commander, LTM, execution nodes, simulator) whose topics and services have global
names: run the tests with a ``ROS_DOMAIN_ID`` that no other ROS 2 program is using.
"""

import os
import signal
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path

import yaml

EXPERIMENTS_DIR = Path(__file__).resolve().parents[1] / "experiments"


@dataclass
class ExperimentRun:
    """Result of a run: where it ran, how it ended and what it wrote."""

    workdir: Path
    config: dict
    returncode: int | None
    timed_out: bool
    duration: float
    log: str = field(repr=False)

    def file(self, name):
        """Path of an output file of the run (searched in the working directory and below)."""
        matches = sorted(self.workdir.rglob(name))
        return matches[0] if matches else self.workdir / name

    def read(self, name):
        """Text of an output file of the run ("" if it does not exist)."""
        path = self.file(name)
        return path.read_text() if path.exists() else ""

    def log_lines(self, text):
        """Lines of the console output that contain a text."""
        return [line for line in self.log.splitlines() if text in line]


def load_experiment(name):
    """The configuration of an experiment YAML file of this package, as a dictionary."""
    with open(EXPERIMENTS_DIR / name) as file:
        return yaml.load(file, Loader=yaml.FullLoader)


def run_experiment(launch_file, experiment, workdir, edit=None, timeout=300, seed=1, log_level="info",
                   launch_args=()):
    """
    Launch a reduced experiment and wait until it ends.

    :param launch_file: Launch file of the experiments package, e.g. "fruit_shop_launch.py".
    :param experiment: Experiment YAML file of the experiments package, or a configuration dictionary.
    :param workdir: Working directory of the run (it is created if needed).
    :param edit: Function that receives the configuration dictionary and modifies it in place.
    :param timeout: Seconds before the run is stopped (then ``timed_out`` is True).
    :param seed: Random seed of the launch file.
    :param log_level: ROS log level of the nodes.
    :param launch_args: Further ``name:=value`` arguments of the launch file.
    :return: The run.
    :rtype: ExperimentRun
    """
    workdir = Path(workdir)
    workdir.mkdir(parents=True, exist_ok=True)
    config = load_experiment(experiment) if isinstance(experiment, str) else experiment
    if edit is not None:
        edit(config)
    experiment_file = workdir / "experiment.yaml"
    with open(experiment_file, "w") as file:
        yaml.dump(config, file, sort_keys=False)

    # experiment_file is joined to the share folder of the package: an absolute path replaces it
    cmd = ["ros2", "launch", "experiments", launch_file, f"experiment_file:={experiment_file}",
           f"random_seed:={seed}", f"log_level:={log_level}", *launch_args]
    log_path = workdir / "launch.log"
    start = time.monotonic()
    timed_out = False
    with open(log_path, "w") as log:
        process = subprocess.Popen(cmd, cwd=workdir, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True, env=os.environ.copy())
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            timed_out = True
        finally:
            _stop_group(process)
    return ExperimentRun(workdir=workdir, config=config, returncode=process.returncode, timed_out=timed_out,
                         duration=time.monotonic() - start, log=log_path.read_text(errors="replace"))


def _stop_group(process):
    """Stop the launch and every process it started (they share its process group)."""
    for sig, wait in ((signal.SIGINT, 15), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=wait)
        except subprocess.TimeoutExpired:
            continue
        # The launch has ended: make sure that nothing of its group is left
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        return
