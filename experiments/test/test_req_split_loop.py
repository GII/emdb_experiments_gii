"""
Requirement tests of the split main loop (``main_loop.MainLoopLight``) with learned and deliberative skills,
in a reduced real experiment: PROC-1 (split part), PROC-2, PROC-3, PROC-5, POL-1 and WM-1 (prediction role).

The experiment is ``sim_1d_experiment_policy_learning.yaml`` (launch file ``sim1d_launch.py``, no display): a
slider that has to reach a random target in one dimension. It is the only split-loop experiment that needs
neither MuJoCo nor a display, and it has every kind of skill of the requirements: an exploratory utility model
(``novelty_exploration``, deliberation with the world model), the model creation policy, which creates during
the run a learned world model, a goal for the mission drive, its P-node and C-node, a learned utility model
(``QUtilityModel``, deliberative) and a learned policy (``PolicyLearned``, reactive) linked to the same
C-node.

The experiment is reduced (``reduce_experiment``): fewer main-loop iterations, shorter skill executions, and
smaller thresholds for the learned models (traces before the utility model and the policy train, world-model
buffer size, with more epochs), so that within the run the world model learns and the learned utility model
and the learned policy become active and compete. The files that need the models to be saved are dropped,
and two LTM files are added: the graph of the LTM (``FileNeighborsFull``) and the C-nodes
(``FileCNodesContent``), both written at the last iteration.

Two runs, each once per module (fixed seed):

- ``split_run``: selection by maximum activation. During the run a local helper (``ActivationRecorder``)
  records, from this process, the activations that the nodes created during the run publish (policy, C-node,
  P-node, goal, utility model).
- ``softmax_run``: the same experiment, shorter, with softmax selection (the temperature of the YAML file).

What the tests read: the LTM files (goodness, trials, episodes dataset, LTM graph, world-model prediction
error), the CSV logs of the learned policy (``logs/<policy>/turns.csv`` and ``traces.csv``), the recorded
activations, and the console log only for what no file shows: the activations seen by the selection and the
selected skill (``main_loop`` log), the steps of each skill execution (logged by the process node of the
skill), and the calls to the prediction service of the world model.
"""

import ast
import re
import threading
import time
from collections import Counter, defaultdict

import numpy as np
import pandas as pd
import pytest

from experiment_runner import load_experiment, run_experiment

LAUNCH = "sim1d_launch.py"
EXPERIMENT = "sim_1d_experiment_policy_learning.yaml"
LAUNCH_ARGS = ("visualize:=False",)
SEED = 1
ITERATIONS = 32
SOFTMAX_ITERATIONS = 10
MAX_STEPS = 25  # Steps of a skill execution: deliberation (max_iterations) and reaction (max_steps)
RUN_TIMEOUT = 600

# Simulator (sim_1d_emdb): the velocity in [0, 1] is rescaled to [-150, 150], the agent moves by it, and the
# signed distance to the target (target - agent) is normalized from [-1000, 1000] to [0, 1]
VELOCITY_BOUNDS = (-150.0, 150.0)
DISTANCE_RANGE = 2000.0

OLD_PERCEPTION = "old_perception:dist_to_target:data"
ACTION = "action:agent:velocity"
PERCEPTION = "perception:dist_to_target:data"
REWARD_PREFIX = "rewards:rewards:"

# Nodes created during the run whose activation is recorded (see ActivationRecorder)
RECORDED_PREFIXES = ("policy_", "cnode_", "pnode_", "Goal_", "UtilityModel_", "WorldModel_")


# ---------------------------------------------------------------------------------------------------------
# Reduced experiment
# ---------------------------------------------------------------------------------------------------------


def reduce_experiment(config, iterations=ITERATIONS, softmax=False):
    """Reduce the experiment in place (see the module docstring)."""
    loop = config["Experiment"]["parameters"]
    loop["iterations"] = iterations
    loop["softmax_selection"] = softmax
    ltm = config["LTM"]
    ltm["Files"] = [file for file in ltm["Files"] if file["id"] in ("goodness", "trials", "dataset",
                                                                    "world_model_success")]
    ltm["Files"] += [
        {"id": "neighbors", "class": "core.file.FileNeighborsFull", "file": "neighbors.txt"},
        {"id": "cnodes", "class": "core.file.FileCNodesContent", "file": "cnodes.txt",
         "parameters": {"save_interval": 0}},
    ]
    for connector in ltm["Connectors"]:
        params = connector.setdefault("parameters", {})
        if connector["data"] == "WorldModel":
            # The world model trains (and is evaluated) within the run, with more epochs on fewer episodes
            params.update(main_size=150, train_sample=100, secondary_size=30,
                          learner_params={"epochs": 200, "batch_size": 16})
        elif connector["data"] == "UtilityModel":
            params.update(min_traces=3, train_every=2, train_traces=2, epochs=20, max_iterations=MAX_STEPS)
        elif connector["data"] == "Policy":
            params.update(min_traces=3, train_every=1, gradient_steps=30, batch_size=32, max_steps=MAX_STEPS)
    for utility_model in ltm["Nodes"]["UtilityModel"]:
        utility_model["parameters"]["max_iterations"] = MAX_STEPS


def initial_skills():
    """Skills (policies and utility models) of the experiment file, before the run creates any."""
    nodes = load_experiment(EXPERIMENT)["LTM"]["Nodes"]
    return {node["name"] for node_type in ("Policy", "UtilityModel") for node in nodes.get(node_type, [])}


# ---------------------------------------------------------------------------------------------------------
# Local helper: activations published during the run
# ---------------------------------------------------------------------------------------------------------


class ActivationRecorder:
    """
    Subscribes, from the test process, to the activation topics of the nodes created during the run
    (``RECORDED_PREFIXES``), as they appear, and keeps every message: (receive time, node name, node type,
    activation, timestamp of the activation in ns). The timestamp of an activation is the oldest one of the
    inputs it was computed from, so a policy and its C-node publish the same timestamp for the same
    computation.
    """

    def __init__(self):
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node

        self.records = []
        self._subscriptions = {}
        self.node = Node(f"split_loop_activation_recorder_{id(self)}")
        self.node.create_timer(0.5, self._discover)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:  # The executor stops with an exception when it is shut down
            pass

    def _discover(self):
        from cognitive_node_interfaces.msg import Activation

        for topic, _ in self.node.get_topic_names_and_types():
            match = re.fullmatch(r"/cognitive_node/([^/]+)/activation", topic)
            if match and match.group(1).startswith(RECORDED_PREFIXES) and topic not in self._subscriptions:
                self._subscriptions[topic] = self.node.create_subscription(
                    Activation, topic, self._callback, 100)

    def _callback(self, msg):
        stamp = msg.timestamp.sec * 10**9 + msg.timestamp.nanosec
        self.records.append((time.monotonic(), msg.node_name, msg.node_type, float(msg.activation), stamp))

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self.executor.shutdown(timeout_sec=1.0)
        self._thread.join(timeout=2.0)
        self.node.destroy_node()

    def of(self, name):
        """Records of a node, in the order they were received."""
        return [record for record in self.records if record[1] == name]


# ---------------------------------------------------------------------------------------------------------
# Runs and readers of their outputs
# ---------------------------------------------------------------------------------------------------------


class SplitRun:
    """A run and the readers of its outputs."""

    def __init__(self, run, activations=None):
        self.run = run
        self.activations = activations

    def table(self, name, **kwargs):
        path = self.run.file(name)
        assert path.exists(), f"{name} was not written"
        return pd.read_csv(path, sep="\t", **kwargs)

    @property
    def goodness(self):
        return self.table("goodness_0.txt")

    @property
    def trials(self):
        return self.table("trials_0.txt")

    @property
    def dataset(self):
        return self.table("dataset_0.csv", index_col=0)

    @property
    def graph(self):
        """LTM graph at the last iteration: node type and name -> list of (neighbor name, neighbor type)."""
        graph = defaultdict(list)
        for row in self.table("neighbors_0.txt", keep_default_na=False).itertuples(index=False):
            graph[(row.NodeType, row.NodeName)]
            if row.NeighborName:
                graph[(row.NodeType, row.NodeName)].append((row.NeighborName, row.NeighborType))
        return graph

    def nodes(self, node_type):
        return {name for kind, name in self.graph if kind == node_type}

    def neighbors(self, node_type, name, neighbor_type):
        return [neighbor for neighbor, kind in self.graph[(node_type, name)] if kind == neighbor_type]

    @property
    def learned_policies(self):
        """PolicyLearned nodes: those that wrote their CSV logs (logs/<name>/turns.csv)."""
        return sorted(path.parent.name for path in (self.run.workdir / "logs").glob("*/turns.csv"))

    @property
    def learned_utility_models(self):
        return sorted(self.nodes("UtilityModel") - initial_skills())

    def policy_log(self, policy, name):
        return pd.read_csv(self.run.workdir / "logs" / policy / name)

    # --- Console log (only for what no file shows) ---

    @property
    def selections(self):
        """
        Selections of the main loop, from its log: (activations of the pool, selected skill, its activation,
        softmax probabilities or None).
        """
        selections = []
        probabilities = None
        pool = None
        for line in self.run.log_lines("[main_loop]: "):
            text = line.split("[main_loop]: ", 1)[1]
            if text.startswith("DEBUG - Softmax selection: "):
                probabilities = {name: float(value) for name, value in re.findall(
                    r"'([^']+)': (?:np\.float64\()?([-+0-9.eE]+)", text.split("Probabilities: ", 1)[1])}
            elif text.startswith("Select_policy - Activations: "):
                pool = ast.literal_eval(text.split(": ", 1)[1])
            elif text.startswith("Selected policy => "):
                match = re.fullmatch(r"Selected policy => (\S+) \((.*)\)", text.strip())
                selections.append((pool, match.group(1), float(match.group(2)), probabilities))
                pool = probabilities = None
        return selections

    def step_cycles(self, kind):
        """
        Executions of the skills, from the steps that their process nodes log
        ("*** DELIBERATION STEP: k/N ***" or "*** REACTION STEP: k/N ***"): skill -> list of cycles, each
        a list of (k, N).
        """
        suffix = {"DELIBERATION": "_deliberation", "REACTION": "_reaction"}[kind]
        cycles = defaultdict(list)
        pattern = re.compile(r"\[([^\]]+)" + suffix + r"\]: \*\*\* " + kind + r" STEP: (\d+)/(\d+) \*\*\*")
        for line in self.run.log_lines(f"*** {kind} STEP"):
            match = pattern.search(line)
            assert match, f"Step logged by a node that is not a {suffix[1:]} process: {line}"
            skill, step, total = match.group(1), int(match.group(2)), int(match.group(3))
            if step == 1 or not cycles[skill]:
                cycles[skill].append([])
            cycles[skill][-1].append((step, total))
        return cycles


@pytest.fixture(scope="module")
def split_run(tmp_path_factory, ros_context):
    with ActivationRecorder() as recorder:
        run = run_experiment(LAUNCH, EXPERIMENT, tmp_path_factory.mktemp("split_loop"),
                             edit=reduce_experiment, timeout=RUN_TIMEOUT, seed=SEED, launch_args=LAUNCH_ARGS)
    return SplitRun(run, recorder)


@pytest.fixture(scope="module")
def softmax_run(tmp_path_factory):
    run = run_experiment(LAUNCH, EXPERIMENT, tmp_path_factory.mktemp("split_loop_softmax"),
                         edit=lambda config: reduce_experiment(config, SOFTMAX_ITERATIONS, softmax=True),
                         timeout=RUN_TIMEOUT, seed=SEED, launch_args=LAUNCH_ARGS)
    return SplitRun(run)


def skill_type(name, run):
    if name in run.nodes("UtilityModel"):
        return "UtilityModel"
    if name in run.nodes("Policy"):
        return "Policy"
    return None


def test_reduced_experiment_runs_to_the_end(split_run):
    run = split_run.run
    assert not run.timed_out, f"The run did not end in {RUN_TIMEOUT} s"
    assert run.returncode == 0
    assert list(split_run.goodness["Iteration"]) == list(range(1, ITERATIONS + 1))


# ---------------------------------------------------------------------------------------------------------
# PROC-1: "The main cognitive loop is split into contextual skill selection and skill execution."
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("PROC-1")
def test_main_loop_selects_one_skill_per_iteration(split_run):
    """The main loop only selects: one skill per iteration, and the executed skill is the selected one."""
    selected = [selection[1] for selection in split_run.selections]
    assert len(selected) == ITERATIONS
    # The goodness file records the skill that answered the execution request of each iteration
    assert list(split_run.goodness["Policy"]) == selected


@pytest.mark.req("PROC-1", "PROC-3")
def test_skills_are_executed_in_their_own_process_nodes(split_run):
    """Each trigger runs one execution cycle in the process node of the skill, not in the main loop."""
    assert not split_run.run.log_lines("[main_loop]: *** DELIBERATION STEP"), "The main loop deliberated"
    assert not split_run.run.log_lines("[main_loop]: *** REACTION STEP"), "The main loop ran a reaction"
    selected = Counter(selection[1] for selection in split_run.selections)
    cycles = {**split_run.step_cycles("DELIBERATION"), **split_run.step_cycles("REACTION")}
    executed_skills = [skill for skill in selected if skill_type(skill, split_run) == "UtilityModel"
                       or skill in split_run.learned_policies]
    assert executed_skills
    for skill in executed_skills:
        assert len(cycles.get(skill, [])) == selected[skill], f"{skill}: one execution cycle per selection"


@pytest.mark.req("PROC-1", "PROC-3")
def test_skill_executions_publish_many_episodes_per_iteration(split_run):
    """The main loop only publishes the episode of a world reset: the step episodes come from the skills."""
    trials = split_run.trials
    assert len(split_run.dataset) > 3 * ITERATIONS
    assert trials["EpisodeCount"].sum() > 3 * trials["Iterations"].sum()


# ---------------------------------------------------------------------------------------------------------
# PROC-2: "Skill selection reads the activations of the skills registered in the LTM and triggers the most
# activated one. A softmax rule over activations may be used instead, to keep selection exploratory."
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("PROC-2")
def test_selection_triggers_the_most_activated_skill(split_run):
    for pool, selected, activation, _ in split_run.selections:
        assert pool[selected] == activation
        assert activation == max(pool.values()), f"{selected} ({activation}) is not the maximum of {pool}"


@pytest.mark.req("PROC-2")
def test_selection_pool_is_the_skills_registered_in_the_ltm(split_run):
    selections = split_run.selections
    registered = split_run.nodes("Policy") | split_run.nodes("UtilityModel")
    # At the first iteration only the skills of the experiment file are registered; the skills created during
    # the run join the pool when they are registered
    assert set(selections[0][0]) == initial_skills()
    created = set(split_run.learned_policies) | set(split_run.learned_utility_models)
    assert split_run.learned_policies and split_run.learned_utility_models
    assert created <= registered - initial_skills()
    assert created <= set(selections[-1][0])
    for pool, *_ in selections:
        assert initial_skills() <= set(pool) <= registered


@pytest.mark.req("PROC-2")
def test_softmax_selection_draws_skills_with_softmax_probabilities(softmax_run):
    temperature = load_experiment(EXPERIMENT)["Experiment"]["parameters"]["softmax_temperature"]
    selections = softmax_run.selections
    assert len(selections) == SOFTMAX_ITERATIONS
    for pool, selected, activation, probabilities in selections:
        assert probabilities is not None and set(probabilities) == set(pool)
        names = list(pool)
        values = np.array([pool[name] for name in names]) / temperature
        expected = np.exp(values - values.max())
        expected /= expected.sum()
        assert np.allclose([probabilities[name] for name in names], expected, atol=1e-6)
        assert pool[selected] == activation
    # Exploratory: not always the most activated skill (with the activations of this experiment, the chance of
    # always drawing the most activated one in these iterations is far below 1e-3)
    assert any(pool[selected] < max(pool.values()) for pool, selected, *_ in selections)
    assert list(softmax_run.goodness["Policy"]) == [selection[1] for selection in selections]


@pytest.mark.req("PROC-2", "POL-1")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #45: MainLoopLight.select_policy "
                                       "gives softmax probability > 0 to skills with activation 0 (the "
                                       "legacy MainLoop filters them out)")
def test_softmax_selection_leaves_out_inactive_skills(softmax_run):
    for pool, _, _, probabilities in softmax_run.selections:
        if max(pool.values()) > 0:
            inactive = [name for name, activation in pool.items() if activation <= 0]
            assert all(probabilities[name] == 0 for name in inactive), f"{probabilities} for {pool}"


# ---------------------------------------------------------------------------------------------------------
# PROC-3: "A skill is executed by its own node for a bounded number of steps, or until its goal is reached. In
# each step it reads its perceptions, selects or deliberates an action, executes it, reads the resulting
# perceptions and reward, and publishes the episode."
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("PROC-3")
def test_deliberation_runs_a_bounded_number_of_steps_and_stops_at_the_goal(split_run):
    cycles = split_run.step_cycles("DELIBERATION")
    assert "novelty_exploration" in cycles and set(split_run.learned_utility_models) & set(cycles)
    lengths = []
    for skill, skill_cycles in cycles.items():
        for cycle in skill_cycles:
            assert [step for step, _ in cycle] == list(range(1, len(cycle) + 1)), f"{skill}: steps {cycle}"
            assert {total for _, total in cycle} == {MAX_STEPS}
            lengths.append(len(cycle))
    assert max(lengths) <= MAX_STEPS
    # Executions that reached the goal stop before the bound
    assert min(lengths) < MAX_STEPS


@pytest.mark.req("PROC-3")
def test_reaction_runs_a_bounded_number_of_steps_or_until_the_goal(split_run):
    (policy,) = split_run.learned_policies
    finished = [re.search(r"\(steps=(\d+), achieved=(True|False)\)", line)
                for line in split_run.run.log_lines(f"Reaction cycle finished for {policy}_reaction")]
    assert finished
    for match in finished:
        steps, achieved = int(match.group(1)), match.group(2) == "True"
        assert 1 <= steps <= MAX_STEPS
        assert achieved or steps == MAX_STEPS
    turns = split_run.policy_log(policy, "turns.csv")
    assert len(turns) == len(finished)
    cycles = split_run.step_cycles("REACTION")[policy]
    assert [len(cycle) for cycle in cycles] == [int(match.group(1)) for match in finished]


@pytest.mark.req("PROC-3")
def test_each_step_publishes_the_executed_action_and_the_resulting_perception_and_reward(split_run):
    episodes = split_run.dataset
    rewards = [column for column in episodes.columns if column.startswith(REWARD_PREFIX)]
    assert rewards
    assert not episodes[[OLD_PERCEPTION, ACTION, PERCEPTION]].isna().any().any()
    # Only the episodes of the model creation policy (it creates nodes, it doesn't act) carry no reward
    no_reward = (~episodes[rewards].notna().any(axis=1)).sum()
    assert no_reward <= (split_run.goodness["Policy"] == "model_creation_policy").sum()
    assert (episodes[rewards] > 0).any(axis=1).any(), "No episode with a reward"
    # The perception of an episode is the one that follows the action: in the simulator the distance to the
    # target changes by -velocity, or less in the same direction when the agent stops at a bound of the slider
    # (the episodes of the world resets do not follow this)
    velocity = VELOCITY_BOUNDS[0] + episodes[ACTION] * (VELOCITY_BOUNDS[1] - VELOCITY_BOUNDS[0])
    expected = -velocity / DISTANCE_RANGE
    change = episodes[PERCEPTION] - episodes[OLD_PERCEPTION]
    exact = np.isclose(change, expected, atol=2e-3)
    stopped = (change.abs() <= expected.abs() + 2e-3) & (
        (np.sign(change) == np.sign(expected)) | np.isclose(change, 0, atol=2e-3))
    assert exact.mean() > 0.6, f"Only {exact.mean():.0%} of the episodes show the full effect of their action"
    assert (exact | stopped).mean() > 0.9, "The perceptions of the episodes do not follow their actions"
    # Each step starts from the perception that the previous one read
    chained = np.isclose(episodes[OLD_PERCEPTION].iloc[1:].values, episodes[PERCEPTION].iloc[:-1].values,
                         atol=1e-6)
    assert chained.mean() > 0.7, f"Only {chained.mean():.0%} of the consecutive episodes are chained"
    # A new action is selected in each step
    assert episodes[ACTION].nunique() > 0.5 * len(episodes)


@pytest.mark.req("PROC-3")
def test_each_step_publishes_one_episode(split_run):
    steps = sum(len(cycle) for kind in ("DELIBERATION", "REACTION")
                for cycles in split_run.step_cycles(kind).values() for cycle in cycles)
    # Besides the steps, the main loop publishes an episode at each world reset (not at the initial one), and
    # the model creation policy one per execution
    resets = len(split_run.run.log_lines("[main_loop]: Requesting world reset service")) - 1
    others = resets + (split_run.goodness["Policy"] == "model_creation_policy").sum()
    received = len(split_run.dataset)  # Episodes received by the main loop (a few may be lost)
    assert 0.98 * (steps + others) <= received <= steps + others


@pytest.mark.req("PROC-3")
def test_episodes_of_an_iteration_are_bounded_by_the_steps_of_its_execution(split_run):
    trials = split_run.trials
    # Each iteration executes one skill (at most MAX_STEPS episodes), plus the episode of the world reset
    assert (trials["EpisodeCount"] <= trials["Iterations"] * MAX_STEPS + 1).all(), trials.to_string()


# ---------------------------------------------------------------------------------------------------------
# PROC-5: "Deliberative operation (world model and utility model) and reactive operation (policy) are attached
# to the same selection and execution mechanism."
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("PROC-5")
def test_deliberative_and_reactive_skills_are_selected_in_the_same_pool(split_run):
    (policy,) = split_run.learned_policies
    utility_models = split_run.learned_utility_models
    shared = [pool for pool, *_ in split_run.selections
              if pool.get(policy, 0) > 0 and any(pool.get(model, 0) > 0 for model in utility_models)]
    assert shared, "The learned policy and a learned utility model never competed while active"
    selected = set(split_run.goodness["Policy"])
    assert policy in selected, "The main loop never triggered the learned policy"
    assert selected & set(utility_models), "The main loop never triggered the learned utility model"


@pytest.mark.req("PROC-5", "PROC-3")
def test_deliberative_and_reactive_skills_are_executed_through_the_same_request(split_run):
    (policy,) = split_run.learned_policies
    goodness = split_run.goodness
    # The learned policy writes a row per execution request (turns.csv): one per trigger of the main loop
    assert len(split_run.policy_log(policy, "turns.csv")) == (goodness["Policy"] == policy).sum()
    # Both kinds of execution publish their steps in the episodes stream: the learned policy collects the
    # traces closed by the deliberation of the utility model of its goal
    sources = set(split_run.policy_log(policy, "traces.csv")["source_policy"].dropna())
    assert sources & set(split_run.learned_utility_models)
    assert split_run.step_cycles("REACTION")[policy]
    assert set(split_run.step_cycles("DELIBERATION")) & set(split_run.learned_utility_models)


# ---------------------------------------------------------------------------------------------------------
# POL-1: "A reactive policy is linked to a goal through a C-node. It becomes a candidate only when its
# perceptual context and its goal are active, and then it competes with deliberation on equal terms."
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("POL-1")
def test_learned_policy_is_linked_to_a_goal_through_a_cnode(split_run):
    (policy,) = split_run.learned_policies
    (cnode,) = split_run.neighbors("Policy", policy, "CNode")
    assert [kind for _, kind in split_run.graph[("Policy", policy)]] == ["CNode"]
    (goal,) = split_run.neighbors("CNode", cnode, "Goal")
    (pnode,) = split_run.neighbors("CNode", cnode, "PNode")
    assert goal in split_run.nodes("Goal") and pnode in split_run.nodes("PNode")
    assert split_run.neighbors("CNode", cnode, "WorldModel")
    # The deliberative skill of the same goal hangs from the same C-node
    assert [model for model in split_run.learned_utility_models
            if cnode in split_run.neighbors("UtilityModel", model, "CNode")]


def matched(records, reference):
    """Pairs (record, activations of the reference node with the same timestamp), for the records with any."""
    by_stamp = defaultdict(list)
    for record in reference:
        by_stamp[record[4]].append(record[3])
    return [(record, by_stamp[record[4]]) for record in records if record[4] in by_stamp]


@pytest.mark.req("POL-1")
def test_learned_policy_is_active_only_while_its_cnode_is(split_run):
    (policy,) = split_run.learned_policies
    (cnode,) = split_run.neighbors("Policy", policy, "CNode")
    recorder = split_run.activations
    pairs = matched(recorder.of(policy), recorder.of(cnode))
    active = [(record, cnode_activations) for record, cnode_activations in pairs if record[3] > 0]
    assert active, "The learned policy was never active"
    # The C-node activation that an active policy activation was computed from (same timestamp) was received
    # (a few messages may be lost), and it was active
    n_active = sum(1 for record in recorder.of(policy) if record[3] > 0)
    assert len(active) > 0.95 * n_active
    assert all(min(cnode_activations) > 0 for _, cnode_activations in active)
    inactive_cnode = [record for record, cnode_activations in pairs if max(cnode_activations) == 0]
    assert inactive_cnode, "The C-node of the policy was never inactive during the run"
    assert all(record[3] == 0 for record in inactive_cnode)


@pytest.mark.req("POL-1")
def test_cnode_of_the_policy_is_active_only_while_its_goal_and_context_are(split_run):
    (policy,) = split_run.learned_policies
    (cnode,) = split_run.neighbors("Policy", policy, "CNode")
    (goal,) = split_run.neighbors("CNode", cnode, "Goal")
    (pnode,) = split_run.neighbors("CNode", cnode, "PNode")
    recorder = split_run.activations
    cnode_records = recorder.of(cnode)
    # Exact: the timestamp of a C-node activation is that of the oldest input it was computed from
    for source in (goal, pnode):
        for record, source_activations in matched(cnode_records, recorder.of(source)):
            if record[3] > 0:
                assert min(source_activations) > 0, f"{cnode} active from an inactive {source}"
    goal_off = [record for record, activations in matched(cnode_records, recorder.of(goal))
                if max(activations) == 0]
    assert goal_off, "The goal of the policy was never inactive during the run"
    assert all(record[3] == 0 for record in goal_off)
    # In the order they arrived: the C-node is active when the last goal and P-node activations are, and
    # inactive otherwise (a few messages may cross)
    last = {}
    agree = []
    for record in sorted(cnode_records + recorder.of(goal) + recorder.of(pnode)):
        if record[1] != cnode:
            last[record[1]] = record[3]
        elif len(last) == 2:
            agree.append((record[3] > 0) == (last[goal] > 0 and last[pnode] > 0))
    assert agree and np.mean(agree) > 0.95


@pytest.mark.req("POL-1", "PROC-5")
def test_learned_policy_competes_with_deliberation_on_equal_terms(split_run):
    (policy,) = split_run.learned_policies
    (cnode,) = split_run.neighbors("Policy", policy, "CNode")
    (model,) = [model for model in split_run.learned_utility_models
                if cnode in split_run.neighbors("UtilityModel", model, "CNode")]
    recorder = split_run.activations
    # Both take the activation of the same C-node: the utility model as it is, the policy scaled by how well
    # it does (PolicyLearned._activation_scale, between 0.1 and 2)
    model_pairs = [pair for pair in matched(recorder.of(model), recorder.of(cnode)) if pair[0][3] > 0]
    assert model_pairs and all(record[3] in activations for record, activations in model_pairs)
    policy_pairs = [pair for pair in matched(recorder.of(policy), recorder.of(cnode)) if pair[0][3] > 0]
    assert policy_pairs
    for record, activations in policy_pairs:
        assert any(activation > 0 and 0.1 - 1e-6 <= record[3] / activation <= 2.0 + 1e-6
                   for activation in activations), f"{record[3]} from C-node activations {activations}"
    # In the selection, the most activated of the two wins, whichever it is
    for pool, selected, *_ in split_run.selections:
        if pool.get(policy, 0) > 0 and selected in (policy, model):
            assert pool[selected] >= max(pool[policy], pool[model])


# ---------------------------------------------------------------------------------------------------------
# WM-1 (prediction role): "World models have two roles: prediction, as forward models of the effect of
# actions; identification of the domain in which the robot operates."
# ---------------------------------------------------------------------------------------------------------


def world_model_of(run):
    (cnode,) = run.neighbors("Policy", run.learned_policies[0], "CNode")
    (world_model,) = run.neighbors("CNode", cnode, "WorldModel")
    return world_model


@pytest.mark.req("WM-1")
def test_deliberation_asks_the_world_model_for_the_outcome_of_each_candidate_action(split_run):
    world_model = world_model_of(split_run)
    config = load_experiment(EXPERIMENT)["LTM"]
    candidates = {node["parameters"]["candidate_actions"] for node in config["Nodes"]["UtilityModel"]}
    candidates |= {connector["parameters"]["candidate_actions"] for connector in config["Connectors"]
                   if connector["data"] == "UtilityModel"}
    predictions = [re.search(r"Data for prediction: \((\d+), (\d+)\) samples", line)
                   for line in split_run.run.log_lines(f"[{world_model}]: Data for prediction")]
    steps = sum(len(cycle) for cycles in split_run.step_cycles("DELIBERATION").values() for cycle in cycles)
    # One prediction per deliberation step (and some more, to train the learned utility model), except the
    # steps run before the world model was created
    assert len(predictions) >= 0.9 * steps
    # Inputs: a perception and a candidate action, one row per candidate (the deliberation steps ask for one
    # state; the training of the learned utility model, for several)
    assert {int(match.group(2)) for match in predictions} == {2}
    rows = Counter(int(match.group(1)) for match in predictions)
    assert rows.most_common(1)[0][0] in candidates
    assert all(size % min(candidates) == 0 for size in rows)


@pytest.mark.req("WM-1")
def test_world_model_learned_during_operation_predicts_the_effect_of_actions(split_run):
    world_model = world_model_of(split_run)
    log = split_run.run.log
    trained = log.find(f"[{world_model}]: Learner trained with new episodes")
    assert trained >= 0, "The world model was not trained during the run"
    # After the training, the predictions used by the deliberation come from the learned model
    after = log[trained:]
    assert f"[{world_model}]: Data for prediction" in after
    assert f"[{world_model}]: No predictions were made by the learner" not in after
    # Its prediction error (mean absolute error on the perceptions of the latest episodes, each time it is
    # evaluated) is lower than that of predicting no change, which ignores the action
    errors = split_run.table("world_model_success_0.txt")
    errors = errors[errors["World_Model"] == world_model]["Success"]
    assert len(errors) > 0
    episodes = split_run.dataset
    no_change = (episodes[PERCEPTION] - episodes[OLD_PERCEPTION]).abs().mean()
    assert (errors < no_change).all(), f"Prediction errors {list(errors)}, no change {no_change:.4f}"
