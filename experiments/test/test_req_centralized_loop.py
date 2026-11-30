"""
Requirement tests of the centralized main loop (``main_loop.MainLoop``) on a reduced fruit shop experiment.

The fruit shop experiment (``fruit_shop_launch.py`` with ``fruit_shop_experiment.yaml``, discrete events) is
run twice, once per module, with a fixed seed:

- **standard run**: the experiment YAML with 300 iterations and the reward stages of the simulator moved to
  iterations 20/120/150 (instead of 1000/5000/6000), so that the place-fruit and classify-fruit missions give
  rewards within the run. Softmax selection, as in the YAML.
- **modified run**: the same, plus some changes in the configuration: selection by maximum activation, the
  weight of the novelty need doubled (0.1 -> 0.2), and the confidence thresholds of internal effectance and
  prospection lowered to 0.2, so that top-down sub-goals appear within 300 iterations.

Both runs keep the output files of the YAML (except the saved models) and add the C-node content and sub-goal
files of ``core.file`` and two output files defined here (``FileLoopTrace`` and ``FileCNodeCompetence``).
The main loop loads them by class name, so the test directory is added to ``PYTHONPATH`` while the
experiments run.

The console log is used only where no output file shows the behaviour: the policy chosen by the selection
(``Selected policy =>``, since the main loop keeps the policy actually executed, which differs when the
novelty policy runs another one), the softmax probabilities, and the actions received by the simulator.
"""

import json
import math
import os
import re
from collections import Counter
from pathlib import Path

import pytest

from cognitive_node_interfaces.msg import Activation
from core.file import File, FileFromTopics
from experiment_runner import run_experiment

LAUNCH = "fruit_shop_launch.py"
EXPERIMENT = "fruit_shop_experiment.yaml"
SEED = 1
ITERATIONS = 300
STAGES = {"stage0": 20, "stage1": 120, "stage2": 150}
TIMEOUT = 400
THRESHOLD = 0.01  # Activation threshold of the main loop (CognitiveProcess.activation_threshold)
TOLERANCE = 1e-4
TEST_DIR = Path(__file__).resolve().parent
EXTERNAL_EFFECT_POLICY = "external_effect_policy"
EFFECTANCE_POLICY = "effectance_policy"
NOVELTY_POLICY = "novelty_policy"


# ------------------------------------------------------------------------------------------------------------
# Output files of the main loop defined by these tests
# ------------------------------------------------------------------------------------------------------------

def _activations(ltm_state):
    """{node type: {node name: activation}} of an LTM snapshot of the main loop."""
    return {
        node_type: {name: data.get("activation") for name, data in nodes.items()}
        for node_type, nodes in (ltm_state or {}).items()
    }


def _last_rewards(reward_list):
    """Rewards of the last row of an episode, {goal or drive: reward}."""
    if isinstance(reward_list, list):
        reward_list = reward_list[-1] if reward_list else {}
    return {name: float(value) for name, value in (reward_list or {}).items()}


class FileLoopTrace(File):
    """
    One JSON line per iteration of the main loop: the iteration, the world model, the executed policy, the
    activations that the selection read (``before``, the LTM snapshot taken just before selecting) and those
    after the execution (``after``), the rewards of the iteration, the policies left for the next selection
    (``next_pool``) and the P-nodes updated in the iteration. It must go before ``FilePNodesSuccess`` in the
    files list, because that file clears the record of P-node updates.
    """

    def write(self):
        node = self.node
        episode = node.current_episode
        row = {
            "iteration": node.iteration,
            "world": node.current_world,
            "policy": node.current_policy,
            "before": _activations(episode.old_ltm_state),
            "after": _activations(episode.ltm_state),
            "rewards": _last_rewards(episode.reward_list),
            "next_pool": list(node.policies_to_test),
            "pnode_updates": {name: ok for name, ok in node.pnodes_success.items() if ok is not None},
            "n_cnodes": node.n_cnodes,
        }
        self._write_file(json.dumps(row, default=float) + "\n")


class FileCNodeCompetence(FileFromTopics):
    """
    The metacognitive parameters (competence, number of recorded executions) that each C-node publishes with
    its
    activation, one row each time they change.
    """

    def __init__(self, ident, file_name, node, **params):
        super().__init__(ident, file_name, node, **params)
        self.last = {}

    def write_header(self):
        super().write_header()
        self._write_file("Iteration\tCNode\tCompetence\tSamples\n")

    def write(self):
        super().write()
        for cnode in self.node.LTM_cache.get("CNode", {}):
            if cnode not in self.subscriptions:
                self.subscriptions[cnode] = self.node.create_subscription(
                    Activation, f"cognitive_node/{cnode}/activation", self.activation_callback, 1,
                    callback_group=self.node.cbgroup_client,
                )

    def activation_callback(self, msg):
        meta = msg.metacognitive_params
        params = dict(zip(meta.parameter_names, meta.parameter_values))
        if "sample_count" not in params:
            return
        values = (round(params.get("competence", 0.0), 6), int(params["sample_count"]))
        if self.last.get(msg.node_name) != values:
            self.last[msg.node_name] = values
            self.queue_row(f"{self.node.iteration}\t{msg.node_name}\t{values[0]}\t{values[1]}\n")


# ------------------------------------------------------------------------------------------------------------
# Runs
# ------------------------------------------------------------------------------------------------------------

def _reduce(config):
    """The reduced experiment: fewer iterations, earlier reward stages, the output files of these tests."""
    config["Experiment"]["parameters"]["iterations"] = ITERATIONS
    config["DiscreteEventSimulator"]["Stages"] = dict(STAGES)
    files = [item for item in config["LTM"]["Files"] if item["id"] != "save_models"]
    position = [item["id"] for item in files].index("pnodes_success")
    files.insert(position, {"id": "loop_trace", "class": f"{Path(__file__).stem}.FileLoopTrace",
                            "file": "loop_trace.jsonl"})
    files += [
        {"id": "cnodes_content", "class": "core.file.FileCNodesContent", "file": "cnodes_content.txt",
         "parameters": {"save_interval": 0}},
        {"id": "subgoals", "class": "core.file.FileSubgoalEvents", "file": "subgoals.txt"},
        {"id": "competence", "class": f"{Path(__file__).stem}.FileCNodeCompetence", "file": "competence.txt"},
    ]
    config["LTM"]["Files"] = files


def _node(config, node_type, name):
    return next(item for item in config["LTM"]["Nodes"][node_type] if item["name"] == name)


def _modify(config):
    """The modified experiment: max selection, novelty weight 0.2, lower effectance/prospection thresholds."""
    _reduce(config)
    config["Experiment"]["parameters"]["softmax_selection"] = False
    _node(config, "RobotPurpose", "novelty_need")["parameters"]["weight"] = 0.2
    _node(config, "Drive", "effectance_drive")["parameters"]["min_confidence"] = 0.2
    _node(config, "Policy", EFFECTANCE_POLICY)["parameters"]["confidence"] = 0.2
    _node(config, "Drive", "prospection_drive")["parameters"].update(min_pnode_rate=0.2, min_goal_rate=0.2)


def _table(text):
    """Rows of a tab-separated output file as dictionaries."""
    lines = [line for line in text.splitlines() if line]
    if not lines:
        return []
    header = lines[0].split("\t")
    return [dict(zip(header, line.split("\t"))) for line in lines[1:]]


class LoopRun:
    """A finished run with its output files parsed."""

    def __init__(self, run):
        self.run = run
        self.config = run.config
        self.rows = [json.loads(line) for line in run.read("loop_trace_0.jsonl").splitlines() if line]
        self.at = {row["iteration"]: row for row in self.rows}
        self.selected = re.findall(r"\[main_loop\]: Selected policy => (\S+) \(", run.log)
        self.edges = {}  # (node type, name) -> [(neighbor name, neighbor type)]
        for row in _table(run.read("neighbors_full_0.txt")):
            key = (row["NodeType"], row["NodeName"])
            self.edges.setdefault(key, [])
            if row.get("NeighborName"):
                self.edges[key].append((row["NeighborName"], row["NeighborType"]))
        self.first_seen = {}  # (node type, name) -> first iteration in which the main loop saw it
        for row in self.rows:
            for snapshot in ("before", "after"):
                for node_type, nodes in row[snapshot].items():
                    for name in nodes:
                        self.first_seen.setdefault((node_type, name), row["iteration"])

    def nodes(self, node_type):
        """Names of the nodes of a type in the LTM at the end of the run."""
        return sorted(name for kind, name in self.edges if kind == node_type)

    def neighbors(self, node_type, name, of_type):
        return [neighbor for neighbor, kind in self.edges.get((node_type, name), []) if kind == of_type]

    def policies_of(self, cnode):
        """Policies that have the C-node as neighbor (the skill of the C-node)."""
        return [name for (kind, name), links in self.edges.items()
                if kind == "Policy" and (cnode, "CNode") in links]

    def declared(self, node_type):
        return [item["name"] for item in self.config["LTM"]["Nodes"].get(node_type, [])]

    def learned(self, node_type):
        """Nodes of a type that are in the LTM at the end and were not declared in the configuration."""
        return [name for name in self.nodes(node_type) if name not in self.declared(node_type)]

    def platform_policies(self):
        """Policies that execute an action of the simulator (they call its executed policy service)."""
        service = self.config["Control"]["executed_policy_service"]
        return [item["name"] for item in self.config["LTM"]["Nodes"]["Policy"]
                if item.get("parameters", {}).get("service_name") == service]

    def selections(self):
        """(row, selected policy, activated candidates) of each iteration, as the selection saw them."""
        pool = None
        for row, selected in zip(self.rows, self.selected):
            activations = row["before"]["Policy"]
            candidates = pool if pool else list(activations)
            active = {name: activations[name] for name in candidates
                      if name in activations and activations[name] > THRESHOLD}
            yield row, selected, active
            pool = row["next_pool"]

    def trigger_rows(self, node_type, name):
        """Rows of the iterations that can have created a node: its first sight and the one before."""
        first = self.first_seen[(node_type, name)]
        return [self.at[i] for i in (first - 1, first) if i in self.at]


def _start(tmp_path_factory, name, edit):
    path = os.environ.get("PYTHONPATH")
    with pytest.MonkeyPatch.context() as patch:
        patch.setenv("PYTHONPATH", os.pathsep.join([str(TEST_DIR)] + ([path] if path else [])))
        patch.setenv("PYTHONDONTWRITEBYTECODE", "1")  # The system imports this module: no __pycache__ here
        run = run_experiment(LAUNCH, EXPERIMENT, tmp_path_factory.mktemp(name), edit=edit, timeout=TIMEOUT,
                             seed=SEED)
    result = LoopRun(run)
    if run.timed_out or len(result.rows) != ITERATIONS:
        tail = "\n".join(run.log.splitlines()[-30:])
        pytest.fail(f"The {name} run did not finish its {ITERATIONS} iterations (timed out: {run.timed_out}, "
                    f"iterations written: {len(result.rows)}). End of the log:\n{tail}")
    return result


@pytest.fixture(scope="module")
def standard(tmp_path_factory):
    return _start(tmp_path_factory, "fruit_shop_standard", _reduce)


@pytest.fixture(scope="module")
def modified(tmp_path_factory):
    return _start(tmp_path_factory, "fruit_shop_modified", _modify)


# ------------------------------------------------------------------------------------------------------------
# Helpers on the runs
# ------------------------------------------------------------------------------------------------------------

def _drives_of(lrun, goal):
    return lrun.neighbors("Goal", goal, "Drive")


def _base_goal(goal):
    return goal.split("_dup_")[0]


def _rewarded(row, names):
    return any(row["rewards"].get(name, 0.0) > THRESHOLD for name in names)


def _creation_cause(lrun, cnode):
    """
    How a learned C-node was created: "effect" if the external effects policy ran when it appeared, "reward"
    if
    its policy ran and its goal (or the goal it duplicates, or the drive of its goal) gave a reward, else
    None.
    """
    goal = lrun.neighbors("CNode", cnode, "Goal")[0]
    rewarding = {goal, _base_goal(goal), *_drives_of(lrun, goal), *_drives_of(lrun, _base_goal(goal))}
    policies = lrun.policies_of(cnode)
    for row in lrun.trigger_rows("CNode", cnode):
        if row["policy"] in policies and _rewarded(row, rewarding):
            return "reward"
    for row in lrun.trigger_rows("CNode", cnode):
        if row["policy"] == EXTERNAL_EFFECT_POLICY:
            return "effect"
    return None


def _drive_and_its_goals(lrun, drive):
    return {drive, *[goal for goal in lrun.nodes("Goal") if drive in _drives_of(lrun, goal)]}


def _created_by_a_reward_of_its_drive(lrun, goal):
    return any(_rewarded(row, _drives_of(lrun, goal)) for row in lrun.trigger_rows("Goal", goal))


def _goals_learned_from_drives(lrun):
    return [goal for goal in lrun.learned("Goal") if _drives_of(lrun, goal)]


def _effect_goals(lrun):
    return [goal for goal in lrun.learned("Goal") if goal.startswith("effect_") and "_dup_" not in goal]


# ------------------------------------------------------------------------------------------------------------
# EXP-1: "Experiments are declarative. A configuration file specifies the simulated or real world, the
# purposes and the initial contents of the LTM, including innate knowledge, and a ROS 2 launch file
# instantiates the system."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("EXP-1", "PROC-1")
def test_launch_file_runs_the_configured_experiment_to_its_end(standard):
    assert standard.run.returncode == 0
    assert not standard.run.timed_out
    assert [row["iteration"] for row in standard.rows] == list(range(1, ITERATIONS + 1))
    assert all(row["world"] == "FRUIT_SHOP" for row in standard.rows)


@pytest.mark.req("EXP-1")
def test_every_node_declared_in_the_configuration_is_in_the_ltm(standard):
    for node_type, items in standard.config["LTM"]["Nodes"].items():
        for item in items:
            assert (node_type, item["name"]) in standard.edges, (node_type, item["name"])


@pytest.mark.req("EXP-1")
def test_innate_links_declared_in_the_configuration_are_in_the_ltm(standard):
    checked = 0
    for node_type, items in standard.config["LTM"]["Nodes"].items():
        for item in items:
            for neighbor in item.get("parameters", {}).get("neighbors", []):
                link = (neighbor["name"], neighbor["node_type"])
                assert link in standard.edges[(node_type, item["name"])], (node_type, item["name"], link)
                checked += 1
    assert checked >= 20


@pytest.mark.req("EXP-1")
def test_simulated_world_follows_the_configuration(standard):
    # The perceptions of the world are the ones declared, and every episode carries them
    dataset_header = standard.run.read("dataset_0.csv").splitlines()[0].split("\t")
    for perception in standard.declared("Perception"):
        assert any(label.startswith(f"perception:{perception}:") for label in dataset_header), perception
    # The world is reset every `trials` iterations, or earlier when a terminal mission is satisfied
    trials = standard.config["Experiment"]["parameters"]["trials"]
    rows = _table(standard.run.read("trials_0.txt"))
    assert rows
    for row in rows:
        assert int(row["Iterations"]) <= trials
        assert int(row["Iterations"]) == trials or row["Success"] == "True", row
    # The reward stages of the simulator are those of the configuration: the place-fruit mission rewards only
    # after stage0, and the classify-fruit mission only after stage2
    place = _drive_and_its_goals(standard, "place_fruit_drive")
    classify = _drive_and_its_goals(standard, "classify_fruit_drive")
    place_rewards = [row["iteration"] for row in standard.rows if _rewarded(row, place)]
    classify_rewards = [row["iteration"] for row in standard.rows if _rewarded(row, classify)]
    assert place_rewards and min(place_rewards) > STAGES["stage0"]
    assert all(iteration > STAGES["stage2"] for iteration in classify_rewards)


@pytest.mark.req("EXP-1", "MOT-7")
def test_changing_the_configuration_changes_the_system(standard, modified):
    # The weight of the novelty need (0.1 -> 0.2) is its activation, and that of the innate novelty skill
    for lrun, weight in ((standard, 0.1), (modified, 0.2)):
        for row in lrun.rows:
            assert row["before"]["RobotPurpose"]["novelty_need"] == pytest.approx(weight, abs=TOLERANCE)
            assert row["before"]["Policy"][NOVELTY_POLICY] == pytest.approx(weight, abs=TOLERANCE)
    # Softmax selection in the standard run, selection by maximum activation in the modified one
    assert len(standard.run.log_lines("Softmax selection:")) == ITERATIONS
    assert not modified.run.log_lines("Softmax selection:")
    # Lower effectance thresholds: top-down sub-goals appear only in the modified run
    assert not [goal for goal in standard.nodes("Goal") if goal.startswith("reach_pnode_")]
    assert [goal for goal in modified.nodes("Goal") if goal.startswith("reach_pnode_")]


# ------------------------------------------------------------------------------------------------------------
# LTM-2: "There is no central executive. Each knowledge element computes its own activation from the
# activations of the elements linked to it. A contextual selection process chooses the skill to execute from
# the resulting activations."
# LTM-4: "Activation flows from drives to goals, from goals to C-nodes (together with the active P-node and
# world model), and from C-nodes to the associated skill, which is a policy or a utility model."
# ------------------------------------------------------------------------------------------------------------

def _activation_rule_checks(lrun):
    """(node, iteration, follows the rule) for each activation of the LTM snapshots read by the main loop."""
    purposes = lrun.config["LTM"]["Nodes"]["RobotPurpose"]
    weights = {item["name"]: item["parameters"]["weight"] for item in purposes}
    for row in lrun.rows:
        for snapshot in ("before", "after"):
            act = row[snapshot]
            for purpose, value in act["RobotPurpose"].items():
                yield purpose, row["iteration"], abs(value - weights[purpose]) <= TOLERANCE
            for drive, value in act["Drive"].items():
                top = max(act["RobotPurpose"][p] for p in lrun.neighbors("Drive", drive, "RobotPurpose"))
                yield drive, row["iteration"], -TOLERANCE <= value <= top + TOLERANCE
            for goal, value in act["Goal"].items():
                drives = _drives_of(lrun, goal)
                if drives:
                    yield goal, row["iteration"], value >= max(act["Drive"][d] for d in drives) - TOLERANCE
            for cnode, value in act["CNode"].items():
                product = math.prod(act[kind][neighbor] for neighbor, kind in lrun.edges[("CNode", cnode)])
                yield cnode, row["iteration"], abs(product - value) <= TOLERANCE
            for policy, value in act["Policy"].items():
                cnodes = [c for c in lrun.neighbors("Policy", policy, "CNode") if c in act["CNode"]]
                expected = max([act["CNode"][c] for c in cnodes], default=0.0)
                yield policy, row["iteration"], abs(expected - value) <= TOLERANCE


@pytest.mark.req("LTM-2", "LTM-4")
def test_each_node_computes_its_activation_from_its_linked_nodes(standard, modified):
    # Purpose: its weight. Drive: purpose activation times its own evaluation, so in [0, purpose activation].
    # Goal: at least the activation of its drives. C-node: product of its world model, goal and P-node.
    # Policy: maximum of its C-nodes. Checked in every snapshot of the LTM read by the main loop. Each node
    # publishes its activation on its own, so a snapshot can catch a node just before it reacts to a change of
    # its inputs (seen once in iteration 1): a few mismatches out of thousands of values are tolerated.
    for lrun in (standard, modified):
        checks = list(_activation_rule_checks(lrun))
        mismatches = [(node, iteration) for node, iteration, ok in checks if not ok]
        assert len(checks) > 10000
        assert len(mismatches) <= len(checks) * 0.002, mismatches[:20]


@pytest.mark.req("LTM-4", "MOT-7")
def test_innate_novelty_chain_propagates_activation_from_purpose_to_skill(standard):
    weight = _node(standard.config, "RobotPurpose", "novelty_need")["parameters"]["weight"]
    for row in standard.rows:
        act = row["before"]
        chain = [act["RobotPurpose"]["novelty_need"], act["Drive"]["novelty_drive"],
                 act["Goal"]["novelty_goal"], act["CNode"]["novelty_cnode"], act["Policy"][NOVELTY_POLICY]]
        assert chain == pytest.approx([weight] * 5, abs=TOLERANCE), row["iteration"]


@pytest.mark.req("LTM-4", "CN-1")
def test_selected_learned_skill_is_activated_through_cnode_goal_pnode_and_world_model(standard, modified):
    for lrun in (standard, modified):
        platform = lrun.platform_policies()
        checked = 0
        for row, selected, _ in lrun.selections():
            act = row["before"]
            if selected not in platform or act["Policy"][selected] <= THRESHOLD:
                continue
            chains = [
                cnode for cnode in lrun.neighbors("Policy", selected, "CNode")
                if act["CNode"].get(cnode, 0.0) > THRESHOLD
                and all(act[kind][name] > THRESHOLD for name, kind in lrun.edges[("CNode", cnode)])
            ]
            assert chains, (row["iteration"], selected)
            checked += 1
        assert checked >= 10


@pytest.mark.req("LTM-2", "PROC-2")
def test_softmax_selection_uses_the_activations_published_by_the_skills(standard):
    temperature = standard.config["Experiment"]["parameters"]["softmax_temperature"]
    logged = []
    for line in standard.run.log_lines("Softmax selection:"):
        probabilities = line.split("Probabilities:", 1)[1]
        logged.append({name: float(value) for name, value in
                       re.findall(r"'(\w+)': (?:np\.float64\()?([-0-9.eE+]+)", probabilities)})
    assert len(logged) == ITERATIONS == len(standard.selected)
    checked = 0
    for (row, selected, active), probabilities in zip(standard.selections(), logged):
        if not active:
            continue
        assert selected in active, (row["iteration"], selected, active)
        assert set(probabilities) == set(active), row["iteration"]
        top = max(active.values()) / temperature
        total = sum(math.exp(value / temperature - top) for value in active.values())
        for name, value in active.items():
            expected = math.exp(value / temperature - top) / total
            assert probabilities[name] == pytest.approx(expected, abs=1e-3), (row["iteration"], name)
        checked += 1
    assert checked >= ITERATIONS * 0.9


# ------------------------------------------------------------------------------------------------------------
# PROC-2: "Skill selection reads the activations of the skills registered in the LTM and triggers the most
# activated one. A softmax rule over activations may be used instead, to keep selection exploratory."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("PROC-2")
def test_max_selection_triggers_the_most_activated_skill(modified):
    # The centralized loop leaves out, for a while, policies that produced no perceptual change (known UGLY
    # HACK,
    # tareas_pendientes.md §1 #18): the candidates are the remaining policies registered in the LTM.
    assert len(modified.selected) == ITERATIONS
    checked = 0
    for row, selected, active in modified.selections():
        pool = active or row["before"]["Policy"]
        best = max(zip(pool.values(), pool.keys()))
        if best[0] <= 0:
            continue  # No activated skill: the loop picks one at random
        assert selected == best[1], (row["iteration"], selected, best)
        assert set(row["before"]["Policy"]) == set(modified.nodes("Policy"))
        checked += 1
    assert checked >= ITERATIONS * 0.9


# ------------------------------------------------------------------------------------------------------------
# MOT-1: "The motivational system has two levels. The upper level holds the robot's purposes: needs (...) and
# missions (...). Each purpose has an associated drive and a priority weight. The lower level holds
# domain-dependent goals, whose achievement contributes to satisfying the purposes."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("MOT-1")
def test_purposes_are_needs_and_missions_with_a_drive_and_a_weight(standard):
    purposes = standard.config["LTM"]["Nodes"]["RobotPurpose"]
    assert {item["parameters"]["purpose_type"] for item in purposes} == {"Need", "Mission"}
    with_drive = [item for item in purposes if item["parameters"].get("drive_id")]
    assert {item["parameters"]["purpose_type"] for item in with_drive} == {"Need", "Mission"}
    for item in with_drive:
        drive = item["parameters"]["drive_id"]
        assert ("Drive", drive) in standard.edges
        assert item["name"] in standard.neighbors("Drive", drive, "RobotPurpose")
        for row in standard.rows:
            assert row["before"]["RobotPurpose"][item["name"]] == pytest.approx(item["parameters"]["weight"],
                                                                                abs=TOLERANCE)


@pytest.mark.req("MOT-1", "GOAL-4")
def test_domain_goals_learned_for_missions_are_linked_to_their_drive_and_domain(standard):
    missions = {item["parameters"]["drive_id"] for item in standard.config["LTM"]["Nodes"]["RobotPurpose"]
                if item["parameters"]["purpose_type"] == "Mission"}
    goals = [goal for goal in _goals_learned_from_drives(standard)
             if set(_drives_of(standard, goal)) & missions]
    assert goals
    for goal in goals:
        assert standard.neighbors("Goal", goal, "WorldModel") == ["FRUIT_SHOP"], goal


# ------------------------------------------------------------------------------------------------------------
# MOT-4: "Rewards obtained from goals trigger the creation and learning of contextual knowledge: C-nodes,
# P-nodes and goals."
# CN-3: "C-nodes are built autonomously from experience, and their meaning derives from their network of
# associations."
# GOAL-1: "Goals are not predefined: they are discovered through interaction."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("MOT-4")
def test_rewards_trigger_the_creation_of_goals_cnodes_and_pnodes(standard):
    causes = {cnode: _creation_cause(standard, cnode) for cnode in standard.learned("CNode")}
    rewarded = [cnode for cnode, cause in causes.items() if cause == "reward"]
    assert rewarded
    for cnode in rewarded:
        goal = standard.neighbors("CNode", cnode, "Goal")[0]
        pnode = standard.neighbors("CNode", cnode, "PNode")[0]
        assert pnode in standard.learned("PNode")
        # The P-node appears together with its C-node, and the goal no later
        assert standard.first_seen[("PNode", pnode)] == standard.first_seen[("CNode", cnode)]
        assert standard.first_seen[("Goal", goal)] <= standard.first_seen[("CNode", cnode)]
    # A reward from a mission drive with no goal yet creates a goal for that drive
    for goal in _goals_learned_from_drives(standard):
        if "_dup_" in goal:
            continue
        assert _created_by_a_reward_of_its_drive(standard, goal), goal
    assert [goal for goal in _goals_learned_from_drives(standard) if "_dup_" not in goal]


@pytest.mark.req("CN-3", "MOT-4")
def test_cnodes_are_built_autonomously_from_experience(standard, modified):
    for lrun in (standard, modified):
        learned = lrun.learned("CNode")
        assert len(learned) >= 3
        for cnode in learned:
            assert lrun.first_seen[("CNode", cnode)] > 1, cnode
            assert _creation_cause(lrun, cnode) in ("reward", "effect"), cnode
            # Its links are those of the experience that created it: the skill executed, and its own P-node
            assert len(lrun.policies_of(cnode)) == 1
            assert lrun.policies_of(cnode)[0] in lrun.platform_policies()
            assert cnode.endswith(f"__{lrun.policies_of(cnode)[0]}")


@pytest.mark.req("GOAL-1")
def test_goals_are_discovered_through_interaction(standard):
    declared_drives = {link["name"] for item in standard.config["LTM"]["Nodes"]["Goal"]
                       for link in item["parameters"].get("neighbors", [])}
    missions = [item["parameters"]["drive_id"] for item in standard.config["LTM"]["Nodes"]["RobotPurpose"]
                if item["parameters"]["purpose_type"] == "Mission"]
    # No goal of the missions is declared: the configuration has none to start with
    assert not set(missions) & declared_drives
    learned = standard.learned("Goal")
    assert len(learned) >= 3
    for goal in learned:
        assert standard.first_seen[("Goal", goal)] > 1, goal
    # A goal of a mission was discovered after a reward of its drive
    assert any(set(_drives_of(standard, goal)) & set(missions)
               and _created_by_a_reward_of_its_drive(standard, goal) for goal in learned)


# ------------------------------------------------------------------------------------------------------------
# MOT-5: "Intrinsic motivations support exploration and the discovery of goals. They include novelty, internal
# effectance, the production of external effects, prospection and competence. Sub-goals are generated top-
# down, through internal effectance towards previously learned goals, and bottom-up, through prospection over
# learned perceptual and contextual structures."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("MOT-5")
def test_novelty_explores_every_platform_action_systematically(standard):
    novelty = _node(standard.config, "Policy", NOVELTY_POLICY)["parameters"]
    eligible = [name for name in standard.declared("Policy")
                if name not in novelty["exclude_list"] and name != NOVELTY_POLICY]
    assert sorted(eligible) == sorted(standard.platform_policies())
    executed = [row["policy"] for row, selected, _ in standard.selections() if selected == NOVELTY_POLICY]
    assert len(executed) >= len(eligible)
    # Each round of the novelty policy runs every eligible action once, in a shuffled order
    for start in range(0, len(executed) - len(eligible) + 1, len(eligible)):
        assert sorted(executed[start:start + len(eligible)]) == sorted(eligible), start


@pytest.mark.req("MOT-5", "GOAL-1")
def test_external_effects_create_goals_for_the_discovered_effects(standard):
    goals = _effect_goals(standard)
    assert len(goals) >= 2
    perceptions = standard.declared("Perception")
    for goal in goals:
        sensor = standard.neighbors("Goal", goal, "Perception")
        assert len(sensor) == 1 and sensor[0] in perceptions and goal.startswith(f"effect_{sensor[0]}_"), goal
        assert standard.neighbors("Goal", goal, "WorldModel") == ["FRUIT_SHOP"]
        triggers = [row for row in standard.trigger_rows("Goal", goal)
                    if row["policy"] == EXTERNAL_EFFECT_POLICY]
        assert triggers, goal
        assert triggers[0]["before"]["Drive"]["external_effects_drive"] > THRESHOLD


@pytest.mark.req("MOT-5")
def test_competence_activates_goals_that_no_drive_or_goal_activates(standard):
    assert _node(standard.config, "RobotPurpose", "competence_need")["class_name"].endswith("Competence")
    unlinked = [goal for goal in standard.nodes("Goal")
                if not _drives_of(standard, goal) and not standard.neighbors("Goal", goal, "Goal")]
    assert unlinked
    # GoalRecreateEffect computes 0 without goal neighbors: a positive activation is the override of
    # Competence
    activated = [goal for goal in unlinked
                 if any(row["before"]["Goal"].get(goal, 0.0) > THRESHOLD for row in standard.rows)]
    assert activated


@pytest.mark.req("MOT-5", "GOAL-4")
def test_internal_effectance_creates_top_down_subgoals_towards_learned_goals(modified):
    rows = _table(modified.run.read("subgoals_0.txt"))
    assert rows
    for row in rows:
        subgoal, pnode = row["Subgoal"], row["PNode"]
        assert modified.neighbors("Goal", subgoal, "PNode") == [pnode]
        # The sub-goal leads to the goals that the P-node already serves through its C-nodes
        served = {modified.neighbors("CNode", cnode, "Goal")[0] for (kind, cnode) in modified.edges
                  if kind == "CNode" and pnode in modified.neighbors("CNode", cnode, "PNode")}
        parents = modified.neighbors("Goal", subgoal, "Goal")
        assert parents and set(parents) <= served, (subgoal, parents, served)
        assert set(row["ParentGoals"].split("|")) == set(parents)
        triggers = [r for r in modified.trigger_rows("Goal", subgoal) if r["policy"] == EFFECTANCE_POLICY]
        assert triggers, subgoal
        assert triggers[0]["before"]["Drive"]["effectance_drive"] > THRESHOLD


# ------------------------------------------------------------------------------------------------------------
# MOT-7: "Drive management and goal management are distributed functions of the motivational nodes: each drive
# and purpose evaluates its own satisfaction; priorities between purposes are set by their weights; the active
# goals are those of the current domain whose activation exceeds a threshold."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("MOT-7")
def test_each_drive_evaluates_its_own_satisfaction(standard):
    weight = _node(standard.config, "RobotPurpose", "place_fruit_mission")["parameters"]["weight"]
    # Before stage0 the simulator reports the place-fruit mission as achieved: its drive is satisfied (0)
    for row in standard.rows[:STAGES["stage0"] - 1]:
        for snapshot in ("before", "after"):
            assert row[snapshot]["Drive"]["place_fruit_drive"] == pytest.approx(0.0, abs=TOLERANCE)
    # In stage1 the fruit must be placed: the drive becomes unsatisfied, up to the weight of its mission
    stage1 = [row["before"]["Drive"]["place_fruit_drive"] for row in standard.rows
              if STAGES["stage0"] < row["iteration"] <= STAGES["stage1"]]
    assert max(stage1) == pytest.approx(weight, abs=0.05)


@pytest.mark.req("MOT-7")
def test_purpose_weights_set_the_priority_of_their_drives(standard):
    purposes = [item["parameters"] for item in standard.config["LTM"]["Nodes"]["RobotPurpose"]]
    weights = {item["drive_id"]: item["weight"] for item in purposes if item.get("drive_id")}
    for row in standard.rows:
        for drive, weight in weights.items():
            assert row["before"]["Drive"][drive] <= weight + TOLERANCE, (row["iteration"], drive)
    # The novelty drive, always unsatisfied, keeps the low priority of its need below the unsatisfied mission
    novelty = [row["before"]["Drive"]["novelty_drive"] for row in standard.rows]
    assert novelty == pytest.approx([weights["novelty_drive"]] * ITERATIONS, abs=TOLERANCE)
    assert all(row["before"]["Drive"]["classify_fruit_drive"] > row["before"]["Drive"]["novelty_drive"]
               for row in standard.rows)


@pytest.mark.req("MOT-7")
def test_active_goals_are_those_above_the_activation_threshold(standard):
    # The main loop asks for the reward of the active goals only (with one world model, all goals are of the
    # current domain)
    for row in standard.rows:
        active = {goal for goal, value in row["before"]["Goal"].items() if value > THRESHOLD}
        asked = {name for name in row["rewards"] if name in row["before"]["Goal"]}
        assert asked == active, row["iteration"]
    assert any(value <= THRESHOLD for row in standard.rows for value in row["before"]["Goal"].values())


# ------------------------------------------------------------------------------------------------------------
# GOAL-4: "Goals form a structure in which each goal is linked to the drives it satisfies or to the goals it
# is a step towards (sub-goals)."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("GOAL-4")
def test_goals_learned_from_drive_rewards_are_linked_to_their_drive(standard):
    goals = _goals_learned_from_drives(standard)
    assert goals
    for goal in goals:
        if "_dup_" in goal:
            # A duplicate satisfies the same drives as the goal it duplicates
            assert _drives_of(standard, goal) == _drives_of(standard, _base_goal(goal)), goal
        else:
            assert _created_by_a_reward_of_its_drive(standard, goal), goal


@pytest.mark.req("GOAL-4")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #44: the goals that "
                   "PolicyEffectanceExternal creates for external effects are linked to no drive and no goal")
def test_every_goal_is_linked_to_a_drive_or_to_a_goal(standard):
    unlinked = [goal for goal in standard.nodes("Goal")
                if not _drives_of(standard, goal) and not standard.neighbors("Goal", goal, "Goal")]
    assert unlinked == []


# ------------------------------------------------------------------------------------------------------------
# CN-1: "A C-node links a world model (the domain), a goal, a P-node (the perceptual context) and a skill: a
# policy for reactive decisions, or a utility model for deliberative decisions."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("CN-1")
def test_every_cnode_links_a_world_model_a_goal_a_pnode_and_a_policy(standard, modified):
    for lrun in (standard, modified):
        cnodes = lrun.nodes("CNode")
        assert len(lrun.learned("CNode")) >= 3
        for cnode in cnodes:
            kinds = Counter(kind for _, kind in lrun.edges[("CNode", cnode)])
            assert kinds == Counter({"WorldModel": 1, "Goal": 1, "PNode": 1}), (cnode, kinds)
            assert len(lrun.policies_of(cnode)) == 1, cnode


@pytest.mark.req("CN-1")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #43: FileCNodesContent looks for the "
                   "policy among the neighbors of the C-node, where it never is: column always empty")
def test_cnode_content_file_names_the_policy_of_each_cnode(standard):
    rows = _table(standard.run.read("cnodes_content_0.txt"))
    assert {row["Ident"] for row in rows} == set(standard.nodes("CNode"))
    for row in rows:
        assert row["Policy"] == standard.policies_of(row["Ident"])[0], row["Ident"]


# ------------------------------------------------------------------------------------------------------------
# PN-3 (implemented part): "Perceptual classes are updated after the execution of a skill, according to its
# success" - after each skill execution in the centralized loop.
# PROC-4 (implemented part): "When a skill finishes, the P-nodes, goals and C-nodes involved are updated
# according to its success" - in the centralized loop.
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("PN-3", "PROC-4")
def test_pnodes_of_the_executed_skill_are_updated_according_to_its_success(standard):
    updates = _table(standard.run.read("pnodes_success_0.txt"))
    assert updates
    traced = sorted((iteration, pnode, str(ok)) for iteration, row in standard.at.items()
                    for pnode, ok in row["pnode_updates"].items())
    assert traced == sorted((int(u["Iteration"]), u["Ident"], u["Success"]) for u in updates)
    cnode_of = {standard.neighbors("CNode", cnode, "PNode")[0]: cnode for cnode in standard.nodes("CNode")}
    for update in updates:
        row = standard.at[int(update["Iteration"])]
        cnode = cnode_of[update["Ident"]]
        goal = standard.neighbors("CNode", cnode, "Goal")[0]
        # Only the P-nodes of the C-nodes of the skill just executed are updated
        assert row["policy"] in standard.policies_of(cnode), update
        if update["Ident"] not in row["before"]["PNode"]:
            # P-node created in this iteration, with its first point
            assert update["Success"] == "True" and _creation_cause(standard, cnode) == "reward", update
        else:
            # A point if the goal of the C-node gave a reward, an anti-point otherwise
            assert (update["Success"] == "True") == _rewarded(row, [goal]), update
    assert {u["Success"] for u in updates} == {"True", "False"}


@pytest.mark.req("PROC-4")
def test_goals_learned_by_the_loop_are_updated_with_successes_and_failures(standard):
    samples = Counter((row["Ident"], float(row["confidence"]) > 0)
                      for row in _table(standard.run.read("goals_content_0.txt")))
    goals = [goal for goal in _goals_learned_from_drives(standard)
             if standard.first_seen[("Goal", goal)] <= ITERATIONS - 50]
    assert goals
    for goal in goals:
        assert samples[(goal, True)] >= 1 and samples[(goal, False)] >= 1, goal


@pytest.mark.req("PROC-4")
def test_cnodes_record_the_success_of_their_skill(standard):
    last = {}
    for row in _table(standard.run.read("competence_0.txt")):
        last[row["CNode"]] = (float(row["Competence"]), int(row["Samples"]))
    updates = {}
    for update in _table(standard.run.read("pnodes_success_0.txt")):
        updates.setdefault(update["Ident"], []).append(update["Success"])
    learned = standard.learned("CNode")
    assert set(learned) <= set(last)
    for cnode in learned:
        competence, count = last[cnode]
        outcomes = updates.get(standard.neighbors("CNode", cnode, "PNode")[0], [])
        # One record at creation and at most one per update of its P-node
        assert 1 <= count <= 1 + len(outcomes), cnode
        if "False" not in outcomes:
            assert competence == pytest.approx(1.0), cnode
    assert any(count > 1 and competence < 1.0 for competence, count in (last[c] for c in learned))


# ------------------------------------------------------------------------------------------------------------
# PROC-1 (centralized part): "A centralized loop, in which selection, execution and LTM updates are performed
# by the loop itself, is kept for compatibility."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("PROC-1")
def test_centralized_loop_selects_executes_and_updates_in_each_iteration(standard):
    assert len(standard.selected) == ITERATIONS
    goodness = _table(standard.run.read("goodness_0.txt"))
    assert [int(row["Iteration"]) for row in goodness] == list(range(1, ITERATIONS + 1))
    assert [row["Policy"] for row in goodness] == [row["policy"] for row in standard.rows]
    # The executed skill is the selected one, or the one that the novelty policy chose to run
    for row, selected, _ in standard.selections():
        assert row["policy"] == selected or selected == NOVELTY_POLICY, row["iteration"]
    # One episode per iteration, and LTM updates made by the loop (P-nodes, C-nodes)
    assert len(standard.run.read("dataset_0.csv").splitlines()) == ITERATIONS + 1
    assert _table(standard.run.read("pnodes_success_0.txt"))
    assert standard.rows[-1]["n_cnodes"] >= 1


# ------------------------------------------------------------------------------------------------------------
# POL-4: "Action modules of the robotic platform are integrated by wrapping them in the execution of a
# policy."
# ------------------------------------------------------------------------------------------------------------

@pytest.mark.req("POL-4")
def test_simulator_actions_are_executed_through_policy_nodes(standard):
    service = standard.config["Control"]["executed_policy_service"]
    platform = standard.platform_policies()
    assert len(platform) == 8
    for name in platform:
        item = _node(standard.config, "Policy", name)
        assert item["class_name"] == "cognitive_nodes.policy.PolicyBlocking"
        assert item["parameters"]["service_name"] == service
    executed = [row["policy"] for row in standard.rows if row["policy"] in platform]
    # The simulator only receives the actions of the platform policies, in the order the loop executed them
    received = re.findall(r"\[FruitShopSim\]: Executing policy (\w+)", standard.run.log)
    assert received == executed
    # Each action goes through its own policy node, also when the novelty policy runs it
    for name, count in Counter(executed).items():
        assert len(standard.run.log_lines(f"[{name}]: Executing policy: {name}...")) == count, name
