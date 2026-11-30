"""
Requirement tests of domains, world models and domain-dependent goals (specification sections 3.3, 3.5, 3.8
and 4.6), checked on a reduced bartender experiment: WM-1, WM-2, MOT-2, MOT-7, GOAL-2 and EXP-1.

In the bartender, each client is a domain. The configuration declares one world model, ``BARTENDER``,
which is active while the perceived client is unknown. When the robot learns the preference of a client
(``save_preference``), that policy creates a world model of the client (``client_<id>``,
``bartender_experiment.world_model.ClientInBar``), which is active only while that client is present.
The main loop takes the most activated world model as the current domain, and links the goals and
C-nodes it creates to it.

The experiment runs as a user would run it (``ros2 launch experiments bartender_launch.py``) with a copy
of ``bartender_experiment.yaml`` reduced by :func:`reduce`: fewer iterations and only the output files of
the LTM that these tests read. Each experiment runs once per module, with a fixed seed:

- ``bartender``: the experiment as configured, for ``ITERATIONS`` iterations.
- ``replication``: the same experiment with one more innate goal of the return-the-glass drive, not linked
  to any world model, so that a goal can be reached in more than one domain (see that fixture).

What the tests read, all of it written by the LTM output files of ``core.file``:

- ``goodness``: per iteration, the current world model, the rewards of the active goals (and of the
  drives without an active goal), the policy executed and the number of C-nodes created.
- ``drives_perceptions``: per iteration, the current world model, the activation of the mission drives
  and the latest perceptions, among them the id of the client.
- ``neighbors_full``: the links of every node of the LTM at the end of the run.
- ``trials``: the iterations where the world was reset.

Nothing is read from the console log, except to explain the failure of the test of a suspected defect.
"""

import ast
import re
from collections import defaultdict

import pytest

from experiment_runner import load_experiment, run_experiment

LAUNCH = "bartender_launch.py"
EXPERIMENT = "bartender_experiment.yaml"
SEED = 1
# With seed 1, learned goals are reached again from iteration ~220 on (~0.22 s per iteration)
ITERATIONS = 350
# With seed 1, the extra innate goal is reached in a second domain at iteration ~66
REPLICATION_ITERATIONS = 200
TIMEOUT = 600

# Clients of the simulator are 1, 2 and 3, normalized by the perception to id / 3 (1 becomes 0.98)
CLIENT_WORLD = re.compile(r"^client_\d+_\d+$")
MISSION_DRIVES = ("serve_the_drink_drive", "return_the_glass_drive")
EXTRA_GOAL = "return_glass_goal"


def reduce(iterations):
    """An ``edit`` for run_experiment: fewer iterations and only the files read by these tests."""

    def edit(config):
        config["Experiment"]["parameters"]["iterations"] = iterations
        config["LTM"]["Files"] = [
            {"id": "goodness", "class": "core.file.FileGoodness", "file": "goodness.txt"},
            {"id": "drives_perceptions", "class": "core.file.FileDrivesPerceptions", "file": "drives.txt"},
            {"id": "neighbors_full", "class": "core.file.FileNeighborsFull", "file": "neighbors_full.txt"},
            {"id": "trials", "class": "core.file.FileTrialsSuccess", "file": "trials.txt"},
        ]

    return edit


def client_world(client_id):
    """Name of the world model of a client, from its normalized id (as ClientInBar and the policy do)."""
    return "client_" + str(round(client_id, 2)).replace(".", "_")


def base_goal(goal):
    """Name of the goal a duplicate was made from (the goal itself if it is not a duplicate)."""
    return re.sub(r"(?:_dup_\d+)+$", "", goal)


class BartenderRun:
    """The output files of a bartender run, parsed."""

    def __init__(self, run):
        self.run = run
        self.declared = {
            node_type: {node["name"] for node in nodes}
            for node_type, nodes in run.config["LTM"]["Nodes"].items()
        }
        # Per iteration (goodness): current world, rewards, policy executed, C-nodes created so far
        self.world, self.rewards, self.policy, self.n_cnodes = {}, {}, {}, {}
        for row in self._table("goodness_0.txt"):
            iteration = int(row[0])
            self.world[iteration] = row[1]
            self.rewards[iteration] = {name: float(value) for name, value in ast.literal_eval(row[2]).items()}
            self.policy[iteration] = row[3]
            self.n_cnodes[iteration] = int(row[5])
        # Per iteration (drives and perceptions): activation of the mission drives and client perceived at
        # the end of the iteration (after the reset of the world, if there was one)
        self.drive_activation, self.client_after = {}, {}
        for row in self._table("drives_0.txt"):
            iteration = int(row[0])
            drives = ast.literal_eval(row[2])
            self.drive_activation[iteration] = {name: value[1] for name, value in drives.items()}
            self.client_after[iteration] = ast.literal_eval(row[4])["client"]["id"]
        self.resets = {int(row[0]) for row in self._table("trials_0.txt")}
        # LTM graph at the end of the run: node -> type, and node -> [(neighbor, neighbor type)]
        self.node_type, self.neighbors = {}, defaultdict(list)
        for row in self._table("neighbors_full_0.txt"):
            self.node_type[row[1]] = row[0]
            if len(row) > 3 and row[2]:
                self.neighbors[row[1]].append((row[2], row[3]))

    def _table(self, name):
        lines = self.run.read(name).splitlines()
        return [line.split("\t") for line in lines[1:] if line.strip()]

    @property
    def iterations(self):
        return sorted(self.world)

    def client_at_start(self, iteration):
        """Client perceived when the iteration started: the one at the end of the previous iteration."""
        return self.client_after.get(iteration - 1)

    def nodes(self, node_type):
        return sorted(name for name, kind in self.node_type.items() if kind == node_type)

    def learned(self, node_type):
        """Nodes of a type created during the run (not declared in the configuration)."""
        return [name for name in self.nodes(node_type) if name not in self.declared.get(node_type, set())]

    def linked(self, node, node_type):
        """Neighbors of a type of a node."""
        return [name for name, kind in self.neighbors[node] if kind == node_type]

    def cnode_policies(self, cnode):
        """Policies that have the C-node as neighbor (the C-node activates them)."""
        return [name for name in self.nodes("Policy") if cnode in self.linked(name, "CNode")]

    def cnodes_of_goal(self, goal):
        return [cnode for cnode in self.nodes("CNode") if goal in self.linked(cnode, "Goal")]

    def cnode_created_at(self, iteration):
        return self.n_cnodes[iteration] > self.n_cnodes.get(iteration - 1, 0)

    def creation(self, cnode):
        """
        First iteration where the C-node can have been created: one C-node more, the world model and the
        policy of the C-node were the current ones, and its goal (or the goal it duplicates, or the drive
        of a new goal) was rewarded. None if there is none.
        """
        (world,), (goal,), (policy,) = (self.linked(cnode, "WorldModel"), self.linked(cnode, "Goal"),
                                        self.cnode_policies(cnode))
        rewarded = {goal, base_goal(goal), *self.linked(goal, "Drive")}
        return next((i for i in self.iterations if self.cnode_created_at(i) and self.world[i] == world
                     and self.policy[i] == policy
                     and any(self.rewards[i].get(name, 0.0) > 0.0 for name in rewarded)), None)

    def goal_creation(self, goal):
        """Iteration where a learned goal was created: that of its first C-node."""
        created = [self.creation(cnode) for cnode in self.cnodes_of_goal(goal)]
        created = [iteration for iteration in created if iteration is not None]
        return min(created) if created else None


@pytest.fixture(scope="module")
def bartender(tmp_path_factory):
    """The bartender experiment, reduced to ITERATIONS iterations."""
    run = run_experiment(LAUNCH, EXPERIMENT, tmp_path_factory.mktemp("bartender"), edit=reduce(ITERATIONS),
                         timeout=TIMEOUT, seed=SEED)
    assert not run.timed_out, f"The experiment did not finish in {TIMEOUT} s"
    return BartenderRun(run)


@pytest.fixture(scope="module")
def replication(tmp_path_factory):
    """
    The bartender experiment with one more innate goal, ``return_glass_goal``, linked to the
    return-the-glass drive and to no world model, so it is active in every domain and can be reached in
    more than one. In the experiment as configured that does not happen: the goals the main loop creates
    are linked to the current world model and are inactive in the other domains, where the main loop
    creates new goals for the same drive instead. ``GoalMotiven`` is used because an innate
    ``GoalLearnedSpace`` stops the experiment (see test_an_innate_goal_with_learned_space_can_be_declared).
    """

    def edit(config):
        reduce(REPLICATION_ITERATIONS)(config)
        config["LTM"]["Nodes"]["Goal"].append({
            "name": EXTRA_GOAL,
            "class_name": "cognitive_nodes.goal.GoalMotiven",
            "parameters": {"neighbors": [{"name": "return_the_glass_drive", "node_type": "Drive"}]},
        })

    run = run_experiment(LAUNCH, EXPERIMENT, tmp_path_factory.mktemp("replication"), edit=edit,
                         timeout=TIMEOUT, seed=SEED)
    assert not run.timed_out, f"The experiment did not finish in {TIMEOUT} s"
    return BartenderRun(run)


# ---------------------------------------------------------------------------------------------------------
# WM-1: world models have two roles, prediction and identification of the domain in which the robot
# operates. Here, identification: the activation of the client world models identifies the active domain.
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("WM-1")
def test_a_world_model_is_created_for_each_client_met(bartender):
    clients = bartender.learned("WorldModel")
    assert all(CLIENT_WORLD.match(name) for name in clients), clients
    assert len(clients) >= 2, f"World models of clients: {clients}"
    assert bartender.declared["WorldModel"] == {"BARTENDER"}


@pytest.mark.req("WM-1")
def test_the_current_domain_is_the_world_model_of_the_client_present(bartender):
    # The world model is selected at the start of the iteration, from the perception of that moment: the
    # one written at the end of the previous iteration. A small margin covers the asynchronous update of
    # the perceptions
    rows = [i for i in bartender.iterations
            if CLIENT_WORLD.match(bartender.world[i]) and bartender.client_at_start(i) is not None]
    wrong = [(i, bartender.world[i], client_world(bartender.client_at_start(i))) for i in rows
             if bartender.world[i] != client_world(bartender.client_at_start(i))]
    assert len(rows) > ITERATIONS // 2
    assert len(wrong) <= len(rows) // 100, f"Domain is not that of the client present: {wrong[:10]}"


@pytest.mark.req("WM-1")
def test_every_client_domain_is_identified_while_the_robot_works(bartender):
    identified = {bartender.world[i] for i in bartender.iterations}
    assert set(bartender.learned("WorldModel")) <= identified


@pytest.mark.req("WM-1")
def test_an_unknown_client_is_identified_as_the_generic_domain_until_its_world_model_exists(bartender):
    for world in bartender.learned("WorldModel"):
        first = min(i for i in bartender.iterations if bartender.world[i] == world)
        with_client = [i for i in bartender.iterations
                       if bartender.client_at_start(i) is not None
                       and client_world(bartender.client_at_start(i)) == world]
        generic = [i for i in with_client if bartender.world[i] == "BARTENDER"]
        # The world model is created by save_preference while the client is still unknown...
        assert any(bartender.policy[i] == "save_preference" for i in generic if i < first), world
        # ...and from then on that client is no longer identified as the generic domain
        assert all(i < first for i in generic), (world, first, [i for i in generic if i >= first])


# ---------------------------------------------------------------------------------------------------------
# WM-2: the active world model represents the current domain and is an antecedent of the C-nodes. New
# C-nodes and goals are linked to the active world model.
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("WM-2")
def test_every_learned_c_node_has_one_world_model_as_antecedent(bartender):
    cnodes = bartender.learned("CNode")
    assert cnodes, "No C-node was created"
    for cnode in cnodes:
        assert len(bartender.linked(cnode, "WorldModel")) == 1, (cnode, bartender.neighbors[cnode])
        assert len(bartender.linked(cnode, "Goal")) == 1, (cnode, bartender.neighbors[cnode])
        assert len(bartender.linked(cnode, "PNode")) == 1, (cnode, bartender.neighbors[cnode])
        assert len(bartender.cnode_policies(cnode)) == 1, cnode


@pytest.mark.req("WM-2")
def test_new_c_nodes_are_linked_to_the_world_model_active_when_they_were_created(bartender):
    cnodes = bartender.learned("CNode")
    created = {cnode: bartender.creation(cnode) for cnode in cnodes}
    assert all(iteration is not None for iteration in created.values()), created
    # Each one in its own iteration, and no other C-node was created
    assert len(set(created.values())) == len(cnodes)
    assert bartender.n_cnodes[bartender.iterations[-1]] == len(cnodes)
    # In the bartender, C-nodes are learned in the domains of the clients
    assert all(CLIENT_WORLD.match(bartender.linked(cnode, "WorldModel")[0]) for cnode in cnodes)


@pytest.mark.req("WM-2", "MOT-2")
def test_new_goals_are_linked_to_the_world_model_active_when_they_were_created(bartender):
    goals = bartender.learned("Goal")
    assert goals, "No goal was created"
    for goal in goals:
        worlds = bartender.linked(goal, "WorldModel")
        created = bartender.goal_creation(goal)
        assert len(worlds) == 1, (goal, bartender.neighbors[goal])
        assert created is not None, goal
        assert bartender.world[created] == worlds[0], (goal, created)


@pytest.mark.req("WM-2")
def test_c_nodes_of_a_domain_link_goals_of_the_same_domain(bartender):
    for cnode in bartender.learned("CNode"):
        (world,), (goal,) = bartender.linked(cnode, "WorldModel"), bartender.linked(cnode, "Goal")
        assert bartender.linked(goal, "WorldModel") == [world], (cnode, goal)


# ---------------------------------------------------------------------------------------------------------
# MOT-2: goals are domain dependent: the same purpose can be realized through different goals in different
# domains. Each goal is linked to the drives it satisfies. A goal is active only in its domain, and goals
# are replicated when they are reached in a new domain.
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("MOT-2")
def test_each_learned_goal_is_linked_to_the_drive_whose_reward_created_it(bartender):
    for goal in bartender.learned("Goal"):
        drives = bartender.linked(goal, "Drive")
        assert len(drives) == 1 and drives[0] in MISSION_DRIVES, (goal, bartender.neighbors[goal])
        created = bartender.goal_creation(goal)
        rewards = bartender.rewards[created]
        assert rewards.get(drives[0], 0.0) > 0.0, (goal, created, rewards)


@pytest.mark.req("MOT-2")
def test_the_same_drive_is_satisfied_through_different_goals_in_different_domains(bartender):
    worlds_of_drive = defaultdict(set)
    for goal in bartender.learned("Goal"):
        for drive in bartender.linked(goal, "Drive"):
            worlds_of_drive[drive].update(bartender.linked(goal, "WorldModel"))
    assert any(len(worlds) >= 2 for worlds in worlds_of_drive.values()), dict(worlds_of_drive)


@pytest.mark.req("MOT-2", "MOT-7")
def test_a_learned_goal_is_active_only_in_its_domain(bartender):
    active_in_domain, outside_domain = 0, 0
    for goal in bartender.learned("Goal"):
        (world,) = bartender.linked(goal, "WorldModel")
        created = bartender.goal_creation(goal)
        for i in bartender.iterations:
            if i <= created:
                continue
            if bartender.world[i] == world:
                active_in_domain += goal in bartender.rewards[i]
            else:
                outside_domain += 1
                assert goal not in bartender.rewards[i], (goal, world, i, bartender.world[i])
    # Not vacuous: the goals were active in their domain and the robot worked in other domains
    assert active_in_domain > 0 and outside_domain > 0


@pytest.mark.req("MOT-2")
def test_a_goal_reached_in_a_new_domain_is_replicated_for_that_domain(replication):
    duplicates = [goal for goal in replication.learned("Goal") if base_goal(goal) == EXTRA_GOAL]
    assert duplicates, f"{EXTRA_GOAL} was not replicated: {replication.learned('Goal')}"
    original_worlds = {replication.linked(cnode, "WorldModel")[0]
                       for cnode in replication.cnodes_of_goal(EXTRA_GOAL)}
    assert original_worlds, f"{EXTRA_GOAL} has no C-node"
    for duplicate in duplicates:
        # The replica satisfies the same drive...
        assert replication.linked(duplicate, "Drive") == ["return_the_glass_drive"]
        # ...and is learned in another domain, where the original goal had been reached
        cnodes = replication.cnodes_of_goal(duplicate)
        assert cnodes, duplicate
        for cnode in cnodes:
            (world,) = replication.linked(cnode, "WorldModel")
            assert world not in original_worlds, (duplicate, world, original_worlds)
            created = replication.creation(cnode)
            assert created is not None and replication.rewards[created].get(EXTRA_GOAL, 0.0) > 0.0, cnode


# ---------------------------------------------------------------------------------------------------------
# MOT-7 (third clause): the active goals are those of the current domain whose activation exceeds a
# threshold. A goal takes the activation of its drive; the drive activation is read in the files.
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("MOT-7")
def test_a_goal_of_the_current_domain_is_active_when_its_drive_is_active(bartender):
    # The goals active in an iteration were selected at its start, from the drive activations written at
    # the end of the previous iteration. A small margin covers the asynchronous update of the activations
    rows, wrong, seen = 0, [], set()
    for goal in bartender.learned("Goal"):
        (world,), (drive,) = bartender.linked(goal, "WorldModel"), bartender.linked(goal, "Drive")
        created = bartender.goal_creation(goal)
        for i in bartender.iterations:
            if i <= created or bartender.world[i] != world:
                continue
            drive_active = bartender.drive_activation[i - 1][drive] > 0.01
            goal_active = goal in bartender.rewards[i]
            rows += 1
            seen.add(drive_active)
            if goal_active != drive_active:
                wrong.append((i, goal, drive_active, goal_active))
    assert seen == {True, False}, "The drives were always active or always inactive"
    assert len(wrong) <= max(1, rows // 50), wrong


@pytest.mark.req("MOT-7")
def test_goals_without_a_domain_are_active_in_every_domain(bartender):
    # Contrast with the learned goals: the innate novelty goal is not linked to a world model
    assert bartender.linked("novelty_goal", "WorldModel") == []
    worlds = {bartender.world[i] for i in bartender.iterations if "novelty_goal" in bartender.rewards[i]}
    assert {"BARTENDER", *bartender.learned("WorldModel")} <= worlds


# ---------------------------------------------------------------------------------------------------------
# GOAL-2: goals are achieved through skills linked to them by C-nodes.
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("GOAL-2")
def test_every_learned_goal_is_linked_to_a_skill_by_a_c_node(bartender):
    for goal in bartender.learned("Goal"):
        cnodes = bartender.cnodes_of_goal(goal)
        assert cnodes, f"{goal} has no C-node"
        assert all(bartender.cnode_policies(cnode) for cnode in cnodes), goal


@pytest.mark.req("GOAL-2")
def test_learned_goals_are_reached_again_through_the_skill_linked_by_their_c_node(bartender):
    reached = []
    for goal in bartender.learned("Goal"):
        created = bartender.goal_creation(goal)
        for i in bartender.iterations:
            if i > created and bartender.rewards[i].get(goal, 0.0) > 0.0:
                reached.append((i, goal))
                skills = {policy for cnode in bartender.cnodes_of_goal(goal)
                          if bartender.linked(cnode, "WorldModel") == [bartender.world[i]]
                          for policy in bartender.cnode_policies(cnode)}
                assert bartender.policy[i] in skills, (i, goal, bartender.policy[i], skills)
    assert reached, "No learned goal was reached again"


@pytest.mark.req("GOAL-2")
def test_a_replicated_goal_is_linked_to_the_skill_that_reached_it(replication):
    for duplicate in (goal for goal in replication.learned("Goal") if base_goal(goal) == EXTRA_GOAL):
        for cnode in replication.cnodes_of_goal(duplicate):
            created = replication.creation(cnode)
            assert replication.cnode_policies(cnode) == [replication.policy[created]], cnode


# ---------------------------------------------------------------------------------------------------------
# EXP-1: experiments are declarative: a configuration file specifies the world, the purposes and the initial
# contents of the LTM, including innate knowledge, and a ROS 2 launch file instantiates the system.
# ---------------------------------------------------------------------------------------------------------


@pytest.mark.req("EXP-1")
def test_innate_knowledge_of_the_configuration_is_instantiated_with_its_links(bartender):
    assert bartender.run.returncode is not None and not bartender.run.timed_out
    for node_type, nodes in bartender.run.config["LTM"]["Nodes"].items():
        for node in nodes:
            assert bartender.node_type.get(node["name"]) == node_type, node["name"]
            for neighbor in node.get("parameters", {}).get("neighbors", []):
                assert (neighbor["name"], neighbor["node_type"]) in bartender.neighbors[node["name"]], node
    # Innate knowledge of the generic domain: asking an unknown client and saving its preference
    for cnode in ("client_present_cnode", "get_response_cnode"):
        assert bartender.linked(cnode, "WorldModel") == ["BARTENDER"]


@pytest.mark.req("EXP-1")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #42: GoalLearnedSpace.get_reward fails "
                   "without an old perception (first reward request of the main loop)")
def test_an_innate_goal_with_learned_space_can_be_declared(tmp_path):
    # The class of the Goal connector (the one of the learned goals) declared as innate knowledge
    config = load_experiment(EXPERIMENT)
    goal_connector = next(item for item in config["LTM"]["Connectors"] if item["data"] == "Goal")
    config["LTM"]["Nodes"]["Goal"].append({
        "name": "innate_learned_goal",
        "class_name": goal_connector["default_class"],
        "parameters": {**goal_connector["parameters"],
                       "neighbors": [{"name": "return_the_glass_drive", "node_type": "Drive"}]},
    })
    run = run_experiment(LAUNCH, config, tmp_path, edit=reduce(5), timeout=60, seed=SEED)
    crash = run.log_lines("AttributeError: 'NoneType' object has no attribute 'feature_labels'")
    assert not run.timed_out and not crash, crash[:1]
