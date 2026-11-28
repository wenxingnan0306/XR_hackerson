"""uni-robot-agent integration entry points for the Quanta X1 Pro.

Two integrations share one tool surface and differ only in the environment they
point at and the prompt they give the planner:

``quanta_sim``
    The MuJoCo rehearsal scenes (``quanta_sim.server``).

``quanta_real``
    Real hardware through ``quanta_sim.real_server`` and the official ``x2robot``
    SDK.  Same tools, including ``vla_act``, because both sides speak the URA
    environment protocol; only the backend changes.

The prompt is deliberately strict: the Codex SDK also exposes shell/file tools,
but this episode is a robot task and only the robot tools are valid actions.
"""
from __future__ import annotations

SYSTEM_SIM = """You are the operator of a simulated Quanta X1 Pro dual-arm robot.
Use ONLY these robot tools: move, grasp, release, hold, vla_act, capture_scene,
view_env_state, and finish.  Do not call exec_command, view_image, apply_patch,
web_search or any other shell/filesystem tool; they are not robot actions and
will waste the episode.  Never inspect simulator source, processes, files or
hidden state.  Positions are world metres.  move takes [x,y,z,roll,pitch,yaw]
with R = Rz(yaw) @ Ry(pitch) @ Rx(roll); the gripper opening is normalized
0=closed, 1=open.  Inspect the returned images after every physical action.
Submit finish only after a fresh capture verifies the task requirements.

vla_act delegates one short continuous motion to the WALL-X action model: it
uses the current three camera views and executes a short prefix of the returned
chunk. Prefer move for precise, small, verifiable steps; prefer vla_act when a
single approach/lift/place motion would otherwise take many move calls.
vla_act does not declare task success, and a successful call does not prove the
motion helped. Always capture_scene after it before deciding the next step.
"""

SYSTEM_REAL = """You are the operator of a PHYSICAL Quanta X1 Pro dual-arm robot.
Use ONLY these robot tools: move, grasp, release, hold, vla_act, capture_scene,
view_env_state, and finish.  Do not call exec_command, view_image, apply_patch,
web_search or any other shell/filesystem tool; they are not robot actions and
will waste the episode.  Never inspect robot source, processes, files or hidden
state. Positions are metres in each arm's declared native frame. move takes
[x,y,z,roll,pitch,yaw] with
R = Rz(yaw) @ Ry(pitch) @ Rx(roll); the gripper opening is normalized
0=closed, 1=open.

This is hardware, so the cost of a mistake is physical:

- Start from the measured state and keep every commanded delta small. Prefer
  several small, verified moves over one large one.
- capture_scene before the first motion and after every physical action; verify
  from the image, not from the tool's acknowledgement.
- Never command a pose that would drive the arm into the table, the robot body or
  the fixtures. If a path looks blocked, stop and re-plan instead of pushing.
- The live WALL-X motion path requires verified transforms between the arm
  frames and the robot body. Treat a vla_act preview as a proposed instruction.
- Submit finish only after a fresh capture verifies the task requirements. If the
  task cannot be completed safely, finish without claiming success.
"""

SYSTEM_REAL_READ_ONLY = """This Quanta X1 Pro episode is read-only. Use view_env_state
to inspect the measured state. To preview a task, call vla_act with one short
instruction naming the hand, object and immediate action. Inspect the returned
instruction and parameters. A preview sends zero frames and does not complete
the task. The operator can view the live cameras in the environment page.
Use robot tools for this episode and leave physical motion to the operator.
"""

SYSTEM_OFFICIAL = """You operate Quanta X1 Pro through the official EX001 sync client.
Every planning request already contains the newest three camera views and the measured
state (positions, joints, normalized gripper openings). Treat that as your current
observation and act on it directly; do not call capture_scene or view_env_state just
to re-read the same view or state. Call capture_scene only after a motion when you
need proof that it changed the scene, or when the injected view is clearly stale.
Provide short user-visible progress at meaningful decision points while running.
Use move_relative for a known, clear displacement. Use grasp
and release for small gripper changes. Use vla_act for a single language-guided
manipulation that needs visual grounding. Use one action at a time and verify
it with a fresh observation. A controller receipt is not task success.
For a threaded-bulb task, first read quanta_real/e27-threaded-release/SKILL.md.
Use capture_ex001 to save the injected observation when you need a local replay.
Use preview_vla with the version of the injected EX001 observation to record a
proposed WALL-X block without executing it.
Check the available capabilities before issuing any contact motion for that task.
If execution is unknown or the path is obstructed, stop the task and report it.
Every turn must end with a tool call; plain text alone does not end the episode.
When the task is done or cannot continue, call finish with an honest status.
Only use the provided robot and skill tools.
"""

SYSTEM_OFFICIAL_PREVIEW = """This EX001 session supports local observation
recording and WALL-X prediction. Use the version printed with the injected EX001
camera observation for capture_ex001 or preview_vla. Call preview_vla when the
task calls for a model comparison.
Report which inputs and predictions were recorded. Finish with an observation
or review result. The session cannot run physical robot actions.
"""

VLA_HELP = """
vla_act delegates one short continuous motion to the WALL-X action model: it
uses the current three camera views and executes a short prefix of the returned
chunk. Prefer move for precise, small, verifiable steps; prefer vla_act when a
single approach/lift/place motion would otherwise take many move calls.
"""


def _spec(name: str, system: str):
    from uni_robot_agent.context.prompt import Prompt, register_prompt_builder
    from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
    from uni_robot_agent.integrations.composition import ToolModule
    from uni_robot_agent.integrations.gripper import (
        CLEAN_TOOLS, DIRECT_TOOLS, build_gripper_spec, create_session,
        validate_gripper_cli,
    )
    from uni_robot_agent.integrations.episode_tools import EPISODE_MODULE, SCENE_MODULE, SKILLS_MODULE
    from vla_tools import VlaTools

    VLA_MODULE = ToolModule(
        "vla",
        lambda session: VlaTools(session.episode),
        {"vla_act": ToolExecutionPolicy(resource_key="episode", return_mode="background",
                                        concurrency="exclusive", mutates_world=True)},
    )
    DIRECT_WITH_VLA = (*DIRECT_TOOLS, VLA_MODULE)
    profiles = {"clean": CLEAN_TOOLS, "direct": DIRECT_WITH_VLA}
    if name == "quanta_real":
        from official_tools import TOOLS, OfficialTools

        preview_tools = ("capture_ex001", "preview_vla")
        official_policies = {
            item.name: ToolExecutionPolicy(resource_key="episode", return_mode="immediate",
                                           concurrency="exclusive", mutates_world=item.name not in preview_tools)
            for item in TOOLS
        }
        official_motion = ToolModule("official_ex001", lambda session: session.own(OfficialTools(session.episode)),
                                     official_policies)
        profiles["official"] = (SKILLS_MODULE, SCENE_MODULE, official_motion, EPISODE_MODULE)
        preview_module = ToolModule("official_ex001", lambda session: session.own(
            OfficialTools(session.episode, names=preview_tools)),
            {tool: official_policies[tool] for tool in preview_tools})
        profiles["official_preview"] = (SKILLS_MODULE, SCENE_MODULE, preview_module, EPISODE_MODULE)
        gripper_tools = ("vla_act", "set_grippers")
        gripper_module = ToolModule("official_ex001", lambda session: session.own(
            OfficialTools(session.episode, names=gripper_tools)),
            {item.name: ToolExecutionPolicy(resource_key="episode", return_mode="immediate",
                                           concurrency="exclusive", mutates_world=True)
             for item in TOOLS if item.name in gripper_tools})
        profiles["official_gripper_cycle"] = (SKILLS_MODULE, gripper_module, EPISODE_MODULE)

    @register_prompt_builder(name)
    def prompt(context):
        episode = context.episode
        read_only = episode and episode.description.environment.metadata.get("read_only")
        selected_system = system
        gripper_cycle = context.tool_profile == "official_gripper_cycle"
        if gripper_cycle:
            selected_system = (
                "You supervise an approved stationary EX001 gripper check. First call vla_act once to inspect a real "
                "WALL-X prediction without dispatching it. Then use set_grippers with target open. Wait for its "
                "client_completed receipt before calling set_grippers with target zero. Report the measured "
                "gripper feedback for both steps and then finish. If execution is uncertain, finish without retrying. "
                "Use only the provided tools. Keep both arms stationary throughout.")
        elif context.tool_profile == "official":
            selected_system = SYSTEM_OFFICIAL
        elif context.tool_profile == "official_preview":
            selected_system = SYSTEM_OFFICIAL_PREVIEW
        elif name == "quanta_real" and read_only:
            selected_system = SYSTEM_REAL_READ_ONLY
        result = Prompt(user=context.task or (episode.instruction if episode else ""),
                        system=selected_system)
        if episode and not gripper_cycle:
            result = result.append(
                system="Environment description:\n" + episode.description.environment.model_dump_json(),
                user=None if context.tool_profile == "clean" else
                "Initial measured state:\n" + episode.state.model_dump_json(),
            )
        return result

    def validate(args):
        validate_gripper_cli(args)
        if args.action_model_url:
            raise ValueError(f"{name} uses the vla_act tool instead of an external "
                             "action-model service")

    return build_gripper_spec(
        name=name,
        create_session=create_session,
        tool_profiles=profiles,
        validate_cli=validate,
    )


def get_integration_spec():
    """``quanta_sim``: the MuJoCo rehearsal environment."""
    return _spec("quanta_sim", SYSTEM_SIM + "\n" + VLA_HELP)


def get_real_integration_spec():
    """``quanta_real``: the same tools against real hardware."""
    return _spec("quanta_real", SYSTEM_REAL)
