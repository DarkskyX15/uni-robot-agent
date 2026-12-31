"""Context for kinematic simulation."""

from uni_robot_agent.context.prompt import (
    Prompt,
    PromptContext,
    register_prompt_builder,
)


@register_prompt_builder("lerobot")
def build(context: PromptContext) -> Prompt:
    episode = context.episode
    prompt = Prompt(
        user=context.task or (episode.instruction if episode else ""),
        system=(
            "This is a simulated LeRobot arm. Its RGB diagram shows the arm and gripper, "
            "with no object physics or task grader. Gripper closure does not prove attachment. "
            "Use the registered grasp site in world metres. Inspect feedback before dependent actions."
        ),
    )
    if episode:
        prompt = prompt.append(
            system=episode.description.environment.model_dump_json(),
            user=None if context.tool_profile == "clean" else episode.state.model_dump_json(),
        )
    return prompt
