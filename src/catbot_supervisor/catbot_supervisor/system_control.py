"""Orin system actions: restart the ROS service or reboot the Orin machine.

The Orin Supervisor never kills its own process tree. Both actions are
handed to systemd as a detached transient unit (``systemd-run``) that runs
after the service reply, so the restart goes through the installed
``catbot-orin.service`` unit exactly like a manual ``systemctl restart``,
and the reboot is a plain ``systemctl reboot`` of the Orin. The transient
unit is started with ``sudo -n``; install.sh grants the service account
NOPASSWD sudo for exactly these two command lines and nothing else, so the
argv built here must stay byte-identical to the installed sudoers rule.

Scheduling either action requires proof from the Pi Supervisor's status
that the robot is safe to take down: disarmed (Pi mode ``idle`` with no
script running) or in an operator emergency (Pi mode ``emergency`` with
reason ``operator emergency``), with no Pi script in progress, from a
status message no older than the Pi lease timeout.
"""

import subprocess

SERVICE_UNIT = "catbot-orin.service"
# Fixed, not a parameter: the installed sudoers rule matches this argv.
ACTION_DELAY = "2s"
ACTIONS = ("restart_ros", "reboot_system")

_COMMANDS = {
    "restart_ros": [
        "sudo",
        "-n",
        "/usr/bin/systemd-run",
        f"--on-active={ACTION_DELAY}",
        "--collect",
        "/usr/bin/systemctl",
        "restart",
        SERVICE_UNIT,
    ],
    "reboot_system": [
        "sudo",
        "-n",
        "/usr/bin/systemd-run",
        f"--on-active={ACTION_DELAY}",
        "--collect",
        "/usr/bin/systemctl",
        "reboot",
    ],
}


def system_action_command(action):
    try:
        return list(_COMMANDS[action])
    except KeyError:
        raise ValueError(f"Unknown system action: {action!r}") from None


def system_action_refusal(mode, reason, script, status_age, lease_timeout):
    """Return '' when a system action may proceed, else why it is refused."""
    if status_age is None or not 0 <= status_age <= lease_timeout:
        return (
            "Pi supervisor status unavailable or stale; "
            "cannot verify the robot is disarmed"
        )
    if script:
        return f"Pi supervisor script {script!r} is still running"
    if mode == "idle":
        return ""
    if mode == "emergency" and reason == "operator emergency":
        return ""
    if mode == "emergency":
        return (
            "Robot is in emergency for a non-operator reason "
            f"({reason or 'unspecified'}); only an operator emergency "
            "or a disarmed robot may restart or reboot"
        )
    return (
        f"Robot must be disarmed (Pi mode 'idle') or in operator "
        f"emergency before a system action; Pi mode is {mode or 'unknown'!r}"
    )


def schedule_system_action(action, runner=subprocess.run):
    """Schedule *action* via its detached systemd transient unit.

    Returns the transient unit's stdout detail. Raises ValueError when the
    scheduling command cannot be started or reports failure; the caller
    turns that into a refused service response and nothing is scheduled.
    """
    command = system_action_command(action)
    try:
        result = runner(command, capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError(f"Could not schedule {action}: {error}") from error
    if result.returncode != 0:
        detail = (result.stderr or result.stdout or "").strip()
        raise ValueError(
            f"Could not schedule {action}: {detail or 'systemd-run failed'}"
        )
    return (result.stdout or "").strip()
