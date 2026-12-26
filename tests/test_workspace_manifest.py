"""Drift checks for the Pi workspace manifest and documented defaults.

workspace-manifest.json is the single declaration of the Pi package
inventory. build.sh, cli/ros-build.js, and cli/package.test.js read
it; these tests verify the manifest against the actual tree, the
README package lists, the verification-manifest test list, the launch entry
point, and the CONFIGURATION.md default tables (whose values are
owned by RPI_DEFAULTS and FOUNDATION_DEFAULTS).
"""

import ast
import copy
import json
import re

import pytest
from catbot_supervisor_pi.rpi_configuration import RPI_DEFAULTS
from defusedxml import ElementTree
from foundation.configuration import FOUNDATION_DEFAULTS

from tests.paths import PROJECT_ROOT_DIR


def load_manifest():
    return json.loads((PROJECT_ROOT_DIR / "workspace-manifest.json").read_text())


def package_names(manifest):
    return [pkg["name"] for pkg in manifest["pi_packages"]] + [
        pkg["name"] for pkg in manifest["common_packages"]
    ]


def validate_manifest(manifest, root=PROJECT_ROOT_DIR):
    assert manifest["schema_version"] == 1
    names = package_names(manifest)
    assert len(names) == len(set(names)), "duplicate package in manifest"
    for pkg in manifest["pi_packages"] + manifest["common_packages"]:
        package_xml = root / pkg["root"] / "package.xml"
        assert package_xml.is_file(), f"missing {package_xml}"
        declared = ElementTree.parse(package_xml).getroot().findtext("name")
        assert declared == pkg["name"], (
            f"{package_xml} declares {declared}, manifest says {pkg['name']}"
        )
    for pkg in manifest["pi_packages"]:
        assert (root / pkg["test_root"]).is_dir()
    for pkg in manifest["common_packages"]:
        checkout = root / pkg["checkout_root"]
        assert checkout.resolve() == (root / pkg["root"]).resolve(), (
            f"{pkg['checkout_root']} does not resolve to {pkg['root']}"
        )
    # The manifest must cover exactly the packages colcon discovers
    # under src/ (real Pi packages plus common symlinks): no Orin
    # packages, nothing missing, nothing stale.
    discovered = {
        ElementTree.parse(path).getroot().findtext("name")
        for path in (root / "src").glob("*/package.xml")
    }
    assert set(names) == discovered, (
        f"manifest packages {sorted(names)} != src/ packages {sorted(discovered)}"
    )
    for entry in manifest["launch_entry_points"]:
        assert entry["package"] in names
        assert (root / entry["launch_file"]).is_file()
        for node in entry["nodes"]:
            assert node["package"] in names
    for required in manifest["required_packaged_files"]:
        assert (root / required).is_file(), (
            f"required packaged file missing: {required}"
        )
    assert "workspace-manifest.json" in manifest["required_packaged_files"]
    for test_root in manifest["test_roots"]:
        assert (root / test_root).is_dir()
    for ci_test in manifest["ci_unit_tests"]:
        assert (root / ci_test).exists(), f"CI test path missing: {ci_test}"


def validate_readme_package_lists(manifest, cli_readme, supervisor_readme):
    names = set(package_names(manifest))
    match = re.search(r"colcon build --packages-select ([^\n]+)", supervisor_readme)
    assert match, "supervisor README packages-select line not found"
    assert set(match.group(1).split()) == names
    for name in names:
        assert f"`{name}`" in cli_readme, f"{name} missing from cli/README.md"


def validate_workflow(manifest, workflow, verification=None):
    # The unit job delegates to scripts/verify.py; the declared test
    # list lives in verification-manifest.json, not the workflow.
    assert "scripts/verify.py" in workflow, "unit job must call scripts/verify.py"
    if verification is None:
        verification = json.loads(
            (PROJECT_ROOT_DIR / "verification-manifest.json").read_text()
        )
    tokens = {
        part
        for step in verification["steps"]
        for command in step.get("commands", [])
        for part in command
    }
    ci_tests = set(manifest["ci_unit_tests"])
    missing = ci_tests - tokens
    assert not missing, (
        f"manifest CI tests not in verification steps: {sorted(missing)}"
    )
    test_tokens = {
        token
        for token in tokens
        if token.startswith(("src/", "tests/")) and "test" in token
    }
    stale = test_tokens - ci_tests
    assert not stale, f"verification test paths not in manifest: {sorted(stale)}"


def validate_consumers(build_sh, ros_build_js, package_test_js):
    for source, label in [
        (build_sh, "build.sh"),
        (ros_build_js, "cli/ros-build.js"),
        (package_test_js, "cli/package.test.js"),
    ]:
        assert "workspace-manifest.json" in source, (
            f"{label} does not read the manifest"
        )
    assert "common_packages" in ros_build_js
    assert "required_packaged_files" in package_test_js


def validate_configuration_no_default_values(configuration_md, default_names):
    # The document points at the owners instead of copying values.
    for pointer in ("RPI_DEFAULTS", "FOUNDATION_DEFAULTS"):
        assert pointer in configuration_md, f"CONFIGURATION.md must point at {pointer}"
    assert not re.search(r"^\|.*\bDefault\b.*\|$", configuration_md, re.MULTILINE), (
        "CONFIGURATION.md must not carry a default-value table"
    )
    for name in default_names:
        table_row = rf"^\| `{name}` \| [0-9]"
        assert not re.search(table_row, configuration_md, re.MULTILINE), (
            f"CONFIGURATION.md duplicates the {name} default in a table"
        )
        inline = rf"`{name}`[^\n]{{0,40}}?\bdefault\b[^\n]{{0,20}}?[0-9]"
        assert not re.search(inline, configuration_md), (
            f"CONFIGURATION.md duplicates the {name} default inline"
        )
        parenthesized = rf"`{name}` \([0-9]"
        assert not re.search(parenthesized, configuration_md), (
            f"CONFIGURATION.md duplicates the {name} default inline"
        )


def validate_launch_defaults(launch_source, manifest):
    tree = ast.parse(launch_source)
    # Launch arguments for every default come from merging the two
    # owner dicts, never from hand-written per-argument values.
    merged = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Dict)
        and {key.value if isinstance(key, ast.Constant) else None for key in node.keys}
        == {None}
        and len(node.keys) == 2
    ]
    assert any(
        {value.id for value in node.values if isinstance(value, ast.Name)}
        == {"RPI_DEFAULTS", "FOUNDATION_DEFAULTS"}
        for node in merged
    ), (
        "rpi.launch.py must declare arguments from "
        "{**RPI_DEFAULTS, **FOUNDATION_DEFAULTS}"
    )
    # Resolve the launch selector without importing ROS on a development host.
    calls = [item for item in ast.walk(tree) if isinstance(item, ast.Call)]
    (selector,) = [
        call
        for call in calls
        if ast.unparse(call.func) == "DeclareLaunchArgument"
        and ast.unparse(call.args[0]) == "'supervisor_backend'"
    ]
    options = {kw.arg: ast.literal_eval(kw.value) for kw in selector.keywords}
    assert options["default_value"] == "python"
    (assignment,) = [
        item
        for item in ast.walk(tree)
        if isinstance(item, ast.Assign)
        and ast.unparse(item.targets[0]) == "(package, executable)"
    ]
    assert isinstance(assignment.value, ast.Subscript)
    assert ast.unparse(assignment.value.slice) == "backend"
    backends = ast.literal_eval(assignment.value.value)
    assert set(options["choices"]) == set(backends)
    optional = manifest["launch_entry_points"][0]["optional_supervisors"]
    assert {k: v for k, v in backends.items() if k != "python"} == {
        k: (v["package"], v["executable"]) for k, v in optional.items()
    }
    nodes = []
    for call in calls:
        if ast.unparse(call.func) != "Node":
            continue
        fields = {kw.arg: kw.value for kw in call.keywords}
        pair = fields["package"], fields["executable"]
        if tuple(map(ast.unparse, pair)) == ("package", "executable"):
            nodes.append(backends["python"])
        else:
            nodes.append(tuple(map(ast.literal_eval, pair)))
    declared = {
        (node["package"], node["executable"])
        for entry in manifest["launch_entry_points"]
        for node in entry["nodes"]
    }
    assert len(nodes) == len(declared)
    assert set(nodes) == declared


def test_manifest_matches_pi_workspace_tree():
    validate_manifest(load_manifest())


def test_readme_package_lists_match_manifest():
    validate_readme_package_lists(
        load_manifest(),
        (PROJECT_ROOT_DIR / "cli/README.md").read_text(),
        (PROJECT_ROOT_DIR / "src/catbot_supervisor_pi/README.md").read_text(),
    )


def test_workflow_test_list_matches_manifest():
    validate_workflow(
        load_manifest(), (PROJECT_ROOT_DIR / ".github/workflows/policy.yml").read_text()
    )


def test_build_and_cli_consumers_read_manifest():
    validate_consumers(
        (PROJECT_ROOT_DIR / "build.sh").read_text(),
        (PROJECT_ROOT_DIR / "cli/ros-build.js").read_text(),
        (PROJECT_ROOT_DIR / "cli/package.test.js").read_text(),
    )


def test_configuration_does_not_duplicate_default_values():
    validate_configuration_no_default_values(
        (PROJECT_ROOT_DIR / "src/catbot_supervisor_pi/CONFIGURATION.md").read_text(),
        {**RPI_DEFAULTS, **FOUNDATION_DEFAULTS},
    )


def test_launch_arguments_come_from_default_owners():
    manifest = load_manifest()
    launch_file = manifest["launch_entry_points"][0]["launch_file"]
    validate_launch_defaults((PROJECT_ROOT_DIR / launch_file).read_text(), manifest)


def test_manifest_negative_controls():
    manifest = load_manifest()

    renamed = copy.deepcopy(manifest)
    renamed["pi_packages"][0]["name"] = "foundation_renamed"
    with pytest.raises(AssertionError):
        validate_manifest(renamed)

    dropped = copy.deepcopy(manifest)
    dropped["common_packages"] = dropped["common_packages"][:-1]
    with pytest.raises(AssertionError):
        validate_manifest(dropped)

    bad_root = copy.deepcopy(manifest)
    bad_root["pi_packages"][0]["root"] = "src/does_not_exist"
    with pytest.raises(AssertionError):
        validate_manifest(bad_root)

    with pytest.raises(AssertionError):
        validate_readme_package_lists(
            renamed,
            (PROJECT_ROOT_DIR / "cli/README.md").read_text(),
            (PROJECT_ROOT_DIR / "src/catbot_supervisor_pi/README.md").read_text(),
        )

    workflow = (PROJECT_ROOT_DIR / ".github/workflows/policy.yml").read_text()
    verification = json.loads(
        (PROJECT_ROOT_DIR / "verification-manifest.json").read_text()
    )
    for step in verification["steps"]:
        step["commands"] = [
            [
                "tests/gone.py" if part == "tests/test_log_retention.py" else part
                for part in command
            ]
            for command in step.get("commands", [])
        ]
    with pytest.raises(AssertionError):
        validate_workflow(manifest, workflow, verification)
    with pytest.raises(AssertionError):
        validate_workflow(
            manifest, workflow.replace("scripts/verify.py", "scripts/gone.py")
        )


def test_defaults_negative_controls():
    configuration = (
        PROJECT_ROOT_DIR / "src/catbot_supervisor_pi/CONFIGURATION.md"
    ).read_text()
    default_names = {**RPI_DEFAULTS, **FOUNDATION_DEFAULTS}

    table = (
        configuration
        + "\n| Launch argument | Default |\n| --- | ---: |\n| `tick_period_seconds` | "
        "0.02 |\n"
    )
    with pytest.raises(AssertionError):
        validate_configuration_no_default_values(table, default_names)

    inline = configuration + "\n`body_timeout` (default 0.5) bounds state receipt.\n"
    with pytest.raises(AssertionError):
        validate_configuration_no_default_values(inline, default_names)

    parenthesized = configuration + "\nOther settings are `max_temperature_c` (80).\n"
    with pytest.raises(AssertionError):
        validate_configuration_no_default_values(parenthesized, default_names)

    launch = (
        PROJECT_ROOT_DIR / "src/catbot_supervisor_pi/launch/rpi.launch.py"
    ).read_text()
    with pytest.raises(AssertionError):
        validate_launch_defaults(
            launch.replace("**FOUNDATION_DEFAULTS", "**{}"), load_manifest()
        )
    for original, changed in [
        ('default_value="python"', 'default_value="rust"'),
        ('"catbot_supervisor_rs"', '"unknown_backend"'),
    ]:
        with pytest.raises(AssertionError):
            validate_launch_defaults(launch.replace(original, changed), load_manifest())
