import subprocess

Import("env")


def firmware_revision():
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--verify", "HEAD"],
            cwd=env.subst("$PROJECT_DIR"),
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()[:7]
    except (OSError, subprocess.CalledProcessError):
        # Source archives may have no Git metadata.
        return "unknown"


revision = firmware_revision()
print("Firmware Revision: " + revision)
env.Append(BUILD_FLAGS=['-D AUTO_VERSION=\\"' + revision + '\\"'])
