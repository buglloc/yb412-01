import os
import subprocess

Import("env")


def set_fuses(source, target, build_env):
    del source, target

    package_dir = build_env.PioPlatform().get_package_dir(
        "framework-arduino-megaavr-megatinycore"
    )
    if not package_dir:
        raise RuntimeError("megaTinyCore package is not installed")

    programmer = os.path.join(package_dir, "tools", "prog.py")
    upload_flags = [build_env.subst(str(flag)) for flag in build_env.get("UPLOAD_FLAGS", [])]
    command = [
        build_env.subst("$PYTHONEXE"),
        programmer,
        *upload_flags,
        "--fuses",
        "0:0x00",  # WDTCFG: watchdog disabled.
        "1:0x58",  # BODCFG: sampled while active, disabled in sleep.
        "2:0x02",  # OSCCFG: calibrated 20 MHz oscillator.
        "--fuses_print",
    ]
    subprocess.run(command, check=True)


env.AddCustomTarget(
    name="set_fuses",
    dependencies=None,
    actions=set_fuses,
    title="Set and verify low-power fuses",
    description="Programs WDTCFG/BODCFG/OSCCFG and prints all fuse values",
)
