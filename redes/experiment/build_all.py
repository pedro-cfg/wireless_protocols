#!/usr/bin/env python3
import subprocess
import shutil
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SERVER_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "../../ota_server"))
SDKCONFIG_PATH = os.path.join(SCRIPT_DIR, "sdkconfig")

ROLES = {
    "ROLE_SINK": ("build_sink", "sink.bin"),
    "ROLE_SENSOR": ("build_sensor", "sensor.bin"),
    "ROLE_REPEATER": ("build_repeater", "repeater.bin"),
}

HOME_DIR = os.path.expanduser("~")
IDF_PATH = os.path.join(HOME_DIR, ".espressif/v6.0.1/esp-idf")
IDF_PY = os.path.join(IDF_PATH, "tools/idf.py")
IDF_TOOLS_PY = os.path.join(IDF_PATH, "tools/idf_tools.py")


def get_idf_env():
    env = os.environ.copy()
    env["IDF_PATH"] = IDF_PATH
    env["IDF_TARGET"] = "esp32s3"
    env["IDF_CCACHE_ENABLE"] = "1"

    res = subprocess.run(
        [sys.executable, IDF_TOOLS_PY, "export", "--format=key-value"],
        capture_output=True,
        text=True,
        env=env,
        check=True,
    )
    for line in res.stdout.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            v = v.replace("$PATH", env.get("PATH", ""))
            env[k] = v
    return env


env = get_idf_env()


def run_cmd(cmd_list):
    print(f"\n▶ Running: {' '.join(cmd_list)}")
    res = subprocess.run(cmd_list, cwd=SCRIPT_DIR, env=env)
    if res.returncode != 0:
        print("\nError executing command!", file=sys.stderr)
        sys.exit(1)


os.makedirs(SERVER_DIR, exist_ok=True)

print("==================================================")
print("GENERATING EXPERIMENT BINARIES (INCREMENTAL)")
print(f"Destination: {SERVER_DIR}")
print("==================================================")

for role_macro, (build_subdir, output_filename) in ROLES.items():
    print(f"\n>>> Building variant: {output_filename} [{role_macro}] <<<")
    build_dir = os.path.join(SCRIPT_DIR, build_subdir)

    run_cmd([
        sys.executable,
        IDF_PY,
        "-B", build_dir,
        f"-DSDKCONFIG={SDKCONFIG_PATH}",
        f"-DEXTRA_CFLAGS=-D{role_macro}",
        "app",
    ])

    candidate_bins = [
        os.path.join(build_dir, "experiment_app.bin"),
        os.path.join(build_dir, "provisioner.bin"),
        os.path.join(build_dir, "redes.bin"),
    ]
    src_bin = next((b for b in candidate_bins if os.path.exists(b)), None)

    if not src_bin:
        print(f"Binary not found in {build_dir}!", file=sys.stderr)
        sys.exit(1)

    dest_bin = os.path.join(SERVER_DIR, output_filename)
    shutil.copyfile(src_bin, dest_bin)
    file_size_kb = os.path.getsize(dest_bin) / 1024
    print(f" Generated: {dest_bin} ({file_size_kb:.2f} KiB)")

print("\n==================================================")
print("All binaries were generated successfully!")
for _, (_, name) in ROLES.items():
    path = os.path.join(SERVER_DIR, name)
    if os.path.exists(path):
        print(f" - {name} ({os.path.getsize(path)/1024:.1f} KiB)")
print("==================================================")
