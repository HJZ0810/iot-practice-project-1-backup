"""Compile the real mission/board C files against the host fixture. Requires Python 3 and GCC."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--cc", default=os.getenv("CC") or shutil.which("gcc"))
parser.add_argument("--baseline", type=Path, help="unpacked v1.0.0 archive for the RED checks")
args = parser.parse_args()
if not args.cc:
    parser.error("pass --cc with the path to a host C compiler")
root = Path(__file__).resolve().parents[1]
source = args.baseline.resolve() if args.baseline else root
fixtures = root / "tests"
headers = ("esp_err.h", "esp_timer.h", "esp_attr.h", "esp_rom_sys.h", "esp_rom_gpio.h", "esp_check.h", "soc/gpio_sig_map.h",
           "hal/gpio_ll.h", "soc/gpio_struct.h", "driver/gpio.h", "driver/ledc.h",
           "driver/mcpwm_prelude.h", "driver/pulse_cnt.h", "driver/uart.h")
suites = (
    ("mission_regression", ["mission.c", "settings.c"], ["-DCAR_HOST"]),
    ("board_regression", ["board.c"], []),
)
exit_codes = []
with tempfile.TemporaryDirectory(prefix="trail-host-") as scratch:
    temp = Path(scratch)
    if not args.baseline:
        suites += (
            ("entry38", ["course.c","settings.c","line_follow.c"], ["-DCAR_HOST"]),
            ("balance35", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("corner34", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("arc33", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("sway32", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("launch30", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("race29", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("learning27", ["race_nav.c"], ["-DCAR_HOST"]),
            ("exit27", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("patch25", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("sprint", ["mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("drive_1622", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1621", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1620", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1619_motion", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1619", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1618", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1617", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1616", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1615", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1612", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_1611", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_169", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_168", ["mission.c","settings.c","line_follow.c"], ["-DCAR_HOST"]),
            ("drive_167", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_166", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("pan_servo_regression", ["settings.c"], ["-DCAR_HOST"]),
            ("drive_164", ["race_drift.c","mission.c","settings.c","line_follow.c","race_nav.c"], ["-DCAR_HOST"]),
            ("drive_163", ["mission.c","line_follow.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_162", ["course.c","line_follow.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_161", ["mission.c","settings.c"], ["-DCAR_HOST"]),
            ("drive_160", ["mission.c", "race_nav.c", "settings.c"], ["-DCAR_HOST"]),
            ("race_nav_regression", ["race_nav.c"], ["-DCAR_HOST"]),
            ("g2_inputs_regression", ["settings.c"], ["-DCAR_HOST"]),
            ("course_replay", ["mission.c", "settings.c"], ["-DCAR_HOST"]),
            ("line_follow_regression", ["line_follow.c", "settings.c", "ai_track.c", "gray_model.c"], ["-DCAR_HOST"]),
            ("course_regression", ["course.c", "line_follow.c", "settings.c"], ["-DCAR_HOST"]),
        )
    for name in headers:
        path = temp / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('#include "idf_stub.h"\n', encoding="utf-8")
    freertos = temp / "freertos" / "FreeRTOS.h"
    freertos.parent.mkdir()
    freertos.write_text(
        "typedef int portMUX_TYPE;\n#define portMUX_INITIALIZER_UNLOCKED 0\n"
        "#define portENTER_CRITICAL(lock) ((void)(lock))\n#define portEXIT_CRITICAL(lock) ((void)(lock))\n",
        encoding="utf-8",
    )
    for suite, names, flags in suites:
        binary = temp / (suite + (".exe" if os.name == "nt" else ""))
        parameters = ["-DCHECK_V100"] if args.baseline else []
        subprocess.run([args.cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(temp), "-I", str(fixtures), "-I", str(source / "main"),
                        *flags, *parameters,
                        str(fixtures / f"{suite}.c"),
                        *(str(source / "main" / name) for name in names), "-lm", "-o", str(binary)],
                       check=True)
        exit_codes.append(subprocess.run([binary]).returncode)
        if not args.baseline and suite == "board_regression":
            exit_codes.append(subprocess.run([binary, "guard"]).returncode)
            exit_codes.append(subprocess.run([binary, "guard", "single"]).returncode)
raise SystemExit(1 if any(exit_codes) else 0)
