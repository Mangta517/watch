"""Build and exercise the real LVGL UI on a desktop with GCC and Pillow.

Run from any directory: python tests/ui/run.py
Hardware GPIO, backlight and sensor snapshots are stubbed. Nothing is flashed.
"""
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "tests/ui/output"
OUT.mkdir(parents=True, exist_ok=True)
gcc = shutil.which("gcc")
if not gcc:
    raise SystemExit("Desktop GCC is required (for example MinGW on Windows).")
includes = ["tests/ui/host", "Core/Inc", "application", "interface", "common", "Middlewares/LVGL", "Middlewares/LVGL/lvgl",
            "Middlewares/LVGL/lvgl/examples/porting"]
sources = sorted((ROOT / "Middlewares/LVGL/lvgl/src").rglob("*.c"))
args = ["-std=c99", "-O1", "-g", "-include", "tests/ui/host/platform.h"]
args += ["-I" + path for path in includes]
exe = OUT / ("ui_harness.exe" if sys.platform == "win32" else "ui_harness")
library = OUT / "lvgl.o"
response = OUT / "build.rsp"
dependencies = sources + list((ROOT / "Middlewares/LVGL").rglob("*.h")) + list((ROOT / "tests/ui/host").glob("*.h"))
if not library.exists() or max(p.stat().st_mtime for p in dependencies) > library.stat().st_mtime:
    library_args = args + [p.relative_to(ROOT).as_posix() for p in sources]
    library_args += ["-r", "-o", library.relative_to(ROOT).as_posix()]
    response.write_text("\n".join(library_args), encoding="utf-8")
    print("Building the project's LVGL renderer...", flush=True)
    subprocess.run([gcc, "@" + str(response)], cwd=ROOT, check=True)
print("Building and testing the watch UI...", flush=True)
dma_exe = OUT / "dma_harness.exe"
subprocess.run([gcc, "-Itests/sensors/host"] + args + ["-Iinterface", "-Wall", "-Wextra", "-Werror",
               "tests/ui/dma_harness.c", str(library), "-lm", "-o", str(dma_exe)], cwd=ROOT, check=True)
subprocess.run([str(dma_exe)], cwd=ROOT, check=True)
timeout_exe = OUT / "dma_timeout.exe"
subprocess.run([gcc, "-std=c99", "-O0", "-Wall", "-Wextra", "-Werror",
               "-include", "tests/sensors/host/i2c_platform.h",
               "-Itests/sensors/host", "-ICore/Inc", "-Iapplication", "-Iinterface", "-Icommon",
               "-IMiddlewares/LVGL", "-IMiddlewares/LVGL/lvgl",
               "tests/ui/dma_timeout_harness.c", "interface/lcd.c", "common/platform_delay.c", "interface/touch.c", "common/my_i2c.c",
               str(library), "-lm", "-o", str(timeout_exe)], cwd=ROOT, check=True)
subprocess.run([str(timeout_exe)], cwd=ROOT, check=True)
subprocess.run([str(timeout_exe), "wrap"], cwd=ROOT, check=True)
subprocess.run([str(timeout_exe), "slow"], cwd=ROOT, check=True)
subprocess.run([str(timeout_exe), "slow_wrap"], cwd=ROOT, check=True)
touch_sources = ["application/app_touch.c", "application/app_reset_ble.c",
                 "Middlewares/LVGL/lvgl/examples/porting/lv_port_indev_template.c"]
ui_sources = ["interface/watch_key.c", "tests/ui/ui_harness.c", "application/ui_widgets.c", "application/ui_sydney_font.c",
              "application/app_clock.c", "application/app_weather.c", "application/app_ble_service.c"]
battery = OUT / "app_battery.o"
# Keep the firmware lookup and table while the UI harness supplies its own sensor snapshot.
subprocess.run([gcc, "-std=c99", "-O1", "-Wall", "-Wextra", "-Werror",
                "-Itests/sensors/host", "-ICore/Inc", "-Iapplication", "-Iinterface",
                "-c", "application/app_battery.c", "-o", str(battery)], cwd=ROOT, check=True)
ui_args = [gcc, "tests/diagnostics/diag_stub.c", str(battery)] + args + touch_sources + ["-Wall", "-Wextra", "-Werror"]
subprocess.run(ui_args + ["-DAPP_DEBUG_TELEMETRY=1"] + ui_sources + [str(library), "-lm", "-o", str(exe)],
               cwd=ROOT, check=True)
subprocess.run([str(exe), "page_auto_sleep"], cwd=ROOT, check=True)
subprocess.run([str(exe), "battery_page"], cwd=ROOT, check=True)
subprocess.run([str(exe), "step_refresh"], cwd=ROOT, check=True)
subprocess.run([str(exe)], cwd=ROOT, check=True)
subprocess.run([str(exe), "cached_weather"], cwd=ROOT, check=True)
subprocess.run([str(exe), "page_lifecycle"], cwd=ROOT, check=True)
subprocess.run([str(exe), "render_perf"], cwd=ROOT, check=True)
subprocess.run([str(exe), "render_perf", "28"], cwd=ROOT, check=True)
quiet_exe = OUT / "ui_quiet.exe"
subprocess.run(ui_args + ["-DAPP_DEBUG_TELEMETRY=0"] + ui_sources + [str(library), "-lm", "-o", str(quiet_exe)],
               cwd=ROOT, check=True)
subprocess.run([str(quiet_exe), "page_auto_sleep"], cwd=ROOT, check=True)
subprocess.run([str(quiet_exe), "battery_page"], cwd=ROOT, check=True)
subprocess.run([str(quiet_exe), "step_refresh"], cwd=ROOT, check=True)
subprocess.run([str(quiet_exe)], cwd=ROOT, check=True)
subprocess.run([str(quiet_exe), "page_lifecycle"], cwd=ROOT, check=True)
from PIL import Image, ImageDraw, ImageFont

try:
    font = ImageFont.truetype("arial.ttf", 15)
    small = ImageFont.truetype("arial.ttf", 13)
except OSError:
    font = small = ImageFont.load_default()
def make_preview(names, titles, columns, filename):
    rows = (len(names) + columns - 1) // columns
    montage = Image.new("RGB", (30 + columns * 266, 66 + rows * 340), "#041426")
    draw = ImageDraw.Draw(montage)
    draw.text((28, 18), "ANALOG WATCH / 240 x 280 / ACTUAL LVGL RENDER", fill="#f4faff", font=font)
    for index, (name, title) in enumerate(zip(names, titles)):
        frame = Image.open(OUT / (name + ".ppm"))
        frame.save(OUT / (name + ".png"))
        x = 28 + (index % columns) * 266
        y = 61 + (index // columns) * 340
        draw.rounded_rectangle((x - 4, y - 4, x + 243, y + 283), radius=18, outline="#173b54", width=2)
        montage.paste(frame, (x, y))
        draw.text((x, y + 294), title, font=small, fill="#7eabc1")
    draw.text((28, montage.height - 20), "Preview uses simulated sensor data.", fill="#7eabc1", font=small)
    montage.save(OUT / filename)


make_preview(["watch", "settings", "settings_scrolled"], ["WATCH / HOME", "APPS / TOP", "APPS / SCROLLED"],
             3, "watch-ui-preview.png")
make_preview(["heart", "motion", "environment", "aht21", "phone_weather", "bluetooth_quiet", "display", "sport_mode"],
             ["HEART RATE", "COMPASS", "BAROMETER", "CLIMATE", "PHONE WEATHER", "BLUETOOTH", "SETTINGS", "SPORT MODE"],
             4, "watch-ui-details.png")
make_preview(["watch_midnight", "watch", "watch_measuring", "display_sport", "heart_auto_10min", "heart_history",
              "phone_weather", "battery_page_live"],
             ["MIDNIGHT", "LAST HEART RATE", "MEASURING", "SPORT / BLE", "AUTO INTERVAL", "HEART RATE HISTORY",
              "PHONE WEATHER", "BATTERY"], 4, "watch-ui-optimized.png")
make_preview(["altitude_history", "heart_history", "compass"],
             ["ALTITUDE HISTORY", "HEART RATE HISTORY", "OV-WATCH COMPASS / +X AXIS"],
             3, "sensor-visualization-preview.png")
make_preview(["battery_page_live", "battery_page_low", "battery_page_full", "battery_page_telemetry",
              "battery_page_waiting", "battery_page_hold", "battery_page_error"],
             ["LIVE / CURVE AND WATCH", "LOW BATTERY", "FULL / OUTSIDE CALIBRATION", "CALIBRATION / TELEMETRY",
              "STARTUP", "ADC HOLD", "ADC ERROR"],
             4, "battery-page-preview.png")
make_preview([f"weather_icon_{index}" for index in range(9)],
             ["CLEAR", "MAINLY CLEAR", "PARTLY CLOUDY", "FOG", "DRIZZLE", "RAIN", "SNOW", "THUNDERSTORM", "UNKNOWN"],
             3, "weather-icons-preview.png")
for name in ["watch", "motion_magnetic", "motion_calibrating", "motion_calibration_status", "motion_restored", "motion_save_failed",
             "bluetooth", "bluetooth_empty", "bluetooth_tx", "bluetooth_time",
             "watch_activity", "watch_synced", "watch_midnight", "watch_unsynced", "watch_seconds",
             "heart", "heart_details", "heart_measuring", "heart_no_signal", "heart_unavailable", "heart_auto_10min", "heart_auto_1min",
             "aht21", "aht21_measuring", "aht21_crc_error", "aht21_unavailable", "battery_waiting", "battery_error", "battery_low", "battery_empty", "battery_full", "phone_weather", "watch_climate"]:
    Image.open(OUT / (name + ".ppm")).save(OUT / (name + ".png"))
print("Preview:", OUT / "watch-ui-preview.png")
