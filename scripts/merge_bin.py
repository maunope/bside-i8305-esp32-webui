import os
import subprocess

Import("env")


def merge_bin(source, target, env):
    build_dir = env.subst("$BUILD_DIR")
    app_bin = str(target[0])
    out_bin = os.path.join(build_dir, "firmware-factory.bin")

    board_config = env.BoardConfig()
    mcu = board_config.get("build.mcu", "esp32")
    flash_mode = env.subst("${__get_board_flash_mode(__env__)}") or "dio"
    flash_freq = env.subst("${__get_board_f_image(__env__)}") or "40m"
    flash_size = board_config.get("upload.flash_size", "4MB")
    app_offset = env.subst("$ESP32_APP_OFFSET") or "0x10000"

    esptool_py = env.subst("$OBJCOPY")
    python_exe = env.subst("$PYTHONEXE")

    cmd = [
        python_exe,
        esptool_py,
        "--chip", mcu,
        "merge_bin",
        "-o", out_bin,
        "--flash_mode", flash_mode,
        "--flash_freq", flash_freq,
        "--flash_size", flash_size,
    ]

    for offset, img_path in env.get("FLASH_EXTRA_IMAGES", []):
        cmd.extend([str(offset), env.subst(str(img_path))])

    cmd.extend([app_offset, app_bin])

    rel_out = os.path.relpath(out_bin, env["PROJECT_DIR"])
    print(f"[merge_bin] Creating {rel_out} ({mcu}, {flash_mode}/{flash_freq}/{flash_size})")
    subprocess.check_call(cmd)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_bin)
