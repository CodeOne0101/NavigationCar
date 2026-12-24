"""Build real portable firmware modules and execute their ARM instructions offline."""
from pathlib import Path
import argparse
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE / ".deps"))
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--compiler-bin", default="D:/keil/ARM/ARMCLANG/bin")
    args = parser.parse_args()
    tools = Path(args.compiler_bin)
    out = HERE / "build"
    out.mkdir(exist_ok=True)
    sources = [HERE / "test_modules.c"] + [ROOT / "Modules" / (name + ".c") for name in
               ("usb_protocol", "control_session", "chassis_kinematics", "motor", "pid")]
    objects = []
    for source in sources:
        obj = out / (source.stem + ".o")
        subprocess.run([str(tools / "armclang.exe"), "--target=arm-arm-none-eabi", "-mcpu=cortex-m4",
                        "-mfloat-abi=soft", "-mfpu=none", "-mthumb", "-std=c99", "-O1", "-g",
                        "-Wall", "-Wextra", "-Werror", "-I" + str(ROOT / "Modules"),
                        "-I" + str(ROOT / "Config"), "-c", str(source), "-o", str(obj)], check=True)
        objects.append(str(obj))
    image = out / "test_modules.axf"
    subprocess.run([str(tools / "armlink.exe"), "--cpu=Cortex-M4", "--entry=run_tests",
                    "--ro_base=0x10000", "--rw_base=0x20000000", "--output=" + str(image), *objects], check=True)
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.mem_map(0x10000, 0x200000)
    uc.mem_map(0x20000000, 0x20000)
    with image.open("rb") as stream:
        elf = ELFFile(stream)
        for segment in elf.iter_segments():
            if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
                uc.mem_write(segment["p_vaddr"], segment.data())
        symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
    stop = 0x200000
    uc.reg_write(UC_ARM_REG_SP, 0x2001fff0)
    uc.reg_write(UC_ARM_REG_LR, stop | 1)
    uc.emu_start(symbols["run_tests"] | 1, stop, count=10_000_000)
    if uc.reg_read(UC_ARM_REG_PC) != stop:
        raise RuntimeError("ARM test execution did not finish within the instruction budget")
    checks = int.from_bytes(uc.mem_read(symbols["test_checks"], 4), "little")
    failed = int.from_bytes(uc.mem_read(symbols["test_failure_line"], 4), "little")
    if failed or uc.reg_read(UC_ARM_REG_R0):
        raise AssertionError(f"C test failed at test_modules.c:{failed}, checks={checks}")
    print(f"PASS: {checks} assertions in actual ARM C modules")
    print("CRC vectors, damaged/fragmented/coalesced frames, grants, timeout, wraparound, kinematics, feedback, PID")


if __name__ == "__main__":
    main()
