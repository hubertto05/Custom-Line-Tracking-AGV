#!/usr/bin/env python3
"""Build and run the configured Unity suites without the PIO test runner.

Run from any directory with Python. Requires the same GCC and Unity sources
already used by the PlatformIO native environment. No UART or hardware access.
"""
from __future__ import annotations

import argparse
import datetime
import json
import os
from pathlib import Path
import re
import subprocess
import sys


SUITES = ("test_simple_core", "test_color", "test_line_guide", "test_pd_contract", "test_kiet17", "test_kit_model")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc", default=r"C:\msys64\ucrt64\bin\gcc.exe")
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[1]
    compiler = Path(args.gcc).resolve()
    unity = Path("vendor/Unity/src")
    if not compiler.is_file() or not (project / unity / "unity.c").is_file():
        parser.error("GCC or .pio/libdeps/native/Unity/src/unity.c is missing")
    verification = project / "verification"
    binaries = verification / "native_direct"
    binaries.mkdir(parents=True, exist_ok=True)
    sources = []
    for path in sorted((project / "src").rglob("*.c")):
        relative = path.relative_to(project).as_posix()
        if (relative.startswith(("src/bsp/stm32/", "src/estimation/"))
                or relative in ("src/app/main.c", "src/control/gain_design.c")):
            continue
        sources.append(relative)
    env = dict(os.environ)
    env["PATH"] = str(compiler.parent) + os.pathsep + env.get("PATH", "")
    flags = ["-std=gnu11", "-DAGV_NATIVE=1", "-DUNIT_TEST=1", "-I", "src",
             "-I", unity.as_posix(), "-Wall", "-Wextra", "-Wshadow",
             "-Wdouble-promotion"]
    summary = {
        "timestamp": datetime.datetime.now().astimezone().isoformat(),
        "compiler": str(compiler),
        "source_filter": "+<*> -<bsp/stm32/> -<app/main.c> -<estimation/> -<control/gain_design.c>",
        "source_count": len(sources),
        "hardware_access": False,
        "suites": [],
    }
    log_path = verification / "test_native_kiet17.log"
    summary_path = verification / "test_native_kiet17.json"
    with log_path.open("w", encoding="utf8", newline="\n") as log:
        def record(text: str) -> None:
            log.write(text + "\n")
            log.flush()

        record("Direct GCC + Unity native tests; no UART/hardware access")
        record("Timestamp: " + summary["timestamp"])
        record("Compiler: " + str(compiler))
        for suite in SUITES:
            entry = {"suite": suite, "result": "FAIL"}
            target = "verification/native_direct/" + suite + ".exe"
            command = [str(compiler), *flags, *sources, (unity / "unity.c").as_posix(),
                       "test/" + suite + "/test_main.c", "-lm", "-o", target]
            entry["compile_command"] = command
            print("Compiling " + suite, flush=True)
            record("\n=== " + suite + " ===")
            record(subprocess.list2cmdline(command))
            try:
                compiled = subprocess.run(command, cwd=project, env=env,
                                          capture_output=True, text=True,
                                          encoding="utf8", errors="replace", timeout=60)
                entry["compile_exit"] = compiled.returncode
                record(compiled.stdout + compiled.stderr)
                if compiled.returncode != 0:
                    print(suite + ": COMPILE FAILED", flush=True)
                    summary["suites"].append(entry)
                    continue
                print("Running " + suite, flush=True)
                ran = subprocess.run([target], cwd=project, env=env,
                                     capture_output=True, text=True,
                                     encoding="utf8", errors="replace", timeout=30)
                entry["run_exit"] = ran.returncode
                output = ran.stdout + ran.stderr
                record(output)
                totals = re.search(r"(\d+) Tests (\d+) Failures (\d+) Ignored", output)
                if totals:
                    entry.update(zip(("tests", "failures", "ignored"),
                                     map(int, totals.groups())))
                if ran.returncode == 0 and totals and entry["failures"] == 0:
                    entry["result"] = "PASS"
                print(suite + ": " + entry["result"] + " "
                      + str(entry.get("tests", "?")) + " tests", flush=True)
            except subprocess.TimeoutExpired as error:
                entry["error"] = "Timeout after " + str(error.timeout) + " seconds"
                record(entry["error"])
                print(suite + ": TIMEOUT", flush=True)
            summary["suites"].append(entry)
        summary["all_passed"] = (len(summary["suites"]) == len(SUITES)
                                 and all(x["result"] == "PASS" for x in summary["suites"]))
        summary["tests_total"] = sum(x.get("tests", 0) for x in summary["suites"])
        record("\nAll passed: " + str(summary["all_passed"]))
        record("Total tests: " + str(summary["tests_total"]))
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
                            encoding="utf8")
    print("Log: " + str(log_path), flush=True)
    print("Summary: " + str(summary_path), flush=True)
    return 0 if summary["all_passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
