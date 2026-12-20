#!/usr/bin/env python3
"""
Static Verilog-2001 Structural, Port-Connectivity, and Flow Configuration Linter
for Lumina-IoT-130 (zero external dependencies).
"""

import json
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def strip_comments(src: str) -> str:
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//.*", "", src)
    return src


def extract_modules(files):
    modules = {}
    for path in files:
        text = strip_comments(path.read_text())
        for m in re.finditer(
            r"\bmodule\s+(\w+)\s*(?:#\s*\((.*?)\)\s*)?\((.*?)\)\s*;",
            text,
            flags=re.S,
        ):
            mod_name = m.group(1)
            port_block = m.group(3)
            ports = []
            for line in port_block.split(","):
                line = line.strip()
                if not line:
                    continue
                # Extract last identifier in ANSI port declaration
                ids = re.findall(r"\b(\w+)\b", line)
                if ids:
                    ports.append(ids[-1])
            modules[mod_name] = {"file": path, "ports": set(ports)}
    return modules


def check_balance(path: Path, text: str):
    errors = []
    # Strip string literals & preprocessor directives
    clean = re.sub(r'"[^"]*"', '""', text)
    clean = re.sub(r"`\w+.*", "", clean)

    pairs = [
        ("module", "endmodule"),
        ("function", "endfunction"),
        ("task", "endtask"),
        ("begin", "end"),
        ("case", "endcase"),
    ]
    for opener, closer in pairs:
        n_open = len(re.findall(rf"\b{opener}\b", clean))
        n_close = len(re.findall(rf"\b{closer}\b", clean))
        if n_open != n_close:
            errors.append(
                f"{path.relative_to(ROOT)}: unbalanced {opener}/{closer} ({n_open} vs {n_close})"
            )

    for a, b in [("(", ")"), ("[", "]"), ("{", "}")]:
        if clean.count(a) != clean.count(b):
            errors.append(
                f"{path.relative_to(ROOT)}: unbalanced '{a}'/'{b}' ({clean.count(a)} vs {clean.count(b)})"
            )
    return errors


def check_instantiations(files, modules):
    errors = []
    known = set(modules.keys())
    inst_count = 0

    for path in files:
        text = strip_comments(path.read_text())
        # Remove `ifdef PDK_* blocks that reference external foundry hard cells
        text = re.sub(
            r"`ifdef\s+PDK_.*?`else",
            "",
            text,
            flags=re.S,
        )
        # Find instantiations of known modules
        for mod_name in known:
            pattern = re.compile(
                rf"\b{mod_name}\s+(?:#\s*\([^;]*?\)\s*)?(\w+)\s*\((.*?)\)\s*;",
                flags=re.S,
            )
            for m in pattern.finditer(text):
                inst_name = m.group(1)
                if inst_name in ("module", "endmodule"):
                    continue
                body = m.group(2)
                connected = re.findall(r"\.(\w+)\s*\(", body)
                if not connected:
                    continue
                inst_count += 1
                expected = modules[mod_name]["ports"]
                conn_set = set(connected)

                if len(connected) != len(conn_set):
                    errors.append(
                        f"{path.relative_to(ROOT)}: duplicate port binding in {mod_name} {inst_name}"
                    )
                unknown_ports = conn_set - expected
                missing_ports = expected - conn_set
                if unknown_ports:
                    errors.append(
                        f"{path.relative_to(ROOT)}: unknown port(s) {sorted(unknown_ports)} on {mod_name} {inst_name}"
                    )
                if missing_ports:
                    errors.append(
                        f"{path.relative_to(ROOT)}: missing port(s) {sorted(missing_ports)} on {mod_name} {inst_name}"
                    )
    return errors, inst_count


def check_flow_configs():
    errors = []
    checked = 0
    for rel in ["flow/ihp_sg13g2/config.json", "flow/sky130/config.json"]:
        cfg_path = ROOT / rel
        if not cfg_path.exists():
            errors.append(f"Missing flow config: {rel}")
            continue
        data = json.loads(cfg_path.read_text())
        checked += 1
        for vf in data.get("VERILOG_FILES", []):
            if vf.startswith("dir::"):
                target = (cfg_path.parent / vf[5:]).resolve()
                if not target.exists():
                    errors.append(f"{rel}: missing VERILOG_FILES target {vf}")
        for key in ["PNR_SDC_FILE", "SIGNOFF_SDC_FILE", "FP_PIN_ORDER_CFG"]:
            val = data.get(key, "")
            if val.startswith("dir::"):
                target = (cfg_path.parent / val[5:]).resolve()
                if not target.exists():
                    errors.append(f"{rel}: missing {key} target {val}")
    return errors, checked


def main():
    rtl_files = sorted((ROOT / "rtl").rglob("*.v"))
    tb_files = sorted((ROOT / "tb").rglob("*.v"))
    all_v = rtl_files + tb_files

    print("=" * 72)
    print("Lumina-IoT-130 Static Verilog & LibreLane Flow Consistency Check")
    print("=" * 72)

    modules = extract_modules(all_v)
    errors = []

    for f in all_v:
        errors.extend(check_balance(f, strip_comments(f.read_text())))

    inst_errs, inst_count = check_instantiations(all_v, modules)
    errors.extend(inst_errs)

    flow_errs, flow_count = check_flow_configs()
    errors.extend(flow_errs)

    print(f"  Scanned RTL files        : {len(rtl_files)}")
    print(f"  Scanned Testbench files  : {len(tb_files)}")
    print(f"  Modules parsed           : {len(modules)}")
    print(f"  Port-checked instances   : {inst_count}")
    print(f"  LibreLane configs checked: {flow_count}")

    if errors:
        print("\n[FAIL] Static check found issues:")
        for e in errors:
            print(f"  - {e}")
        sys.exit(1)

    print("\n[PASS] All Verilog modules, port bindings, and PDK flow configs are clean!")


if __name__ == "__main__":
    main()
