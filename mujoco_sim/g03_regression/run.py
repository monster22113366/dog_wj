#!/usr/bin/env python3
"""Run the frozen G03 software-only simulation matrix with a fresh dw_sim."""
import argparse, concurrent.futures, hashlib, json, os, pathlib, re, subprocess

PHYSICS = "90bc997a73efc90624a120f63eccd67441dfc6c705cd537357508f44757880ba"
MODEL = "c88bd77c17b9e0e8c7df00c96e4df11d8319e818f71379867eb99442a710a019"
ROOT = pathlib.Path(__file__).resolve().parent.parent
MATRIX = (
    *(f"{name}:{dt}" for name in ("all", "held", "park60") for dt in (1000, 500, 250, 125)),
    "near:500", "f30:500", "b30:500", "low:500", "repeat:500",
    "stop:500", "stale:500", "gaitstop:500", "lowerstop:500",
)

def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("binary", type=pathlib.Path)
    ap.add_argument("output", type=pathlib.Path)
    ap.add_argument("cases", nargs="*", choices=None)
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    exe, out = args.binary.resolve(), args.output.resolve()
    if out.is_relative_to(ROOT.parent):
        ap.error("output must be outside the source tree")
    runtime = json.loads(subprocess.check_output([exe, "--runtime-identity"], text=True))
    if (runtime["header"], runtime["runtime"], runtime["sha256"]) != (4000000, 4000000, PHYSICS):
        raise SystemExit("unexpected runtime library")
    if sha(ROOT / "models" / "flat.xml") != MODEL:
        raise SystemExit("unexpected model")
    cases = args.cases or MATRIX
    if len(set(cases)) != len(cases) or any(s not in MATRIX for s in cases):
        ap.error("duplicate or unapproved scenario")
    out.mkdir(parents=True)
    (out / "matrix_identity.json").write_text(json.dumps({
        "binary": str(exe), "binary_sha256": sha(exe), "runtime": runtime, "model_sha256": MODEL,
        "cases": cases, "target_control_period_us": 2000,
    }, indent=2) + "\n")

    def run(spec):
        scenario, us = spec.split(":")
        name = "low" if scenario == "repeat" else scenario
        cfg = ROOT / "g03_regression" / "configs" / name
        dst = out / spec
        dst.mkdir()
        settings = (cfg / "settings").read_text()
        replacements = {"step_us": int(us)}
        if name in ("near", "park60", "stale", "gaitstop"):
            replacements["duration"] = {"near":125, "park60":77,"stale":11,"gaitstop":11}[name]
        for key, value in replacements.items():
            settings, count = re.subn(rf"(?m)^{key} [^\n]+", f"{key} {value}", settings)
            if count != 1:
                raise ValueError(f"expected a single {key}")
        (dst / "settings").write_text(settings)
        (dst / "script").write_bytes((cfg / "script").read_bytes())
        with (dst / "process.log").open("wb") as log:
            subprocess.run([exe, dst], cwd=ROOT, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT, check=True)
        if json.loads((dst / "runtime.json").read_text()) != runtime:
            raise RuntimeError(f"{spec}: runtime identity differs")
        if not (dst / "ticks0.csv").stat().st_size:
            raise RuntimeError(f"{spec}: missing trace")
        return spec

    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, min(args.jobs, 8))) as pool:
        for item in pool.map(run, cases):
            print(item, "trace complete", flush=True)

if __name__ == "__main__":
    main()

