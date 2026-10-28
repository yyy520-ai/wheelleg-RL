"""Build a standalone Pi communication-test zip using the selected policy's exact interface."""
import hashlib
import json
from pathlib import Path
import zipfile


def main():
    root = Path(__file__).resolve().parents[1]
    run = Path((root/"outputs/wheelleg-ppo/recommended-run.txt").read_text(encoding="utf-8").strip())
    sources = [(file, "robot_link/"+file.name) for file in (root/"robot_link").iterdir()
               if file.suffix in (".py", ".md", ".json")]
    sources += [(run/"deployment/policy.onnx", "policy.onnx"),
                (run/"policy_spec.json", "policy_spec.json")]
    sources += [(root/"robot_interface"/name, "robot_interface/"+name)
                for name in ("__init__.py", "observation.py", "policy_runtime.py")]
    manifest = {"protocol_version":1, "mode":"TEST_ONLY", "source_run":str(run),
                "motor_commands_sent":False,
                "files":{name:hashlib.sha256(file.read_bytes()).hexdigest() for file,name in sources}}
    output = root/"outputs/robot-link-test.zip"
    with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED) as bundle:
        for file, name in sources:
            bundle.write(file, name)
        bundle.writestr("manifest.json", json.dumps(manifest, ensure_ascii=False, indent=2))
    print(json.dumps({"bundle":str(output), "source_run":str(run), "files":len(sources)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
