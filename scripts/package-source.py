"""Export the current Gitee source tree, excluding local history and generated files."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[1]
DIRECTORIES = (
    'robot_interface', 'robot_link', 'wheelleg_rl', 'model_tools', 'scripts',
    'calibration', 'checkpoints', 'deploy', 'docs', '下位机', '模型',
)
FILES = ('.gitignore', 'README.md', 'CHANGELOG.md', 'requirements.in',
         'requirements.gpu.txt', 'requirements.linux.txt')
EXCLUDED_DIRS = {'.git', '__pycache__', '.pytest_cache', 'Build', 'RTE', 'artifacts'}
EXCLUDED_SUFFIXES = {'.pyc', '.pyo', '.log', '.jsonl', '.pid', '.hex', '.o', '.usdz'}


def source_files():
    for name in FILES:
        yield ROOT / name
    for name in DIRECTORIES:
        for path in sorted((ROOT / name).rglob('*')):
            relative = path.relative_to(ROOT)
            if not path.is_file() or path.is_symlink():
                continue
            if EXCLUDED_DIRS.intersection(relative.parts):
                continue
            if any(part == 'logs' or part.startswith('logs-') for part in relative.parts):
                continue
            if path.suffix in EXCLUDED_SUFFIXES or path.name.endswith('.monitor.csv'):
                continue
            if path.suffix == '.zip' and relative.as_posix() != 'checkpoints/latest/best_model.zip':
                continue
            yield path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'outputs/releases/wheelleg-latest-gitee.zip')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output exists; choose a new filename')
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    checkpoint = ROOT / 'checkpoints/latest'
    provenance = json.loads((checkpoint / 'provenance.json').read_text())
    for name, digest in provenance['files'].items():
        if sha(checkpoint / name) != digest:
            raise ValueError('Retained checkpoint file hash mismatch: ' + name)
    config = json.loads((ROOT / 'deploy/ground_config.json').read_text())
    if (checkpoint / 'policy_spec.json').read_bytes() != (ROOT / 'deploy/policy/policy_spec.json').read_bytes():
        raise ValueError('Checkpoint and deployment specs differ')
    assessment = json.loads((ROOT / 'deploy/policy/acceptance.json').read_text())
    if assessment.get('checkpoint_sha256') != sha(checkpoint / 'best_model.zip'):
        raise ValueError('Deployment assessment belongs to another checkpoint')
    for name, key in (('policy.onnx', 'onnx_sha256'), ('policy_spec.json', 'spec_sha256')):
        if sha(ROOT / 'deploy/policy' / name) != config['policy'][key]:
            raise ValueError('Deployment policy/spec mismatch: ' + name)
    paths = list(source_files())
    manifest = {'release': provenance['release'], 'scope': 'Current sources and selected model; no Git history',
                'files': {p.relative_to(ROOT).as_posix(): sha(p) for p in paths}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(args.output, 'x', zipfile.ZIP_DEFLATED) as archive:
        for path in paths:
            archive.write(path, 'wheelleg-latest/' + path.relative_to(ROOT).as_posix())
        archive.writestr('wheelleg-latest/SOURCE_MANIFEST.json', json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({'output': str(args.output), 'files': len(paths),
                      'bytes': args.output.stat().st_size, 'sha256': sha(args.output)}, ensure_ascii=False))


if __name__ == '__main__':
    main()
