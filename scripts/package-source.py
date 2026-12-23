"""Package the project sources and the deployment model for this release."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile

ROOT = Path(__file__).resolve().parents[1]
DIRECTORIES = (
    'robot_interface', 'robot_link', 'wheelleg_rl', 'model_tools', 'scripts',
    'calibration', 'deploy', 'docs', '下位机', '模型',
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
            if path.suffix == '.zip':
                continue
            yield path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    config = json.loads((ROOT / 'deploy/ground_config.json').read_text())
    folder = 'wheelleg-' + config['release']
    parser.add_argument('--output', type=Path, default=ROOT / 'outputs/releases' / (folder + '.zip'))
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output exists; choose a new filename')
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    assessment = json.loads((ROOT / 'deploy/policy/acceptance.json').read_text())
    for name, key in (('policy.onnx', 'onnx_sha256'), ('policy_spec.json', 'spec_sha256')):
        if sha(ROOT / 'deploy/policy' / name) != config['policy'][key] or assessment[key] != config['policy'][key]:
            raise ValueError('Deployment policy/spec mismatch: ' + name)
    paths = list(source_files())
    manifest = {'release': config['release'], 'scope': 'Current sources and selected model; no Git history',
                'files': {p.relative_to(ROOT).as_posix(): sha(p) for p in paths}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(args.output, 'x', zipfile.ZIP_DEFLATED) as archive:
        for path in paths:
            archive.write(path, folder + '/' + path.relative_to(ROOT).as_posix())
        archive.writestr(folder + '/SOURCE_MANIFEST.json', json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({'output': str(args.output), 'files': len(paths),
                      'bytes': args.output.stat().st_size, 'sha256': sha(args.output)}, ensure_ascii=False))


if __name__ == '__main__':
    main()
