"""Check archived calibration links and write a reproducible integrity manifest."""
import csv
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    for directory in (ROOT, ROOT / 'yaw_damping_candidate'):
        metadata = json.loads((directory / 'axis_calibration.json').read_text())
        assert metadata['board_serial'] == 'D4-B14D-9BA6-62BD-82C8-8C87-0F94'
        assert metadata['controller_config_sha256'] == sha(directory / 'current_board.calibrated.yaml')
    manifest = {}
    for path in sorted(ROOT.rglob('*')):
        if not path.is_file() or path.name == 'manifest.json' or '__pycache__' in path.parts:
            continue
        if path.suffix == '.json':
            json.loads(path.read_text())
        entry = dict(bytes=path.stat().st_size, sha256=sha(path))
        if path.suffix == '.csv':
            with path.open(newline='') as handle:
                reader = csv.reader(handle)
                header = next(reader)
                count = 0
                for row in reader:
                    assert len(row) == len(header), (path, count)
                    count += 1
                entry.update(data_rows=count, columns=len(header))
        manifest[path.relative_to(ROOT).as_posix()] = entry
    (ROOT / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'Validated {len(manifest)} files and both board/config SHA256 links.')


if __name__ == '__main__':
    main()
