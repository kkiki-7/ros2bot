"""Validate a Nav2 map YAML and its image without ROS or robot I/O."""
import argparse
import json
from pathlib import Path
import sys

from mapping_checkpoint import validate_map_yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('yaml_path', type=Path)
    parser.add_argument('--checkpoint-dir', type=Path)
    args = parser.parse_args()
    yaml_path = args.yaml_path.resolve()
    directory = (args.checkpoint_dir or yaml_path.parent).resolve()
    try:
        _, image = validate_map_yaml(directory, yaml_path)
    except RuntimeError as exc:
        print(json.dumps({'status': 'FAIL', 'error': str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps({'status': 'PASS', 'yaml': str(yaml_path), 'image': str(image)}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
