#!/usr/bin/env python3
"""Check bundled world/model URIs and mesh textures without a Gazebo cache."""
import argparse
from pathlib import Path
import re
import xml.etree.ElementTree as ET


def check_resources(simulation, px4_models):
    roots = [simulation / 'models', px4_models, Path('/usr/share/gazebo-11/models')]
    missing = []
    count = 0
    files = list((simulation / 'worlds').glob('*.world'))
    files += list((simulation / 'models').rglob('*.sdf'))
    for path in files:
        for element in ET.parse(path).iter('uri'):
            uri = (element.text or '').strip()
            if uri.startswith('model://'):
                relative = uri[len('model://'):].lstrip('/')
                candidates = [root / relative for root in roots]
            elif uri.startswith('file://media/'):
                candidates = [Path('/usr/share/gazebo-11') / uri[len('file://'):]]
            else:
                missing.append(f'{path}: unsupported URI {uri}')
                continue
            count += 1
            if not any(candidate.exists() for candidate in candidates):
                missing.append(f'{path}: missing {uri}')
    for model in (simulation / 'models').iterdir():
        if not model.is_dir():
            continue
        for mesh in model.rglob('*.dae'):
            for element in ET.parse(mesh).iter():
                if element.tag.rsplit('}', 1)[-1] != 'image':
                    continue
                for child in element.iter():
                    if child.tag.rsplit('}', 1)[-1] != 'init_from' or not child.text:
                        continue
                    name = child.text.strip()
                    if not ((mesh.parent / name).exists() or
                            (model / 'materials/textures' / Path(name).name).exists()):
                        missing.append(f'{mesh}: missing texture {name}')
        for material in model.rglob('*.material'):
            for texture in re.findall(r'^\s*texture\s+(\S+)', material.read_text(), re.MULTILINE):
                if not (model / 'materials/textures' / texture).exists():
                    missing.append(f'{material}: missing texture {texture}')
    if missing:
        raise RuntimeError('\n'.join(missing))
    print(f'Resources OK: {len(files)} world/model files, {count} URI references; no model cache required')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4-models', type=Path, required=True)
    args = parser.parse_args()
    check_resources(Path(__file__).resolve().parents[1], args.px4_models)
