#!/usr/bin/env python3
"""Generate a full-firmware diagnostic sketch with compile-time forced LOW motor outputs.
Does not upload, open serial or send ROS commands. Never use this build for driving.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    source = Path(__file__).resolve().parents[1]
    output = args.output.resolve()
    if output == source or source in output.parents:
        parser.error('Diagnostic output must be outside the production sketch')
    output.mkdir(parents=True, exist_ok=True)
    manifest = {}
    main_source = source/'AmrRosBase.ino'
    text = main_source.read_text()
    if '#if defined(AMR_ZERO_OUTPUT_DIAGNOSTICS)' not in text:
        raise RuntimeError('Production source has no diagnostic motor-isolation guard')
    (output/(output.name+'.ino')).write_text(
        '// GENERATED FULL-FIRMWARE ZERO-OUTPUT DIAGNOSTIC. NEVER USE FOR DRIVING.\n'
        '#define AMR_ZERO_OUTPUT_DIAGNOSTICS 1\n'+text)
    for path in [main_source, *sorted(source.glob('*.h'))]:
        manifest[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
        if path.suffix == '.h': shutil.copy2(path, output/path.name)
    (output/'source-manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    print('Generated forced-zero diagnostics:', output)
    print('Normal firmware does not recognize DIAG_* commands.')


if __name__ == '__main__': main()
