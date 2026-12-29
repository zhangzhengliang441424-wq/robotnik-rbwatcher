"""Create a relocatable, auditable evidence bundle. Do not run any saved user code."""
import json
from hashlib import sha256
from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory

from check_live import audit
from records import INPUT_FILES, artifact


def archive(directory, destination):
    run, out = Path(directory).resolve(), Path(destination).resolve()
    if out.exists() or out.is_relative_to(run):
        raise ValueError('请选择实验目录外尚不存在的新目录')
    before = audit(run, write=False)
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out.parent, prefix='.archive-') as scratch:
        bundle = Path(scratch) / 'experiment'
        bundle.mkdir()
        for name in ('run.json', 'allocator.py', 'algorithm.py', 'estimator.py', *INPUT_FILES.values(),
                     'flight/revision', 'flight/simulator.json', 'localization.csv', 'localization.json',
                     'attempt_positions.csv'):
            src = run / name
            if src.is_file():
                if not src.resolve().is_relative_to(run):
                    raise ValueError(f'Unexpected input outside the run: {name}')
                (bundle / name).parent.mkdir(exist_ok=True)
                copyfile(src, bundle / name)
        state = json.loads((run / 'status.json').read_text())
        with (bundle / 'events.jsonl').open('w') as stream:
            for line in (run / 'events.jsonl').read_text().splitlines():
                event = json.loads(line)
                if event['event'] == 'succeeded':
                    token, task = event['token'], event['task']
                    src = artifact(run, event['evidence'])
                    if state['robots'][event['robot']]['mobility'] == 'air':
                        dest = bundle / 'flight' / token / 'observation.json'
                    elif state['source'] in ('model', 'replay'):
                        dest = bundle / 'replay' / (token + '.json')
                    else:
                        dest = bundle / 'samples' / ('oath_' + token) / src.name
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    copyfile(src, dest)
                    if state['robots'][event['robot']]['mobility'] == 'air' and state['flight']['profile'] in ('gazebo', 'field'):
                        copyfile(src.with_name('frame.png'), dest.with_name('frame.png'))
                    event['evidence'] = state['evidence'][task] = str(dest.relative_to(bundle))
                stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')
        (bundle / 'status.json').write_text(json.dumps(state, indent=2, allow_nan=False) + '\n')
        # This indexes the files needed by lab check. Bulk flight logs remain in the source run.
        hashes = {str(f.relative_to(bundle)): sha256(f.read_bytes()).hexdigest()
                  for f in sorted(bundle.rglob('*')) if f.is_file()}
        (bundle / 'archive.json').write_text(json.dumps(dict(version=1, source_run=run.name, sha256=hashes),
                                                      indent=2) + '\n')
        if audit(bundle) != before:
            raise ValueError('Portable copy does not match the audited run')
        bundle.rename(out)
    return out
