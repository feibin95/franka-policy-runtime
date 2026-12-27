"""Download just the pinned research policy, image codec and live instruction encoder."""
from hashlib import sha256
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2] / 'artifacts/wam'
CODE = 'dde1e5bfe35c439499343c6d70e9cd32c96d0b36'
REVISION = 'c269c6e3a9c113b2b04187daf977c09486e2eadc'
FILES = {
    'smolwam': ('timiiowolabi/SmolWAM', REVISION, {
        'config.json': None,
        'model.safetensors': 'dd1f0341e2718fc8eaf616401c83b1a376d0780d34d31a825d8053180c25772a',
        'text_cache.safetensors': 'a2b6dc0bca98929000210b2aa9f26489570b88cd7bc2525f2dd410d0a1dda7a6'}),
    'wan': ('Wan-AI/Wan2.1-T2V-1.3B', '37ec512624d61f7aa208f7ea8140a131f93afc9a', {
        'Wan2.1_VAE.pth': '38071ab59bd94681c686fa51d75a1968f64e470262043be31f7a094e442fd981'}),
    'bert': ('google-bert/bert-base-uncased', '86b5e0934494bd15c9632b12f734a8a67f723594', {
        'config.json': None, 'tokenizer.json': None, 'tokenizer_config.json': None, 'vocab.txt': None,
        'model.safetensors': '68d45e234eb4a928074dfd868cead0219ab85354cc53d20e772753c6bb9169d3'}),
}


def checksum(path):
    h = sha256()
    with path.open('rb') as file:
        for chunk in iter(lambda: file.read(2 ** 20), b''):
            h.update(chunk)
    return h.hexdigest()


def prepare():
    root = ROOT / 'upstream'
    if not root.exists():
        root.mkdir(parents=True)
        for args in (['init'], ['remote', 'add', 'origin', 'https://github.com/iitimii/SmolWAM.git'],
                     ['fetch', '--depth=1', '--filter=blob:none', 'origin', CODE],
                     ['sparse-checkout', 'set', 'smolwam'], ['checkout', '--detach', CODE]):
            subprocess.run(['git', *args], cwd=root, check=True)
    if subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True).strip() != CODE:
        raise RuntimeError(f'Unexpected SmolWAM checkout at {root}')
    for folder, (repo, rev, files) in FILES.items():
        dest = ROOT / 'weights' / folder
        dest.mkdir(exist_ok=True, parents=True)
        for name, expected in files.items():
            path = dest / name
            if not path.exists():
                url = f'https://huggingface.co/{repo}/resolve/{rev}/{name}'
                part = dest / (name + '.part')
                subprocess.run(['curl', '-fLSs', '--retry', '3', '-C', '-', '-o', str(part), url], check=True)
                part.rename(path)
            if expected and checksum(path) != expected:
                raise RuntimeError(f'SHA-256 mismatch: {path}')
            print('OK', folder, name)


if __name__ == '__main__':
    prepare()
