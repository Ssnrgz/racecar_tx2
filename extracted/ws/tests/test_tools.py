"""Source package integrity checks only; no vehicle connections or ROS launch."""
import hashlib
import importlib.util
import json
from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('prepare_standalone', ROOT/'tools/prepare_standalone.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

@pytest.fixture
def payload(tmp_path):
    root = tmp_path/'payload'
    root.mkdir()
    (root/'source.txt').write_text('prepared source')
    item = dict(path='source.txt', sha256=hashlib.sha256((root/'source.txt').read_bytes()).hexdigest())
    (root/'MANIFEST.json').write_text(json.dumps(dict(files=[item])))
    return root

def test_payload_rejects_changed_file(payload):
    (payload/'source.txt').write_text('unexpected')
    with pytest.raises(ValueError, match='hash mismatch'):
        module.verify_payload(payload)

def test_payload_rejects_extra_file(payload):
    (payload/'extra').write_text('not in manifest')
    with pytest.raises(ValueError, match='inventory'):
        module.verify_payload(payload)

def test_source_copy_refuses_external_symlink(tmp_path):
    source, target = tmp_path/'source', tmp_path/'target'
    source.mkdir()
    secret = tmp_path/'outside'
    secret.write_text('must not copy')
    (source/'link').symlink_to(secret)
    with pytest.raises(ValueError, match='symlink'):
        module.safe_copytree(source, target, source)
    assert not target.exists()
