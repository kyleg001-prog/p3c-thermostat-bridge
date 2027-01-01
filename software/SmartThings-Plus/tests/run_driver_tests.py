"""Run Lua contract tests and check package identity; pip install lupa pyyaml."""
from pathlib import Path
import sys
root = Path(__file__).resolve().parents[1]
import yaml
from lupa.lua53 import LuaRuntime
import json
import subprocess
edge = root
pkg = edge / 'driver'
cfg = yaml.safe_load((pkg / 'config.yml').read_text())
plus = yaml.safe_load((pkg / 'profiles/thermostat-plus.yml').read_text())
fps = yaml.safe_load((pkg / 'fingerprints.yml').read_text())
assert list(fps) == ['zigbeeManufacturer']
assert cfg['packageKey'] == 'p3c-thermostat-plus-v1' and cfg['defaultProfile'] == plus['name']
assert {(f['manufacturer'], f['model'], f['deviceProfileName']) for f in fps['zigbeeManufacturer']} == {
    ('P3cBridge', 'Thermostat-P3c', plus['name'])}
assert [c['id'] for c in plus['components']] == ['main','outdoor']
assert {'id':'fanMode','version':1} in plus['components'][0]['capabilities']
with_supply = yaml.safe_load((pkg/'profiles/thermostat-plus.yml').read_text().rstrip()
                             + '\n' + (edge/'supply-component.yml').read_text())
assert [c['id'] for c in with_supply['components']] == ['main','outdoor','supply']
for component in with_supply['components']:
    assert sum(a['id']=='temperatureMeasurement' for a in component['capabilities']) == 1
    # The hub's profile validator rejects this category even though the
    # offline zip builder accepts it. Secondary readings need no category.
    assert all(c['name'] != 'TemperatureSensor' for c in component.get('categories', []))
history = json.loads((edge/'history-capability.json').read_text())
assert {'id':'localtest00000.bridgeHistory','version':1} in plus['components'][0]['capabilities']
assert not history['commands'] and set(history['attributes'])=={'lastFault','faultCause','recovery'}
views = json.loads((edge/'history-presentation.json').read_text())['detailView']
assert [v['state']['label'] for v in views]==['{{'+k+'.value}}' for k in history['attributes']]
cap = json.loads((edge/'capability.json').read_text())
ui = json.loads((edge/'presentation.json').read_text())
assert not cap['commands'] and len(ui['detailView']) == len(cap['attributes'])
for name in cap['attributes']:
    label, = [row['label'] for row in ui['detailView'] if row['state']['label']=='{{'+name+'.value}}']
    assert len(label) <= 11
    if name in ('blowerRpm', 'airflow'):
        assert label.endswith('RPM' if name == 'blowerRpm' else 'CFM')
lua = LuaRuntime(unpack_returned_tuples=True)
lua.globals().package.path = (pkg/'src/?.lua').as_posix()+';'+lua.globals().package.path
lua.globals().fixture = (subprocess.check_output([sys.argv[1]], text=True).strip()
                         if len(sys.argv)>1 else 'B112345678FFE0068002B101D521')
lua.execute((root / 'tests/edge_driver_test.lua').read_text())
