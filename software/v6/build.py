"""Build and check the P3c Test40 application without accessing any hardware."""
import argparse, hashlib, re, struct, subprocess
from pathlib import Path

root = Path(__file__).resolve().parent
cli = argparse.ArgumentParser(description=__doc__)
cli.add_argument('--cli', default='arduino-cli')
cli.add_argument('--config')
args = cli.parse_args()
cmd = [args.cli] + (['--config-file', args.config] if args.config else [])
cores = subprocess.check_output(cmd + ['core','list'],text=True)
if not re.search(r'(?m)^esp32:esp32\s+4\.0\.0\s',cores):
    raise SystemExit('Install esp32:esp32@4.0.0 before building.')
build = root / 'build'
out = build / 'image'
profile = 'esp32:esp32:esp32c6:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=zigbee_8MB,ZigbeeMode=zczr,DebugLevel=none'
flags = '-DWALL_BRIDGE -DP3C -DNORMAL_CONTROLS -DAUTO_RESUME -DDEVKIT_ROUTER -DDEVKIT_TRACE_RX -DEDGE_DIAGNOSTICS -DWALL_FAN_CONTROL -DP3C_VERIFY_RECOVERY -DP3C_FAULT_TELEMETRY'
# Remap paths in SDK assertions and other __FILE__ strings before compilation.
paths = [Path.home(), root]
setting = subprocess.check_output(cmd + ['config','get','directories.data'],text=True).strip()
if setting and Path(setting).is_absolute():
    paths.append(Path(setting).resolve())
prefixes = {str(p) for p in paths} | {p.as_posix() for p in paths}
maps = ' '.join('"-ffile-prefix-map='+s+'=." ' for s in sorted(prefixes,key=len))
subprocess.run(cmd + ['compile','--clean','--fqbn',profile,'--build-path',str(build/'objects'),
    '--build-property','compiler.c.extra_flags='+maps,
    '--build-property','compiler.cpp.extra_flags='+flags+' '+maps,
    '--output-dir',str(out),str(root/'firmware'/'ThermostatBus')],check=True)
app = (out/'ThermostatBus.ino.bin').read_bytes()
layout = (out/'ThermostatBus.ino.partitions.bin').read_bytes()
def require(ok, msg):
    if not ok:
        raise SystemExit(msg)
require(len(app)<=0x340000 and app[0]==0xe9 and app[23]==1 and struct.unpack_from('<H',app,12)[0]==13,'Unexpected image or target')
require(hashlib.sha256(app[:-32]).digest()==app[-32:],'Invalid ESP image digest')
expected = {'nvs': (0x9000,0x5000),'app0':(0x10000,0x340000),'zb_storage':(0x7eb000,0x4000),'zb_fct':(0x7ef000,0x1000)}
actual = {}
for i in range(0,len(layout),32):
    magic, _, _, start, length, label, _ = struct.unpack_from('<HBBII16sI',layout,i)
    if magic!=0x50aa:
        break
    actual[label.rstrip(b'\0').decode()] = (start,length)
require(all(actual.get(n)==v for n,v in expected.items()),'Unexpected partition layout')
require(all(tag in app for tag in (b'\011P3cBridge',b'\016Thermostat-P3c',b'trace_rev=40',b'diag40',b'fault_history=',b'router_role=',b'fan_control=1',b'auto_resume=1',b'commission_rev=6 auto_setup=',b'short_controls=',b'sam_saved_src=',b'sam_last_miss=',b'sam4',b'sam_miss',b'sam_live=',b'local_reset=',b'reset_hold_ms=',b'pair_reset',b'!SAM-SETUP',b'!SAM-CANCEL',b'echo_ok=',b'restart_used=')),'Missing Test40 features')
require(not re.search(rb'(?i)(?:[A-Z]:[\\/]+Users[\\/]|/Users/|/home/)[^\\/\x00]+[\\/]',app),'Local user path found. Check compiler path maps.')
require(not any(s.encode().lower() in app.lower() for s in prefixes if len(s)>3), 'Local build path in application')
dest = build / 'P3c-Test40-app-0x10000.bin'
dest.write_bytes(app)
print('Verified',dest.name,len(app),hashlib.sha256(app).hexdigest())


