"""Offline ABI verification against the exact installed ELF; no probe access."""
import hashlib, json, re, struct, subprocess
from pathlib import Path

root = Path(__file__).resolve().parents[2]
out = root / 'out/logs'
elf = root / 'build/Release/Patrol_Vehicle_Chassis_App.elf'
tools = Path('E:/Tools/arm-gcc-14.2/bin')
expected = json.loads((root/'out/candidates/bench-drive/candidate.manifest.json').read_text())
preflight = json.loads((out/'can2-passive-latest.json').read_text())
flash = (Path(preflight['private_directory'])/'flash.bin').read_bytes()
app = (out/'can2-symbol-image-20261102.bin').read_bytes()
assert hashlib.sha256(app).hexdigest().upper() == expected['sha256'].upper()
assert flash[0x8000:0x8000+len(app)] == app, 'Device App differs from ELF image'
nm = subprocess.check_output([str(tools/'arm-none-eabi-nm.exe'), '-S', str(elf)], text=True)
symbols = {}
for line in nm.splitlines():
    p = line.split()
    if len(p) == 4 and p[2] in 'bBdD':
        symbols.setdefault(p[3], []).append((int(p[0],16),int(p[1],16)))
entries = json.loads((root/'build/Release/compile_commands.json').read_text())

def command_for(filename):
    entry = next(e for e in entries if e['file'].endswith('/'+filename))
    args = entry['command'].split()
    flags = []
    i = 1
    while i < len(args):
        arg = args[i]
        if arg == '-o':
            i += 2
            continue
        if arg == '-c' or arg.replace('\\','/') == entry['file']:
            i += 1
            continue
        if not arg.startswith('-DPATROL_APP_FW_VERSION='):
            flags.append(arg.replace('\\','/') if arg.startswith('-I') else arg)
        i += 1
    return entry, flags

# Confirm that the currently available application sources produce the original
# parser/control objects before using their declarations to interpret live RAM.
checks = {}
for filename in ['patrol_can_remote.c','patrol_phy_remote.c','patrol_runtime.c','remote_service.c','patrol_rtos.c']:
    entry, flags = command_for(filename)
    target = out / ('can2-abi-check-'+filename+'.obj')
    args = [str(tools/'arm-none-eabi-gcc.exe'), *flags, '-DPATROL_APP_FW_VERSION="patrol-chassis-0.2.105"', '-c',entry['file'],'-o',str(target)]
    subprocess.run(args, check=True, capture_output=True, text=True)
    original = Path(entry['output'])
    # Metadata-free section contents are compared because generated object file
    # names may change the object string table even with identical machine code.
    for suffix, obj in [('original',original),('current',target)]:
        subprocess.run([str(tools/'arm-none-eabi-objcopy.exe'),'-O','binary',str(obj),str(out/('can2-abi-check-'+filename+'.'+suffix+'.bin'))],check=True,capture_output=True)
    old = (out/('can2-abi-check-'+filename+'.original.bin')).read_bytes()
    new = (out/('can2-abi-check-'+filename+'.current.bin')).read_bytes()
    checks[filename] = {'object_sections_match':old == new, 'sha256':hashlib.sha256(new).hexdigest()}
    assert old == new, 'Current source/object mismatch: '+filename

types = {'g_control':'ChassisControl','g_motion':'PatrolMotion','hcan2':'CAN_HandleTypeDef','g_patrol_config':'PatrolRemoteConfigV5_t'}
items = []
for field in ['requested_rpm','target_rpm','target_steering_mdeg','session_active','enable_request','fault_latched','fault_pending','stop_reason',
              'feedback.calibrated','feedback.steering_online','feedback.drive_online','feedback.can_bus_off','feedback.drive_fault','feedback.ota_busy',
              'feedback.power_ready','feedback.encoder_range_valid','feedback.encoder_profile_ready','feedback.left_actual_rpm','feedback.right_actual_rpm',
              'feedback.steering_actual_mdeg','feedback.encoder_actual_mdeg','feedback.feedback_ms']:
    items.append((field.replace('feedback.','fb_'),'g_control',field,'rpm' in field or 'mdeg' in field))
for field in ['diagnostics.encoder_ms','diagnostics.encoder_seen','diagnostics.encoder_config_valid','diagnostics.steering_position_ms',
              'diagnostics.steering_heartbeat_ms','diagnostics.drive_heartbeat_ms','diagnostics.left_rpm_ms','diagnostics.right_rpm_ms',
              'diagnostics.drive_objects[0]','diagnostics.drive_objects[1]', 'diagnostics.can_rx_count',
              'bench.phase','bench.step','bench.fault','drive.phase','drive.step','drive.fault','feedback_gate_mask','coordinate.valid','center_cal.phase']:
    items.append((field.replace('.','_'),'g_motion',field,False))
items.append(('can2_hal_error','hcan2','ErrorCode',False))
for field in ['steering_center_count','absolute_center_count','steering_counts_per_degree_milli','absolute_counts_per_degree_milli','steering_direction','absolute_direction']:
    items.append(('cfg_'+field,'g_patrol_config',field,field in ('steering_center_count','steering_direction','absolute_direction')))
items.append(('runtime_center','g_motion','coordinate.runtime_center',True))
items.append(('encoder_raw','g_motion','diagnostics.encoder_count',False))
items.append(('driver_raw','g_motion','diagnostics.steering_position_count',True))
rows = []
for name,base,field,signed in items:
    t = types[base]
    rows.append(f'{{offsetof({t},{field}),sizeof((({t}*)0)->{field})}}')
for t in types.values():
    rows.append(f'{{0,sizeof({t})}}')
source = out/'can2-passive-abi-20261102.c'
source.write_text('#include <stddef.h>\n#include <stdint.h>\n#include "motion_internal.h"\n#include "chassis_control.h"\n#include "patrol_config.h"\n#include "can.h"\nconst uint32_t schema[][2] __attribute__((used,section(".schema")))={'+','.join(rows)+'};\n')
entry,flags = command_for('patrol_runtime.c')
obj = out/'can2-passive-abi-20261102.o'
subprocess.run([str(tools/'arm-none-eabi-gcc.exe'),*flags,'-I'+str(root/'app/Core/User/motion/private'),'-c',str(source),'-o',str(obj)],check=True,capture_output=True,text=True)
binary = out/'can2-passive-abi-20261102.bin'
subprocess.run([str(tools/'arm-none-eabi-objcopy.exe'),'-O','binary','--only-section=.schema',str(obj),str(binary)],check=True,capture_output=True)
values = list(struct.iter_unpack('<II',binary.read_bytes()))
for (base,t),(_,size) in zip(types.items(),values[len(items):]):
    assert len(symbols[base]) == 1 and size == symbols[base][0][1], (base,size,symbols[base])
fields = {}
for (name,base,field,signed),(offset,size) in zip(items,values):
    fields[name] = {'address':symbols[base][0][0]+offset,'bytes':size,'signed':signed,'expression':base+'.'+field}
for name,symbol,index in [('tick_ms','uwTick',0),('power_command','g_commanded_on',0),('can1_raw','g_can_raw_rx_count',0),
                          ('can2_raw','g_can_raw_rx_count',0),('rx_overflow','g_can_rx_overflow_count',0),
                          ('can_started','g_can_started',0),('t12_switch_seen','switch_seen',0),('t12_last_switch_ms','last_switch_ms',0),
                          ('t12_last_enable','last_enable',0),('keyboard_reply_code','reply_code',0),('keyboard_reply_seq','reply_seq',0),
                          ('keyboard_last_seq','last_seq',0),('keyboard_have_sequence','have_sequence',0),('keyboard_reply_pending','reply_pending',0)]:
    address,size = symbols[symbol][index]
    if name in ('can1_raw','can2_raw'):
        address += 4 if name == 'can2_raw' else 0
        size = 4
    fields[name] = {'address':address,'bytes':size,'signed':False,'expression':symbol}
# Duplicate static symbols are identified by their object owner in the exact map.
mapping = (root/'build/Release/Patrol_Vehicle_Chassis_App.map').read_text()
for label,filename in [('t12','patrol_phy_remote.c.obj'),('keyboard','patrol_can_remote.c.obj')]:
    for symbol in ['armed','control_seq']:
        pattern = r'\.bss\.'+symbol+r'\s+(0x[0-9a-f]+)\s+(0x[0-9a-f]+)\s+[^\n]*'+re.escape(filename)
        match = re.search(pattern,mapping)
        assert match,(label,symbol)
        fields[label+'_'+symbol] = {'address':int(match[1],16),'bytes':int(match[2],16),'signed':False,'expression':filename+':'+symbol}
fields['session_id'] = {'address':symbols['g_control'][0][0], 'bytes':40,'string':True}
schema = {'version':expected['version'],'app_sha256':expected['sha256'].lower(),'app_bytes':len(app),
          'elf':str(elf),'elf_sha256':hashlib.sha256(elf.read_bytes()).hexdigest(),'source_checks':checks,'fields':fields}
(out/'can2-passive-schema-20261102.json').write_text(json.dumps(schema,indent=2))
ram = (Path(preflight['private_directory'])/'ram.bin').read_bytes()
decoded = {}
for name,f in fields.items():
    data = ram[f['address']-0x20000000:f['address']-0x20000000+f['bytes']]
    decoded[name] = data.split(b'\0')[0].decode(errors='replace') if f.get('string') else int.from_bytes(data,'little',signed=f.get('signed',False))
(Path(preflight['private_directory'])/'preflight-decoded.json').write_text(json.dumps(decoded,indent=2))
print(json.dumps({'exact_device_app_match':True,'fields':len(fields),'source_checks':checks,'initial_state':decoded},indent=2))
