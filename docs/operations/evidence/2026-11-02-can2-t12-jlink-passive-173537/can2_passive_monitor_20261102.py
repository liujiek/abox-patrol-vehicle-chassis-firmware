"""Bounded passive CAN2/T12 observation using verified exact-image RAM layout."""
import ctypes, datetime, hashlib, json, sys, time
from pathlib import Path

root=Path(__file__).resolve().parents[2]
schema=json.loads((root/'out/logs/can2-passive-schema-20261102.json').read_text())
pre=json.loads((root/'out/logs/can2-passive-latest.json').read_text())
out=Path(pre['private_directory'])
duration=float(sys.argv[1]) if len(sys.argv)>1 else 60.0
assert 0 < duration <= 180
j=ctypes.WinDLL('E:/SEGGER/JLink_V984/JLink_x64.dll')
j.JLINKARM_ExecCommand.argtypes=[ctypes.c_char_p,ctypes.c_char_p,ctypes.c_int];j.JLINKARM_ExecCommand.restype=ctypes.c_int
j.JLINKARM_Open.restype=ctypes.c_char_p
j.JLINKARM_Connect.restype=ctypes.c_int
j.JLINKARM_EMU_SelectByUSBSN.argtypes=[ctypes.c_uint32];j.JLINKARM_EMU_SelectByUSBSN.restype=ctypes.c_int
j.JLINKARM_TIF_Select.argtypes=[ctypes.c_int];j.JLINKARM_SetSpeed.argtypes=[ctypes.c_uint32]
j.JLINKARM_ReadMemEx.argtypes=[ctypes.c_uint32,ctypes.c_uint32,ctypes.c_void_p,ctypes.c_uint32];j.JLINKARM_ReadMemEx.restype=ctypes.c_int

def command(s):
    assert s in ('DisableAutoUpdateFW','SuppressGUI 1','InhibitConnectRetries = 1','ForceAttachTarget = 1','Device = Cortex-M3')
    b=ctypes.create_string_buffer(1024)
    if j.JLINKARM_ExecCommand(s.encode(),b,len(b))<0:raise RuntimeError(s+': '+b.value.decode(errors='replace'))

def read(a,n):
    b=(ctypes.c_uint8*n)()
    rc=j.JLINKARM_ReadMemEx(a,n,b,0)
    if rc!=n:raise RuntimeError(f'Read error {a:#x}: {rc}/{n}')
    return bytes(b)

regions=[]
for f in sorted(schema['fields'].values(),key=lambda x:x['address']):
    start,end=f['address'],f['address']+f['bytes']
    if regions and start<=regions[-1][1]+16:
        regions[-1][1]=max(regions[-1][1],end)
    else:regions.append([start,end])

summary={'mode':pre['mode'],'version':schema['version'],'app_sha256':schema['app_sha256'],
         'started_at':datetime.datetime.now().astimezone().isoformat(),'requested_seconds':duration}
samples=[];opened=False
try:
    for s in ('DisableAutoUpdateFW','SuppressGUI 1','InhibitConnectRetries = 1','ForceAttachTarget = 1'):command(s)
    if j.JLINKARM_EMU_SelectByUSBSN(69730334)<0:raise RuntimeError('Expected probe unavailable')
    err=j.JLINKARM_Open()
    if err:raise RuntimeError(err.decode(errors='replace'))
    opened=True;command('Device = Cortex-M3');j.JLINKARM_TIF_Select(1);j.JLINKARM_SetSpeed(1000)
    if j.JLINKARM_Connect()<0:raise RuntimeError('Passive attach failed')
    if int.from_bytes(read(0xE000EDF0,4),'little')&(1<<17):raise RuntimeError('CPU already halted; no run-state changes permitted')
    assert hashlib.sha256(read(0x08008000,schema['app_bytes'])).hexdigest()==schema['app_sha256'],'Image changed'
    start=time.monotonic();next_notice=0
    with (out/'samples.jsonl').open('x',encoding='utf-8') as log:
        while time.monotonic()-start<duration:
            sample={'at':datetime.datetime.now().astimezone().isoformat(),'elapsed_s':round(time.monotonic()-start,3)}
            sample['tick_before_ms']=int.from_bytes(read(schema['fields']['tick_ms']['address'],4),'little')
            blobs=[(a,read(a,b-a)) for a,b in regions]
            for name,f in schema['fields'].items():
                a,data=next((a,data) for a,data in blobs if a<=f['address'] and f['address']+f['bytes']<=a+len(data))
                data=data[f['address']-a:f['address']-a+f['bytes']]
                sample[name]=data.split(b'\0')[0].decode(errors='replace') if f.get('string') else int.from_bytes(data,'little',signed=f.get('signed',False))
            sample['can2_esr']=int.from_bytes(read(0x40006818,4),'little')
            sample['dhcsr']=int.from_bytes(read(0xE000EDF0,4),'little')
            sample['tick_after_ms']=int.from_bytes(read(schema['fields']['tick_ms']['address'],4),'little')
            sample['switch_age_ms']=(sample['tick_after_ms']-sample['t12_last_switch_ms'])&0xffffffff
            sample['scan_ms']=(sample['tick_after_ms']-sample['tick_before_ms'])&0xffffffff
            log.write(json.dumps(sample,ensure_ascii=False)+'\n');log.flush();samples.append(sample)
            if sample['elapsed_s']>=next_notice:
                print(json.dumps({k:sample[k] for k in ['elapsed_s','can2_raw','t12_last_switch_ms','switch_age_ms','t12_last_enable','t12_control_seq','t12_armed','fault_latched','stop_reason','target_rpm','target_steering_mdeg','can2_esr','rx_overflow','scan_ms']}),flush=True)
                next_notice+=10
            if sample['dhcsr']&(1<<17):raise RuntimeError('CPU halted externally; observation stopped')
            time.sleep(0.1)
    first,last=samples[0],samples[-1]
    summary.update({'samples':len(samples),'observed_seconds':last['elapsed_s']-first['elapsed_s'],
        'can2_received_delta':(last['can2_raw']-first['can2_raw'])&0xffffffff,
        'can1_received_delta':(last['can1_raw']-first['can1_raw'])&0xffffffff,
        't12_processing_delta':(last['t12_control_seq']-first['t12_control_seq'])&0xffffffff,
        't12_switch_timestamp_updates':sum(a['t12_last_switch_ms']!=b['t12_last_switch_ms'] for a,b in zip(samples,samples[1:])),
        'max_switch_age_ms':max(s['switch_age_ms'] for s in samples),'max_scan_ms':max(s['scan_ms'] for s in samples),
        'can2_esr_values':sorted(set(s['can2_esr'] for s in samples)),
        'can2_hal_error_values':sorted(set(s['can2_hal_error'] for s in samples)),
        'overflow_delta':last['rx_overflow']-first['rx_overflow'],
        'stop_reasons':sorted(set(s['stop_reason'] for s in samples)),
        'fault_latched_all':all(s['fault_latched'] for s in samples),
        'session_active_any':any(s['session_active'] for s in samples),
        'enable_request_any':any(s['enable_request'] for s in samples),
        'first':first,'last':last})
except Exception as exc:
    summary['error']=f'{type(exc).__name__}: {exc}'
finally:
    if opened:j.JLINKARM_Close()
    summary['finished_at']=datetime.datetime.now().astimezone().isoformat()
    (out/'monitor-summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in summary.items() if k not in ('first','last')},ensure_ascii=False,indent=2),flush=True)
if 'error' in summary:sys.exit(1)
