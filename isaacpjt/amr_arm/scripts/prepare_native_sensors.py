"""Collect official Isaac 5.1 sensor dependencies, without starting Isaac Sim.

NVIDIA/third-party terms apply and remain unchanged by this delivery.
This script is asset preparation, not a runtime test.
"""
from pathlib import Path
import sys,json,urllib.request,urllib.parse,hashlib,collections,re
from pxr import UsdUtils,Sdf
OUT=Path(__file__).resolve().parents[1]
BASE='https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/'
CACHE=OUT/'external/isaac51'
ENTRIES=['Isaac/Sensors/SICK/microScan3/SICK_microScan3.usd','Isaac/Sensors/Intel/RealSense/rsd455.usd']
todo=collections.deque(BASE+x for x in ENTRIES);seen=set();files=[];external=[];total=0
while todo:
    url=todo.popleft()
    if url in seen:continue
    seen.add(url)
    if not url.startswith(BASE):external.append({'url':url,'status':'external_or_builtin_reference'});continue
    rel=urllib.parse.unquote(url[len(BASE):]);target=CACHE/rel;target.parent.mkdir(parents=True,exist_ok=True)
    req=urllib.request.Request(url,headers={'User-Agent':'Cobot3-asset-authoring'})
    with urllib.request.urlopen(req,timeout=60) as response:
        data=response.read(80_000_001);headers=dict(response.headers)
    assert len(data)<=80_000_000,'Unexpected large dependency'
    total+=len(data);assert total<250_000_000 and len(files)<200,'Dependency collection exceeds scoped budget'
    target.write_bytes(data)
    row={'url':url,'path':str(target.relative_to(OUT)),'bytes':len(data),'sha256':hashlib.sha256(data).hexdigest(),'headers':{k:v for k,v in headers.items() if k.lower() in ['etag','last-modified','content-type']}}
    files.append(row);print('COLLECTED',rel,len(data),flush=True)
    if target.suffix.lower() in ['.usd','.usda','.usdc']:
        assert Sdf.Layer.FindOrOpen(str(target))
        sub,refs,payloads=UsdUtils.ExtractExternalReferences(str(target))
        for ref in sorted(set(sub+refs+payloads)):
            if not ref:continue
            if ref.startswith(('mdl:','omniverse:')) or ref in ['OmniPBR.mdl','OmniGlass.mdl']:
                external.append({'asset':ref,'from':rel,'status':'runtime_builtin_MDL_or_resolver_dependency'});continue
            next_url=urllib.parse.urljoin(url,ref)
            todo.append(next_url)
    elif target.suffix.lower()=='.mdl':
        code=re.sub(r'//[^\n]*','',data.decode('utf-8'))
        for texture in re.findall(r'texture_2d\("([^\"]+)"',code):
            todo.append(urllib.parse.urljoin(url,texture))
(OUT/'config').mkdir(exist_ok=True)
(OUT/'config/native_sensor_dependencies.json').write_text(json.dumps({'isaac_version':'5.1','entries':ENTRIES,'files':files,'external_dependencies':external,
    'runtime_execution':'not_tested; user deferred verification','license':'NVIDIA Isaac asset-library and third-party terms apply; cache not an open redistribution license'},ensure_ascii=False,indent=2)+'\n')
print('SENSOR_CACHE_COMPLETE',len(files),total,len(external),flush=True)
