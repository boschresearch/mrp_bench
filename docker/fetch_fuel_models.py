"""Download the Gazebo Fuel models referenced by the mrp_bench .building.yaml maps into
<install share>/mrp_bench_maps/maps/<map>/models/<model>.

rmf_building_map_tools' building_map_model_downloader (galactic) no longer finds most models:
its pit_crew cache only crawls the first page of the (renamed) Fuel server, so e.g. the
aws_robomaker_warehouse_* shelves end up 'missing' and the worlds load without them.
Usage: fetch_fuel_models.py <maps_src_dir> <maps_install_dir>
"""
import io, json, os, sys, urllib.parse, urllib.request, zipfile
import yaml

FUEL = 'https://fuel.gazebosim.org/1.0'
src, dst = sys.argv[1], sys.argv[2]
local_dirs = [os.path.join(os.environ.get('RMF_ASSETS', ''), 'models'), '/usr/share/gazebo-11/models']


def get(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers={'User-Agent': 'osrr-replication'}), timeout=120) as r:
        return r.read()


missing_total = 0
for m in sorted(os.listdir(src)):
    b = os.path.join(src, m, m + '.building.yaml')
    if not os.path.isfile(b):
        continue
    names = set()
    for lvl in yaml.safe_load(open(b))['levels'].values():
        for mod in lvl.get('models', []):
            names.add(mod['model_name'])
    out = os.path.join(dst, m, 'models')
    os.makedirs(out, exist_ok=True)
    for n in sorted(names):
        owner, _, name = n.rpartition('/')
        if os.path.isdir(os.path.join(out, name)) or any(os.path.isdir(os.path.join(d, name)) for d in local_dirs):
            continue
        if not owner:
            hits = json.loads(get(f'{FUEL}/models?q={urllib.parse.quote(name)}&per_page=100'))
            hits = [h for h in hits if h['name'].lower() == name.lower()]
            pref = [h for h in hits if h['owner'] in ('OpenRobotics', 'Open-RMF')]
            if not hits:
                print(f'[fuel] {m}: {name} NOT FOUND'); missing_total += 1; continue
            owner = (pref or hits)[0]['owner']
        url = f'{FUEL}/{urllib.parse.quote(owner)}/models/{urllib.parse.quote(name)}/tip/{urllib.parse.quote(name)}.zip'
        try:
            zipfile.ZipFile(io.BytesIO(get(url))).extractall(os.path.join(out, name))
            print(f'[fuel] {m}: {owner}/{name}')
        except Exception as e:
            print(f'[fuel] {m}: {owner}/{name} FAILED {e}'); missing_total += 1
print(f'[fuel] done, {missing_total} model(s) not available')
