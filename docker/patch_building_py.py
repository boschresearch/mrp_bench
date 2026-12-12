"""Installation.md step: append the grid_creator_plugin to the SDF world generated
by rmf_building_map_tools (Building.generate_sdf_world), just before `return sdf`."""
import re, sys
p = sys.argv[1]
src = open(p).read()
if 'grid_creator_plugin' in src:
    sys.exit(0)
i = src.index('def generate_sdf_world')
m = re.compile(r'^( +)return sdf\b', re.M).search(src, i)
ind = m.group(1)
block = (f"{ind}# add custom gazebo plugin for grid creation (mrp_bench)\n"
         f"{ind}grid_creator_ele = SubElement(\n"
         f"{ind}    world, 'plugin',\n"
         f"{ind}    {{'name': 'grid_creator_plugin',\n"
         f"{ind}     'filename': 'libgrid_creator_plugin.so'}})\n")
src = src[:m.start()] + block + src[m.start():]
open(p, 'w').write(src)
print('patched', p)
