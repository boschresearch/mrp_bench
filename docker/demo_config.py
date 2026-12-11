"""Set the demo knobs (env vars) in the installed bench_pkg config.yaml."""
import os, sys, yaml
p = sys.argv[1]
c = yaml.safe_load(open(p))
c['common']['mapName'] = os.environ.get('MAP', 'warehouse')
c['common']['random']['numAgents'] = int(os.environ.get('NUM_AGENTS', '3'))
c['common']['random']['randomSeed'] = int(os.environ.get('SEED', '333'))
c['common']['recordingTimeout'] = float(os.environ.get('RECORDING_TIMEOUT', '600'))
c['common']['useRandomTasks'] = True
c['common']['headless'] = True
c['pathPlanning']['algorithmToCall'] = os.environ.get('ALGO', 'ECBS')
yaml.safe_dump(c, open(p, 'w'), sort_keys=False)
print('[demo] config:', c['common']['mapName'], c['common']['random'], c['pathPlanning']['algorithmToCall'],
      'recordingTimeout', c['common']['recordingTimeout'])
