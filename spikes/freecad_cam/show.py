import json, sys
r = json.load(open(sys.argv[1]))
for x in r['setups']:
    print(x['side'], 'tops', x.get('topFaces'), 'floors', x['floors'], 'holes', x['holes'], 'gcode lines', x.get('gcode_lines'), f"{x['seconds']}s")
    for o in x['ops']:
        print('   ', o['op'], o['name'], o['tool'], o['commands'], o.get('error', ''), o.get('StartDepth', ''), '->', o.get('FinalDepth', ''))
print('skipped', r['skipped'])
print('errors', [e[:300] for e in r['errors'][::2]])
print('total', r['seconds'], 's')
