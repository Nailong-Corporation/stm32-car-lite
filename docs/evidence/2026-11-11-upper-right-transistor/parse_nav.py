from pathlib import Path

text = Path(__file__).with_name('state-retest.txt').read_text()
nav = text.split('$58 = ', 1)[1]
items = nav.split('{ms = ')[1:]
print('frames', len(items))
origin = 1583.10461
prev = None
for item in items:
    fields = {'ms': item.split(',', 1)[0].strip()}
    for part in item.split(', '):
        if ' = ' in part:
            key, value = part.split(' = ', 1)
            fields.setdefault(key.strip(), value.strip())
    d = float(fields['distance_cm'])
    key = (fields['route_index'], fields['junctions_seen'], fields['line_mask'],
           fields['observation'], fields['evidence'], fields['sides'],
           fields['route_after'])
    if key != prev:
        print(fields['ms'], f"prog={d - origin:7.2f}", 'idx=' + fields['route_index'],
              'cnt=' + fields['junctions_seen'], 'line=' + fields['line_mask'],
              'obs=' + fields['observation'], fields['route_before'] + '->' + fields['route_after'],
              'ev=' + fields['evidence'], 'sides=' + fields['sides'],
              'rej=' + fields['rejection'], 'cand=' + fields['candidate_samples'])
        prev = key
