from pathlib import Path

for name in ('ordinary-edge-after2.log', 'short-link-edge-after2.log', 'build-after2.log'):
    path = Path(__file__).with_name(name)
    print(name)
    for line in path.read_text().splitlines():
        if any(word in line for word in ('RESULT', 'SUCCESS', 'Flash', 'RAM')):
            print(line)
