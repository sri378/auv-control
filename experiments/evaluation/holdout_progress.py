"""Reconcile atomic evaluation rows against the scheduled IDs for recovery."""
import csv
from collections import Counter
from pathlib import Path
from tempfile import NamedTemporaryFile


ROOT = Path(__file__).resolve().parents[2]
if not (ROOT / 'manifests/evaluation').is_dir():
    ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'results/evaluation'


def read_rows(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def inspect(job):
    path = ROOT / job['ExpectedCSV']
    if not path.is_file():
        return 'PENDING', ''
    try:
        rows = read_rows(path)
        if len(rows) != 1 or any(rows[0].get(key) != job[key] for key in ('ID', 'Seed', 'Profile', 'Arm', 'Shard')):
            return 'INVALID', 'Atomic row metadata differs from the scheduled job'
        row = rows[0]
        if row['Completed'] in ('1', 'true', 'True'):
            return 'COMPLETE', ''
        if row['Completed'] in ('0', 'false', 'False'):
            return 'FAILED', row.get('FailureKind', '')
        return 'INVALID', 'Unrecognised completion indicator'
    except (OSError, ValueError, KeyError, csv.Error) as exc:
        return 'INVALID', str(exc)


def main():
    jobs = read_rows(ROOT / 'manifests/evaluation/jobs.csv')
    assert len(jobs) == len({job['ID'] for job in jobs}) == 1200
    records = []
    for job in jobs:
        status, detail = inspect(job)
        records.append((job['ID'], job['Shard'], status, detail))
    OUT.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode='w', dir=OUT, prefix='status.', suffix='.partial', newline='', delete=False) as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(('ID', 'Shard', 'Status', 'Detail'))
        writer.writerows(records)
        temporary = Path(stream.name)
    temporary.replace(OUT / 'execution_status.csv')
    for shard in ('all', '1', '2', '3', '4'):
        counts = Counter(row[2] for row in records if shard in ('all', row[1]))
        print(shard, ', '.join(f'{state.lower()} {counts[state]}' for state in ('COMPLETE', 'FAILED', 'PENDING', 'INVALID')))


if __name__ == '__main__':
    main()
