"""Combine per-session trial CSVs for offline analysis; no training here."""
import argparse
import csv
from pathlib import Path

def main():
    p=argparse.ArgumentParser()
    p.add_argument('sessions',type=Path)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    files=sorted(args.sessions.glob('*/trial.csv'))
    if not files: p.error('No session trial.csv files found')
    with open(args.output,'x',newline='',encoding='utf-8') as out:
        writer=None
        for path in files:
            with open(path,newline='',encoding='utf-8') as source:
                reader=csv.DictReader(source)
                if writer is None:
                    writer=csv.DictWriter(out,fieldnames=reader.fieldnames+['session_path'])
                    writer.writeheader()
                for row in reader:
                    row['session_path']=str(path.parent.resolve())
                    writer.writerow(row)
    print(f'{len(files)} sessions -> {args.output}')
if __name__=='__main__':main()
