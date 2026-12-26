"""Local episodic task memory, intentionally separate from expiring scene facts."""
import json
import sqlite3
from pathlib import Path


TERMINAL = {'SUCCEEDED', 'PARTIAL', 'FAILED', 'CANCELED', 'CLARIFY', 'INTERRUPTED'}


class Journal:
    def __init__(self, path):
        if path != ':memory:':
            path = str(Path(path).expanduser())
            Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(path)
        self.db.executescript('''
          CREATE TABLE IF NOT EXISTS tasks(id TEXT PRIMARY KEY, state TEXT, body TEXT);
          CREATE TABLE IF NOT EXISTS events(id INTEGER PRIMARY KEY, task_id TEXT, body TEXT);
          CREATE TABLE IF NOT EXISTS metadata(key TEXT PRIMARY KEY, value TEXT);
        ''')
        self.db.execute('PRAGMA journal_mode=WAL')

    def get(self, rid):
        row = self.db.execute('SELECT body FROM tasks WHERE id=?', (rid,)).fetchone()
        return json.loads(row[0]) if row else None

    def save(self, job, event):
        body = json.dumps(job, ensure_ascii=False, allow_nan=False)
        with self.db:
            self.db.execute('INSERT INTO tasks VALUES(?,?,?) ON CONFLICT(id) DO UPDATE SET state=excluded.state,body=excluded.body',
                            (job['id'], job['state'], body))
            self.db.execute('INSERT INTO events(task_id,body) VALUES(?,?)',
                            (job['id'], json.dumps(event, ensure_ascii=False, allow_nan=False)))

    def events(self, rid, limit=30):
        rows = self.db.execute('SELECT id,body FROM events WHERE task_id=? ORDER BY id DESC LIMIT ?', (rid, limit)).fetchall()
        result=[]
        for index,body in reversed(rows):
            event=json.loads(body)
            if 'event_id' in event:event['source_event_id']=event['event_id']
            event['event_id']=index
            result.append(event)
        return result

    def recover(self):
        locked = self.db.execute("SELECT value FROM metadata WHERE key='stop_ack_required'").fetchone() is not None
        rows = self.db.execute('SELECT body FROM tasks').fetchall()
        for (body,) in rows:
            job = json.loads(body)
            if job['state'] in TERMINAL:
                continue
            if job.get('child') or job['state'] in ('EXECUTING', 'CANCELING', 'BLOCKED'):
                locked = True
            job.update(state='INTERRUPTED', reason='agent restarted; no automatic replay')
            self.save(job, {'state': 'INTERRUPTED', 'reason': job['reason']})
        if locked:
            with self.db:
                self.db.execute("INSERT OR REPLACE INTO metadata VALUES('stop_ack_required','true')")
        return locked

    def acknowledge_stop(self):
        with self.db:
            self.db.execute("DELETE FROM metadata WHERE key='stop_ack_required'")
