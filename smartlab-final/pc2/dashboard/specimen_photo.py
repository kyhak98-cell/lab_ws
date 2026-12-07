"""Atomic latest Vision snapshot, using confirmed counts rather than pixel analysis."""
import base64
import io
from PIL import Image
from integration_store import database, log_event, now, text

PHOTO_TOPIC = '/smart_lab/specimen/recognition'
MAX_BYTES = 8 * 1024 * 1024
MAX_PIXELS = 12_000_000
MAX_JSON = 4 * ((MAX_BYTES + 2) // 3) + 4096

def validate_photo(data):
    if not 0 < len(data) <= MAX_BYTES:
        raise ValueError('Image exceeds 8 MiB or is empty')
    with Image.open(io.BytesIO(data)) as im:
        if im.format not in ('JPEG', 'PNG') or im.width * im.height > MAX_PIXELS:
            raise ValueError('Only JPEG/PNG up to 12 megapixels supported')
        if getattr(im, 'n_frames', 1) != 1:
            raise ValueError('Still image required')
        im.verify()
    # Verify decoding, not just headers.
    with Image.open(io.BytesIO(data)) as im:
        im.load()


def initialize_recognition(db):
    db.execute("""CREATE TABLE IF NOT EXISTS latest_vision_recognition (
        id INTEGER PRIMARY KEY CHECK(id=1), version TEXT NOT NULL,
        received_at TEXT NOT NULL, mime TEXT NOT NULL, content BLOB NOT NULL,
        red_count INTEGER NOT NULL, blue_count INTEGER NOT NULL)""")


def save_recognition(payload, path):
    if not isinstance(payload, dict) or payload.get('phase') != 'stopped':
        raise ValueError('Confirmed conveyor snapshot required')
    token = text(payload, 'id', 128)
    states = payload.get('slots')
    if not isinstance(states, list) or len(states) != 12 or any(s not in ('RED','BLUE','EMPTY') for s in states):
        raise ValueError('Expected 12 confirmed slots')
    red, blue = states.count('RED'), states.count('BLUE')
    if type(payload.get('red_count')) is not int or type(payload.get('blue_count')) is not int or (red,blue) != (payload['red_count'],payload['blue_count']):
        raise ValueError('Counts disagree with Vision slots')
    encoded = payload.get('image_b64')
    if not isinstance(encoded,str) or len(encoded) > 4*((MAX_BYTES+2)//3):
        raise ValueError('Invalid image size')
    content = base64.b64decode(encoded, validate=True)
    validate_photo(content)
    mime = 'image/png' if content.startswith(b'\x89PNG\r\n\x1a\n') else 'image/jpeg'
    from uuid import uuid4
    with database(path) as db:
        db.execute('BEGIN IMMEDIATE')
        initialize_recognition(db)
        # Event ID also prevents delayed duplicates from replacing a newer photo.
        if not log_event(db,'specimen_photo','vision_snapshot',
             f'검체 랙 인식 · 빨간색 {red}개 / 파란색 {blue}개', 'vision-photo-'+token):
            return False
        db.execute("""INSERT INTO latest_vision_recognition VALUES(1,?,?,?,?,?,?)
            ON CONFLICT(id) DO UPDATE SET version=excluded.version,
            received_at=excluded.received_at,mime=excluded.mime,content=excluded.content,
            red_count=excluded.red_count,blue_count=excluded.blue_count""",
            (uuid4().hex,now(),mime,content,red,blue))
    return True


def read_recognition(path, matches=lambda _: False):
    with database(path) as db:
        db.execute('BEGIN')
        row = db.execute('SELECT version,received_at,mime,red_count,blue_count FROM latest_vision_recognition WHERE id=1').fetchone()
        if row is None:
            raise FileNotFoundError('No recognition photo')
        data = None if matches(row['version']) else db.execute('SELECT content FROM latest_vision_recognition WHERE id=1').fetchone()[0]
        return row['version'],row['received_at'],data,row['mime'],row['red_count'],row['blue_count']
