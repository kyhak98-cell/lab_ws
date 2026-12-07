"""Independent event feeds; preserve the existing combined API for clients."""

AMR_KINDS = ('demo_control', 'loaded', 'transporting', 'inspecting', 'process_amr', 'amr_command')
AMR_SOURCES = ('amr_result', 'amr_web')
LIMIT = 10


def is_amr(event):
    return event.get('kind') in AMR_KINDS or event.get('source') in AMR_SOURCES


def integration_feeds(db, *, demo):
    # Apply the original mode isolation before taking an independent limit per feed.
    mode = "source IN ('demo','demo_qr')" if demo else "source NOT IN ('demo','demo_qr','vision')"
    kinds = ','.join('?' for _ in AMR_KINDS)
    sources = ','.join('?' for _ in AMR_SOURCES)
    category = f'(kind IN ({kinds}) OR source IN ({sources}))'
    query = 'SELECT kind,source,message,received_at FROM integration_events WHERE ' + mode + ' AND '
    return {
        group: [dict(r) for r in db.execute(query + predicate + ' ORDER BY id DESC LIMIT ?', (*AMR_KINDS, *AMR_SOURCES, LIMIT))]
        for group, predicate in [('amr', category), ('specimen', 'NOT ' + category)]
    }


def merge_feeds(history, extra):
    result = {key: list(extra[key]) for key in ('amr', 'specimen')}
    for event in history:
        result['amr' if is_amr(event) else 'specimen'].append(event)
    for key in result:
        result[key] = sorted(result[key], key=lambda e: e['received_at'], reverse=True)[:LIMIT]
    return result


def api_fields(feeds):
    combined = sorted(feeds['amr'] + feeds['specimen'], key=lambda e: e['received_at'], reverse=True)[:LIMIT]
    return dict(recent_events=combined, amr_events=feeds['amr'], specimen_events=feeds['specimen'])
