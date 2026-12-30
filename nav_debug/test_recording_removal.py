"""Exercise replay deletion only against a private temporary recording library."""
import http.client
import json
import threading
from unittest.mock import patch

import pytest

import nav_debug_server as server

RID = '20261230-010203-aaaa'


@pytest.fixture
def library(tmp_path, monkeypatch):
    for name in ('PENDING', 'SAVED'):
        folder = tmp_path / name
        folder.mkdir()
        monkeypatch.setattr(server, 'RECORD_' + name, folder)
    monkeypatch.setattr(server, 'RECORD_STATUS', tmp_path / 'status.json')

    def create(rid=RID, saved=False):
        folder = server.RECORD_SAVED if saved else server.RECORD_PENDING
        package, meta = folder / (rid + '.json'), folder / (rid + '.meta.json')
        package.write_text('{"kind":"test"}')
        meta.write_text(json.dumps(dict(id=rid, saved=saved, title='demo')))
        return package, meta

    return create


def test_save_delete_only_removes_the_selected_pair(library):
    library()
    others = [*library('20261230-010203-bbbb'), *library('20261230-010203-cccc', True)]
    with pytest.raises(ValueError):
        server.recording_delete(RID)
    server.recording_save(RID)
    package, meta, saved = server._find_recording(RID)
    assert saved
    with pytest.raises(ValueError):
        server.recording_discard(RID)
    assert package.exists() and meta.exists()
    assert server.recording_delete(RID) == dict(ok=True, id=RID)
    assert not (package.exists() or meta.exists())
    with pytest.raises(ValueError):
        server.recording_delete(RID)
    assert all(p.exists() for p in others)
    assert len(server.recording_list()) == 2
    server.recording_discard('20261230-010203-bbbb')
    assert [r['id'] for r in server.recording_list()] == ['20261230-010203-cccc']


def test_rejects_active_incomplete_mismatched_or_linked_recordings(library, tmp_path):
    package, meta = library(saved=True)
    for rid in (None, {}, 123, '../saved/' + RID, RID + '\n', RID + '.json', ''):
        with pytest.raises(ValueError):
            server.recording_delete(rid)
    for state in ('starting', 'recording', 'stopping'):
        server.RECORD_STATUS.write_text(json.dumps(dict(id=RID, state=state)))
        with pytest.raises(ValueError):
            server.recording_delete(RID)
    for invalid in ('{', 'null', '[]'):
        server.RECORD_STATUS.write_text(invalid)
        with pytest.raises(ValueError, match='录制状态异常'):
            server.recording_delete(RID)
        assert package.exists() and meta.exists()
    server.RECORD_STATUS.unlink()
    meta.write_text('{"id":"other"}')
    with pytest.raises(ValueError):
        server.recording_delete(RID)
    meta.unlink()
    with pytest.raises(ValueError):
        server.recording_delete(RID)
    assert package.exists()
    for path in (package, meta, server.RECORD_SAVED):
        library(saved=True)
        external = path.rename(tmp_path / 'other')
        path.symlink_to(external)
        with pytest.raises(ValueError):
            server.recording_delete(RID)
        assert path.is_symlink() and external.exists()
        assert not server.recording_list()
        path.unlink()
        external.rename(path)


def test_http_requires_explicit_local_origin_and_id(library):
    package, meta = library(saved=True)
    httpd = server.ThreadingHTTPServer(('127.0.0.1', 0), server.Handler)
    with httpd, patch.object(server, 'PORT', httpd.server_port):
        thread = threading.Thread(target=httpd.serve_forever, kwargs={'poll_interval': .02})
        thread.start()
        try:
            def request(origin, payload):
                conn = http.client.HTTPConnection('127.0.0.1', server.PORT, timeout=3)
                try:
                    conn.request('POST', '/api/recordings/delete', json.dumps(payload),
                                 {'Content-Type': 'application/json', 'Origin': origin})
                    response = conn.getresponse()
                    return response.status, json.loads(response.read())
                finally:
                    conn.close()

            local = f'http://127.0.0.1:{server.PORT}'
            body = {'id': RID}
            for host, data in [('', body), ('https://example.org', body), (local, {}),
                               (local, dict(body, path=str(package))), (local, {'id': '../bad'})]:
                assert request(host, data)[0] == 400
                assert package.exists() and meta.exists()
            assert request(local, body) == (200, dict(body, ok=True))
            assert not (package.exists() or meta.exists())
            assert request(local, body)[0] == 400
        finally:
            httpd.shutdown()
            thread.join()
