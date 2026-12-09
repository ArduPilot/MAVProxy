'''Tests for MAVProxy restserver JSON serialization and response types.'''

import json
from types import SimpleNamespace

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

flask = pytest.importorskip("flask")

from MAVProxy.modules import mavproxy_restserver as restserver  # noqa: E402


def _make_client(msgs=None):
    server = restserver.RestServer()
    server.app = flask.Flask('RestServerTest')
    server.add_endpoint()
    if msgs is not None:
        server.status = SimpleNamespace(msgs=msgs)
    return server.app.test_client()


def test_mavlink_to_json_escapes_special_characters():
    msg = mavlink2.MAVLink_statustext_message(
        severity=6,
        text=b'bad "quote" \\ slash\n<b>tag</b>',
    )
    parsed = json.loads('{' + restserver.mavlink_to_json(msg) + '}')
    assert set(parsed.keys()) == {'STATUSTEXT'}
    assert parsed['STATUSTEXT']['text'] == str(msg.text)


def test_mavlink_to_json_empty_fieldnames():
    msg = SimpleNamespace(_type='EMPTY', _fieldnames=[])
    parsed = json.loads('{' + restserver.mavlink_to_json(msg) + '}')
    assert parsed == {'EMPTY': {}}


def test_mpstatus_to_json_empty_msgs():
    status = SimpleNamespace(msgs={})
    assert json.loads(restserver.mpstatus_to_json(status)) == {}


def test_no_status_returns_json_content_type():
    client = _make_client(msgs=None)
    resp = client.get('/rest/mavlink/')
    assert resp.status_code == 200
    assert resp.mimetype == 'application/json'
    assert resp.get_json() == {'result': 'No message'}


def test_empty_msgs_cache_returns_empty_json_object():
    client = _make_client(msgs={})
    resp = client.get('/rest/mavlink/')
    assert resp.status_code == 200
    assert resp.mimetype == 'application/json'
    assert resp.get_json() == {}


def test_statustext_with_quotes_backslashes_and_markup_returns_valid_json():
    payload = 'err: "quoted", "injected": "x" \\ <b>marker</b>'
    msg = SimpleNamespace(
        _type='STATUSTEXT',
        _fieldnames=['severity', 'text'],
        severity=6,
        text=payload,
    )
    client = _make_client(msgs={'STATUSTEXT': msg})

    full = client.get('/rest/mavlink/')
    assert full.status_code == 200
    assert full.mimetype == 'application/json'
    full_json = full.get_json()
    assert full_json['STATUSTEXT']['text'] == payload
    assert 'injected' not in full_json['STATUSTEXT']

    field = client.get('/rest/mavlink/STATUSTEXT/text')
    assert field.status_code == 200
    assert field.mimetype == 'application/json'
    assert field.get_json() == payload


def test_missing_key_escapes_path_and_uses_json_content_type():
    hb = mavlink2.MAVLink_heartbeat_message(
        type=2, autopilot=3, base_mode=0, custom_mode=0, system_status=4, mavlink_version=3
    )
    client = _make_client(msgs={'HEARTBEAT': hb})

    resp_html = client.get('/rest/mavlink/%3Cb%3Emarker%3C%2Fb%3E')
    assert resp_html.status_code == 200
    assert resp_html.mimetype == 'application/json'
    body_html = resp_html.get_json()
    assert body_html['key'] == '<b>marker<'
    assert 'HEARTBEAT' in body_html['last_dict']

    resp_quote = client.get('/rest/mavlink/bad%22key%5C')
    assert resp_quote.status_code == 200
    assert resp_quote.mimetype == 'application/json'
    body_quote = resp_quote.get_json()
    assert body_quote['key'] == 'bad"key\\'


def test_traversing_past_string_leaf_returns_missing_key_json():
    msg = SimpleNamespace(
        _type='STATUSTEXT',
        _fieldnames=['text'],
        text='hello world',
    )
    client = _make_client(msgs={'STATUSTEXT': msg})

    resp = client.get('/rest/mavlink/STATUSTEXT/text/hello')
    assert resp.status_code == 200
    assert resp.mimetype == 'application/json'
    assert resp.get_json() == {'key': 'hello', 'last_dict': 'hello world'}


def test_serialization_error_returns_500_json():
    broken = SimpleNamespace(_type='BROKEN', _fieldnames=['missing'])
    client = _make_client(msgs={'BROKEN': broken})

    resp = client.get('/rest/mavlink/')
    assert resp.status_code == 500
    assert resp.mimetype == 'application/json'
    assert resp.get_json() == {'error': 'Internal server error'}
