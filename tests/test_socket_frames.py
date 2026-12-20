import socket

import pytest


@pytest.mark.parametrize("frame,expected", [
    (b"\x00\x00", None),
    (b"\x00\x00\x00\x04ab", None),
    (b"\x00\x00\x00\x04abcd", b"abcd"),
])
def test_frame_at_disconnect(monkeypatch, frame, expected):
    monkeypatch.setattr(socket, "gethostbyname", lambda name: "127.0.0.1")
    import socket_lib

    sender, receiver = socket.socketpair()
    with sender, receiver:
        monkeypatch.setattr(socket_lib, "sock", receiver)
        sender.sendall(frame)
        sender.shutdown(socket.SHUT_WR)
        assert socket_lib.get_answer() == expected
