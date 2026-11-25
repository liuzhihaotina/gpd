import logging
import time
from typing import Dict, Optional, Tuple

from typing_extensions import override
import websockets.sync.client

from openpi_client import base_policy as _base_policy
from openpi_client import msgpack_numpy


class WebsocketClientPolicy(_base_policy.BasePolicy):
    """Implements the Policy interface by communicating with a server over websocket.

    See WebsocketPolicyServer for a corresponding server implementation.
    """

    def __init__(self, host: str = "0.0.0.0", port: Optional[int] = None, api_key: Optional[str] = None) -> None:
        self._uri = f"ws://{host}"
        if port is not None:
            self._uri += f":{port}"
        self._packer = msgpack_numpy.Packer()
        self._api_key = api_key
        self._ws, self._server_metadata = self._wait_for_server()

    def get_server_metadata(self) -> Dict:
        return self._server_metadata

    def _wait_for_server(self) -> Tuple[websockets.sync.client.ClientConnection, Dict]:
        logging.info(f"Waiting for server at {self._uri}...")
        while True:
            try:
                headers = {"Authorization": f"Api-Key {self._api_key}"} if self._api_key else None
                conn = websockets.sync.client.connect(
                    self._uri, compression=None, max_size=None, additional_headers=headers,
                    open_timeout=10,
                    # 服务端一次推理 17-30 s 会阻塞事件循环；客户端默认 20 s 心跳同样会
                    # 判定超时并断开（表现为 ConnectionClosedError: no close frame）
                    ping_interval=None, close_timeout=10,
                )
                metadata = msgpack_numpy.unpackb(conn.recv())
                return conn, metadata
            except (ConnectionRefusedError, TimeoutError, OSError):
                logging.info("Still waiting for server...")
                time.sleep(5)

    @staticmethod
    def _shrink(obs: Dict, max_w: int = 224) -> Dict:
        """Downscale images before sending.

        The policy resizes every view to 224x224 anyway, so full-resolution frames only
        bloat the payload. 2026-11-25: a full-res request (848x480 + 2x400x640 = 2.7 MB)
        stalled inside the ssh tunnel (large writes hang; small ones pass), which looked
        exactly like a flaky server. Halving the width keeps ~4x the detail the model
        actually consumes and makes the tunnel reliable.
        """
        import os as _os
        import numpy as _np
        from PIL import Image as _Im
        max_w = int(_os.environ.get('REMOTE_MAX_W', max_w))
        imgs = obs.get('images') or {}
        out = {}
        for k, v in imgs.items():
            a = _np.asarray(v)
            if a.ndim == 3 and a.shape[1] > max_w:
                h = max(1, round(a.shape[0] * max_w / a.shape[1]))
                a = _np.asarray(_Im.fromarray(a.astype(_np.uint8)).resize((max_w, h), _Im.BILINEAR))
            out[k] = a
        if out:
            obs = dict(obs, images=out)
        return obs

    @staticmethod
    def _encode_jpeg(obs: Dict, quality: int = 85) -> Dict:
        """Send images as JPEG bytes instead of raw arrays.

        2026-11-25 measurement: server compute 0.1 s, but a 267 KB raw request took 6.5-7.4 s
        over the cloud link (25-40 KB/s). At 224 px wide a q85 JPEG is ~10 KB per view, so the
        whole request drops to ~30 KB and inference lands near the server time again.
        The server decodes when it sees `images_jpeg` (websocket_policy_server.py).
        """
        import io as _io
        import os as _os
        from PIL import Image as _Im
        q = int(_os.environ.get('REMOTE_JPEG_Q', quality))
        if _os.environ.get('REMOTE_JPEG', '1') == '0':
            return obs
        imgs = obs.get('images')
        if not imgs:
            return obs
        packed = {}
        for k, v in imgs.items():
            buf = _io.BytesIO()
            _Im.fromarray(v.astype('uint8')).save(buf, format='JPEG', quality=q)
            packed[k] = buf.getvalue()
        out = dict(obs)
        out.pop('images', None)
        out['images_jpeg'] = packed
        return out

    @override
    def infer(self, obs: Dict) -> Dict:  # noqa: UP006
        obs = self._encode_jpeg(self._shrink(obs))
        data = self._packer.pack(obs)
        self._ws.send(data)
        response = self._ws.recv()
        if isinstance(response, str):
            # we're expecting bytes; if the server sends a string, it's an error.
            raise RuntimeError(f"Error in inference server:\n{response}")
        return msgpack_numpy.unpackb(response)

    @override
    def reset(self) -> None:
        pass
