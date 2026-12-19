import asyncio
import json
from pathlib import Path

from aiohttp.test_utils import TestClient, TestServer

from bean.voxel_cloud.viewer import Frames, create_app


def test_wait_newer_returns_a_frame_published_earlier() -> None:
    async def run() -> tuple[int, bytes]:
        frames = Frames()
        await frames.publish(b"a")
        await frames.publish(b"b")
        return await asyncio.wait_for(frames.wait_newer(1), 1)

    assert asyncio.run(run()) == (2, b"b")


def test_app_serves_the_page_and_frames(tmp_path: Path) -> None:
    path = tmp_path / "p.json"
    path.write_text(json.dumps({"positions": {"0": [0, 0, 0], "2": [0, 0, 0.06]}}))

    async def run() -> None:
        frames = Frames()
        async with TestClient(TestServer(create_app(path, frames))) as client:
            page = await client.get("/")
            assert "<html" in (await page.text()).lower()
            filled = await client.get("/filled")
            assert await filled.json() == [1]
            ws = await client.ws_connect("/frames")
            await frames.publish(b"a")
            assert await ws.receive_bytes(timeout=1) == b"a"
            # The second frame arrives while the handler paces the first one.
            await frames.publish(b"b")
            await frames.publish(b"c")
            received = b""
            while received != b"c":
                received = await ws.receive_bytes(timeout=1)
            await ws.close()

    asyncio.run(run())
