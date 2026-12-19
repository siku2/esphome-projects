"""Web viewer that shows DDP frames on the LEDs at their 3D positions."""

import asyncio
import contextlib
from importlib import resources
from pathlib import Path

from aiohttp import WSMsgType, web

from bean.voxel_cloud import ddp, positions

FRAME_INTERVAL_S = 1 / 60


class Frames:
    """Holds the latest frame and wakes up the clients that wait for it."""

    def __init__(self) -> None:
        self.latest = b""
        self.count = 0
        self.changed = asyncio.Condition()

    async def publish(self, frame: bytes) -> None:
        async with self.changed:
            self.latest = frame
            self.count += 1
            self.changed.notify_all()

    async def wait_newer(self, seen: int) -> tuple[int, bytes]:
        """The latest frame and its count, once the count differs from `seen`."""
        async with self.changed:
            _ = await self.changed.wait_for(lambda: self.count != seen)
            return self.count, self.latest


class DdpProtocol(asyncio.DatagramProtocol):
    def __init__(self, frames: Frames) -> None:
        self.frames = frames
        self.buffer = ddp.FrameBuffer()

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        packet = ddp.parse(data)
        if packet is None:
            return
        frame = self.buffer.add(packet)
        if frame is not None:
            asyncio.get_running_loop().create_task(self.frames.publish(frame))


def create_app(positions_path: Path, frames: Frames) -> web.Application:
    index = (
        resources.files("bean.voxel_cloud").joinpath("static/index.html").read_text()
    )

    async def handle_index(request: web.Request) -> web.Response:
        return web.Response(text=index, content_type="text/html")

    async def handle_positions(request: web.Request) -> web.Response:
        known = positions.load(positions_path)
        filled = positions.fill_gaps(known, max(known, default=-1) + 1)
        return web.json_response(positions.to_json(filled))

    async def handle_filled(request: web.Request) -> web.Response:
        known = positions.load(positions_path)
        filled = positions.fill_gaps(known, max(known, default=-1) + 1)
        return web.json_response(sorted(filled.keys() - known.keys()))

    async def handle_frames(request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        seen = frames.count
        if frames.latest:
            await ws.send_bytes(frames.latest)

        async def drain() -> None:
            async for msg in ws:
                if msg.type == WSMsgType.ERROR:
                    break

        reader = asyncio.ensure_future(drain())
        try:
            while not ws.closed and not reader.done():
                waiter = asyncio.ensure_future(frames.wait_newer(seen))
                done, _ = await asyncio.wait(
                    {waiter, reader}, return_when=asyncio.FIRST_COMPLETED
                )
                if waiter not in done:
                    waiter.cancel()
                    break
                seen, frame = waiter.result()
                await ws.send_bytes(frame)
                await asyncio.sleep(FRAME_INTERVAL_S)
        except ConnectionResetError:
            pass
        finally:
            reader.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await reader
        return ws

    app = web.Application()
    app.router.add_get("/", handle_index)
    app.router.add_get("/positions", handle_positions)
    app.router.add_get("/filled", handle_filled)
    app.router.add_get("/frames", handle_frames)
    return app


async def serve(positions_path: Path, bind: str, http_port: int, ddp_port: int) -> None:
    frames = Frames()
    loop = asyncio.get_running_loop()
    transport, _ = await loop.create_datagram_endpoint(
        lambda: DdpProtocol(frames), local_addr=(bind, ddp_port)
    )
    runner = web.AppRunner(create_app(positions_path, frames))
    await runner.setup()
    await web.TCPSite(runner, bind, http_port).start()
    print(
        f"Viewer on http://{bind}:{http_port}/, listening for DDP on udp://{bind}:{ddp_port}",
        flush=True,
    )
    try:
        await asyncio.Event().wait()
    finally:
        transport.close()
        await runner.cleanup()
