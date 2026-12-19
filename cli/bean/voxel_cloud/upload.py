"""Write LED positions to a device over the ESPHome native API."""

from aioesphomeapi.client import APIClient
from aioesphomeapi.core import APIConnectionError
from aioesphomeapi.model import UserService

from bean.voxel_cloud.positions import Positions

CHUNK = 100


class UploadError(Exception):
    pass


def to_millimeters(positions: Positions) -> dict[int, tuple[int, int, int]]:
    return {
        i: (round(x * 1000), round(y * 1000), round(z * 1000))
        for i, (x, y, z) in positions.items()
    }


def chunks(
    positions: Positions, size: int = CHUNK
) -> list[tuple[int, list[int], list[int], list[int]]]:
    """Split consecutive LEDs into (offset, x, y, z) runs in millimeters."""
    mm = to_millimeters(positions)
    out: list[tuple[int, list[int], list[int], list[int]]] = []
    for i in sorted(mm):
        if not out or out[-1][0] + len(out[-1][1]) != i or len(out[-1][1]) >= size:
            out.append((i, [], [], []))
        x, y, z = mm[i]
        out[-1][1].append(x)
        out[-1][2].append(y)
        out[-1][3].append(z)
    return out


async def upload(
    host: str, port: int, api_key: str | None, positions: Positions
) -> None:
    client = APIClient(host, port, None, noise_psk=api_key)
    try:
        await client.connect(login=True)
    except APIConnectionError as err:
        raise UploadError(f"cannot connect to {host}: {err}") from err
    try:
        _, services = await client.list_entities_services()
        by_name: dict[str, UserService] = {s.name: s for s in services}
        missing = {"set_positions", "save_positions"} - by_name.keys()
        if missing:
            raise UploadError(f"{host} has no action {', '.join(sorted(missing))}")
        for offset, x, y, z in chunks(positions):
            await client.execute_service(
                by_name["set_positions"], {"offset": offset, "x": x, "y": y, "z": z}
            )
        await client.execute_service(by_name["save_positions"], {})
    finally:
        await client.disconnect()
