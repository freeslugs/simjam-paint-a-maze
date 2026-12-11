"""Replace a machine part's config with a JSON file, keeping its fragments, using your `viam login`.

    venv/bin/python tools/set_config.py <part-id> <config.json>

A fresh RELOAD value on local modules makes viam-server restart them, so new code runs.
"""
import asyncio
import json
import subprocess
import sys
import time

from viam.app.viam_client import ViamClient
from viam.rpc.dial import DialOptions, _dial_app


async def main(part_id: str, path: str):
    token = subprocess.check_output(["viam", "login", "print-access-token"], text=True).strip().splitlines()[-1]
    client = ViamClient()
    client._dial_options = DialOptions()
    client._channel = await _dial_app("app.viam.com", DialOptions())
    client._metadata = {"authorization": f"Bearer {token}"}
    part = await client.app_client.get_robot_part(part_id)
    current = part.robot_config or {}
    cfg = json.load(open(path))
    if current.get("fragments"):
        cfg["fragments"] = current["fragments"]
    for m in cfg.get("modules", []):
        if m.get("type") == "local":
            m.setdefault("env", {})["RELOAD"] = str(int(time.time()))
    await client.app_client.update_robot_part(part_id, part.name, robot_config=cfg)
    print(f"updated {part.name}: {len(cfg.get('components', []))} components")
    client.close()


if __name__ == "__main__":
    asyncio.run(main(sys.argv[1], sys.argv[2]))
