#!/usr/bin/env python3
"""Reset the cafe, run one drinks service and print PASS or FAIL.

    export VIAM_ADDRESS=<machine address>        # CONNECT tab of the machine in the Viam app
    export VIAM_API_KEY_ID=<api key id>
    export VIAM_API_KEY=<api key>
    python3 scripts/run_demo.py                  # both waiters, random tables and guests
    python3 scripts/run_demo.py --seed 7         # the same service every time
    python3 scripts/run_demo.py --rush           # full speed with jerky hands: expect spills and a FAIL
    python3 scripts/run_demo.py --local 127.0.0.1:8790   # a viam-server on this computer, no API key

Needs `pip install viam-sdk`. Exits 0 on PASS and 1 on FAIL.
"""

import argparse
import asyncio
import json
import os
import sys

from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.services.generic import Generic


async def connect(args) -> RobotClient:
    if args.local:
        opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True))
        return await RobotClient.at_address(args.local, opts)
    try:
        address, key_id, key = (os.environ[k] for k in ("VIAM_ADDRESS", "VIAM_API_KEY_ID", "VIAM_API_KEY"))
    except KeyError as missing:
        sys.exit(f"Set {missing.args[0]} (see the top of this file), or use --local <host:port>.")
    return await RobotClient.at_address(address, RobotClient.Options.with_api_key(api_key=key, api_key_id=key_id))


async def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--local", metavar="HOST:PORT", help="a local viam-server instead of a cloud machine")
    parser.add_argument("--seed", type=int, help="pick the same tables and guests every time")
    parser.add_argument("--rush", action="store_true", help="drive and move at full speed (the run should fail)")
    parser.add_argument("--service", default="simjam-test")
    args = parser.parse_args()

    machine = await connect(args)
    try:
        test = Generic.from_robot(machine, args.service)
        print("reset ...", await test.do_command({"command": "reset"}))
        command = {"command": "run", "rush": args.rush}
        if args.seed is not None:
            command["seed"] = args.seed
        print("run ... (about four minutes; watch scene-cam on the CONTROL tab)")

        async def progress():
            last = None
            while True:
                await asyncio.sleep(5)
                phase = (await test.do_command({"command": "status"})).get("phase")
                if phase and phase != last:
                    print("   ", ", ".join(f"waiter {r}: {text}" for r, text in sorted(phase.items())))
                    last = phase

        watcher = asyncio.create_task(progress())
        try:
            result = await test.do_command(command, timeout=1800)
        finally:
            watcher.cancel()
        print(json.dumps(result.get("metrics", {}), indent=2, sort_keys=True))
        print()
        print(result["summary"])
        print("PASS" if result["passed"] else "FAIL")
        return 0 if result["passed"] else 1
    finally:
        await machine.close()


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
