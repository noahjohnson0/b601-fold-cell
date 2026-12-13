"""Relay localhost:PORT to the headset's adb over Wi-Fi, for when macOS blocks adb itself.

macOS's Local Network privacy can refuse adb (and a uv Python) a LAN connection ("No route to
host") while the system's own /usr/bin/nc reaches the same address fine. adb connecting to
localhost is not a LAN connection, so this relay accepts adb on localhost and hands each connection
to an nc child for the LAN leg:

    uv run python scripts/adb_relay.py 192.0.2.71       # listens on 127.0.0.1:5556
    adb connect 127.0.0.1:5556

scripts/quest_app.py wifi starts it when a direct connect fails.
"""
import argparse
import asyncio


async def pipe(r: asyncio.StreamReader, w: asyncio.StreamWriter):
    try:
        while data := await r.read(65536):
            w.write(data)
            await w.drain()
    except (ConnectionError, asyncio.CancelledError):
        pass
    finally:
        w.close()


async def main(host: str, port: int, listen: int):
    async def handle(cr, cw):
        nc = await asyncio.create_subprocess_exec("/usr/bin/nc", host, str(port), stdin=asyncio.subprocess.PIPE,
                                                  stdout=asyncio.subprocess.PIPE)
        await asyncio.gather(pipe(cr, nc.stdin), pipe(nc.stdout, cw))
        if nc.returncode is None:
            nc.kill()

    server = await asyncio.start_server(handle, "127.0.0.1", listen)
    print(f"relaying 127.0.0.1:{listen} -> {host}:{port}", flush=True)
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=5555)
    ap.add_argument("--listen", type=int, default=5556)
    a = ap.parse_args()
    asyncio.run(main(a.host, a.port, a.listen))
