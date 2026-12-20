#!/usr/bin/env python3
"""
Test server for the ESP32-S3 WiFi + BLE mouse coexistence test.

Listens on TCP 4321, reads newline-delimited JSON events from the ESP32:
  {"type":"hello",...}                         on connect
  {"type":"timer","seq":N,"up_ms":..,"late_ms":..,"rssi":..,"ble":0|1,"heap":..}   every 1 s
  {"type":"mouse","buttons":N,"pressed":N,"released":N,"lag_ms":..,"up_ms":..}      per button change
  {"type":"ble","state":"connected"|"disconnected","up_ms":..}

Reports what matters for the coexistence question: timer interval jitter (as seen by the ESP32
and as seen here), sequence gaps, and how long mouse events waited on the ESP32 before sending.

Usage:  python3 server.py            # print everything
        python3 server.py --quiet    # only anomalies, mouse events and 30 s summaries
Make sure the firewall allows inbound TCP 4321 and that this host answers as home.local.
"""
import argparse
import asyncio
import json
import socket
import time

PORT = 4321
SLOW_MS = 1250      # arrival interval above this is flagged
FAST_MS = 750       # ... or below this (a burst after a stall)
SUMMARY_EVERY = 30  # timer events


def ts():
    return time.strftime("%H:%M:%S")


def button_names(mask):
    names = [n for bit, n in ((1, "LEFT"), (2, "RIGHT"), (4, "MIDDLE"), (8, "SIDE1"), (16, "SIDE2"))
             if mask & bit]
    return "+".join(names) if names else "-"


async def handle(reader, writer, quiet):
    peer = writer.get_extra_info("peername")
    sock = writer.get_extra_info("socket")
    if sock is not None:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print(f"[{ts()}] connected {peer[0]}:{peer[1]}")

    last_seq = last_up = last_arr = None
    arr_dts, esp_dts, lates, lags = [], [], [], []
    count = 0

    try:
        while True:
            line = await reader.readline()
            if not line:
                break
            arr = time.monotonic()
            try:
                ev = json.loads(line)
            except ValueError:
                print(f"[{ts()}] unparseable: {line!r}")
                continue

            kind = ev.get("type")

            if kind == "timer":
                count += 1
                seq, up = ev.get("seq"), ev.get("up_ms")
                flags = []
                if last_seq is not None and seq != last_seq + 1:
                    flags.append(f"SEQ GAP {last_seq}->{seq}")
                esp_dt = ((up - last_up) & 0xFFFFFFFF) if last_up is not None else None
                arr_dt = (arr - last_arr) * 1000 if last_arr is not None else None
                if arr_dt is not None:
                    arr_dts.append(arr_dt)
                    if arr_dt > SLOW_MS:
                        flags.append("SLOW")
                    elif arr_dt < FAST_MS:
                        flags.append("BURST")
                if esp_dt is not None:
                    esp_dts.append(esp_dt)
                lates.append(ev.get("late_ms", 0))
                if not quiet or flags:
                    print(f"[{ts()}] timer seq={seq} esp_dt={esp_dt} arr_dt="
                          f"{'%.0f' % arr_dt if arr_dt is not None else None} late={ev.get('late_ms')} "
                          f"rssi={ev.get('rssi')} ble={ev.get('ble')} heap={ev.get('heap')}"
                          f"{'  <-- ' + ', '.join(flags) if flags else ''}")
                last_seq, last_up, last_arr = seq, up, arr

                if count % SUMMARY_EVERY == 0 and arr_dts:
                    print(f"[{ts()}] --- last {SUMMARY_EVERY}: arrival interval "
                          f"min/avg/max {min(arr_dts):.0f}/{sum(arr_dts)/len(arr_dts):.0f}/{max(arr_dts):.0f} ms, "
                          f"timer late max {max(lates)} ms"
                          f"{', mouse lag max %d ms' % max(lags) if lags else ''} ---")
                    arr_dts.clear(); esp_dts.clear(); lates.clear(); lags.clear()

            elif kind == "mouse":
                lag = ev.get("lag_ms", 0)
                lags.append(lag)
                print(f"[{ts()}] MOUSE buttons={button_names(ev.get('buttons', 0))} "
                      f"pressed={button_names(ev.get('pressed', 0))} "
                      f"released={button_names(ev.get('released', 0))} lag={lag} ms")

            elif kind in ("hello", "ble"):
                print(f"[{ts()}] {kind.upper()} {line.decode(errors='replace').strip()}")

            else:
                print(f"[{ts()}] ? {line.decode(errors='replace').strip()}")
    except (ConnectionError, asyncio.IncompleteReadError):
        pass
    finally:
        print(f"[{ts()}] disconnected {peer[0]}:{peer[1]}")
        writer.close()


async def main(quiet):
    server = await asyncio.start_server(lambda r, w: handle(r, w, quiet), "0.0.0.0", PORT)
    print(f"[{ts()}] listening on 0.0.0.0:{PORT} (host {socket.gethostname()})")
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--quiet", action="store_true", help="only anomalies, mouse events, summaries")
    args = ap.parse_args()
    try:
        asyncio.run(main(args.quiet))
    except KeyboardInterrupt:
        pass
