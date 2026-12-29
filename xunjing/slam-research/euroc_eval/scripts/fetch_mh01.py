#!/usr/bin/env python3
"""Fetch EuRoC MH_01_easy ASL zip from the HuggingFace mirror using parallel
HTTP Range requests on the outer zip, then raw-inflate and unzip.

Provenance:
  https://huggingface.co/datasets/GlowBond/EuRoC_MAV_Dataset
  outer entry: machine_hall/MH_01_easy/MH_01_easy.zip (deflate)
The official ASL host timed out from this network; see logs/network_probe.txt.
"""
import concurrent.futures as cf
import hashlib
import json
import os
import struct
import sys
import threading
import time
import urllib.request
import zipfile
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import remote_zip as rz  # noqa: E402

DEST = r"D:\视觉仓储\xunjing\slam-research\datasets\Euroc"
OUTER = "machine_hall/MH_01_easy/MH_01_easy.zip"
CHUNK = 2 * 1024 * 1024
THREADS = 32


def main():
    os.makedirs(DEST, exist_ok=True)
    z = rz.RemoteZip()
    entries = [e for e in z.entries if e["name"] == OUTER]
    assert len(entries) == 1, [e["name"] for e in z.entries]
    e = entries[0]
    hdr = rz.http_range(z.url, e["loff"], e["loff"] + 29)
    (sig, vneed, flags, method, mtime, mdate, crc, cs, us, fnlen, exlen) = struct.unpack("<4sHHHHHIIIHH", hdr)
    assert sig == b"PK\x03\x04" and method == 8
    data_start = e["loff"] + 30 + fnlen + exlen
    print(f"outer_url={z.url}\nouter_total={z.total}\nentry={e['name']}\nloff={e['loff']} data_start={data_start}\ncsize={e['csize']} usize={e['usize']} crc32={e['crc']:08x}", flush=True)
    info = {"outer_url": z.url, "outer_total_bytes": z.total, "entry": e["name"],
            "entry_csize": e["csize"], "entry_usize": e["usize"], "entry_crc32": f"{e['crc']:08x}",
            "data_start": data_start, "chunk_bytes": CHUNK, "threads": THREADS}

    comp_path = os.path.join(DEST, "MH_01_easy.zip.deflate")
    zip_path = os.path.join(DEST, "MH_01_easy.zip")
    if os.path.exists(zip_path) and zipfile.is_zipfile(zip_path):
        print("inner zip already present, skipping download", flush=True)
    else:
        csize = e["csize"]
        nchunks = (csize + CHUNK - 1) // CHUNK
        # O_BINARY is essential on Windows: without it os.open/ os.write uses text mode
        # and silently turns every 0x0A into 0x0D 0x0A, corrupting the deflate stream.
        fd = os.open(comp_path, os.O_RDWR | os.O_CREAT | os.O_TRUNC | getattr(os, "O_BINARY", 0), 0o644)
        os.ftruncate(fd, csize)
        done = [0] * nchunks
        lock = threading.Lock()
        state = {"bytes": 0, "chunks": 0, "t0": time.time()}

        def fetch_chunk(i):
            off = i * CHUNK
            end = min(off + CHUNK, csize) - 1
            want = end - off + 1
            last = None
            for attempt in range(10):
                try:
                    data = rz.http_range(z.url, data_start + off, data_start + end, retries=1)
                    if len(data) != want:
                        raise IOError(f"short {len(data)} != {want}")
                    # NB: os.pwrite is unavailable on Windows; locked seek+write instead.
                    with lock:
                        os.lseek(fd, off, 0)
                        view = memoryview(data)
                        while view:
                            n = os.write(fd, view)
                            view = view[n:]
                        state["bytes"] += want
                        state["chunks"] += 1
                        done[i] = 1
                        if state["chunks"] % 16 == 0 or state["chunks"] == nchunks:
                            dt = time.time() - state["t0"]
                            print(f"progress {state['chunks']}/{nchunks} chunks {state['bytes']/1e6:.1f}/{csize/1e6:.1f} MB "
                                  f"avg {state['bytes']/1e6/dt:.2f} MB/s elapsed {dt:.0f}s", flush=True)
                    return
                except Exception as ex:  # noqa: BLE001
                    last = ex
                    time.sleep(min(20, 1.0 + attempt * 1.5))
            raise RuntimeError(f"chunk {i} failed: {last!r}")

        t0 = time.time()
        with cf.ThreadPoolExecutor(max_workers=THREADS) as ex:
            futs = [ex.submit(fetch_chunk, i) for i in range(nchunks)]
            for f in cf.as_completed(futs):
                f.result()
        os.close(fd)
        dt = time.time() - t0
        got = os.path.getsize(comp_path)
        print(f"download done: {got} bytes in {dt:.1f}s ({got/1e6/dt:.2f} MB/s)", flush=True)
        assert got == e["csize"], (got, e["csize"])
        info["download_seconds"] = round(dt, 2)
        info["download_mbps"] = round(got / 1e6 / dt, 2)

        # raw inflate -> inner zip, verify CRC32 and size
        print("inflating inner zip ...", flush=True)
        t0 = time.time()
        d = zlib.decompressobj(-15)
        crc = 0
        total = 0
        sha = hashlib.sha256()
        with open(comp_path, "rb") as fi, open(zip_path, "wb") as fo:
            while True:
                buf = fi.read(8 * 1024 * 1024)
                if not buf:
                    break
                out = d.decompress(buf)
                if out:
                    fo.write(out)
                    crc = zlib.crc32(out, crc)
                    total += len(out)
                    sha.update(out)
            tail = d.flush()
            if tail:
                fo.write(tail)
                crc = zlib.crc32(tail, crc)
                total += len(tail)
                sha.update(tail)
        dt = time.time() - t0
        print(f"inflate done: {total} bytes (expected {e['usize']}) crc={crc & 0xffffffff:08x} (expected {e['crc']:08x}) in {dt:.1f}s", flush=True)
        assert total == e["usize"], (total, e["usize"])
        assert (crc & 0xFFFFFFFF) == e["crc"], (f"{crc & 0xffffffff:08x}", f"{e['crc']:08x}")
        info["inner_zip_sha256"] = sha.hexdigest()
        info["inner_zip_bytes"] = total
        info["inflate_seconds"] = round(dt, 2)

    # list + extract inner zip
    with zipfile.ZipFile(zip_path) as zf:
        names = zf.namelist()
        print("inner entries:", len(names), "bad:", zf.testzip(), flush=True)
        for n in names[:12]:
            print(" ", n, zf.getinfo(n).file_size, flush=True)
        t0 = time.time()
        zf.extractall(DEST)
        info["extract_seconds"] = round(time.time() - t0, 2)
        info["inner_entries"] = len(names)

    # The ASL inner zip stores mav0/ at its root. Normalise to the usual
    # <sequence>/mav0 layout expected by ORB-SLAM3 examples and our scripts.
    if os.path.isdir(os.path.join(DEST, "mav0")) and not os.path.isdir(os.path.join(DEST, "MH_01_easy", "mav0")):
        os.makedirs(os.path.join(DEST, "MH_01_easy"), exist_ok=True)
        os.rename(os.path.join(DEST, "mav0"), os.path.join(DEST, "MH_01_easy", "mav0"))

    # manifest with counts for key mav0 streams
    mav0 = os.path.join(DEST, "MH_01_easy", "mav0")
    counts = {}
    for sub in ["cam0/data", "cam1/data"]:
        p = os.path.join(mav0, sub)
        counts[sub + "_png"] = len([x for x in os.listdir(p) if x.endswith(".png")]) if os.path.isdir(p) else None
    for sub in ["imu0", "state_groundtruth_estimate0"]:
        p = os.path.join(mav0, sub, "data.csv")
        counts[sub + "_csv_rows"] = sum(1 for _ in open(p, encoding="utf-8", errors="replace")) if os.path.isfile(p) else None
    counts["mav0_entries"] = sorted(os.listdir(mav0)) if os.path.isdir(mav0) else None
    info["counts"] = counts
    with open(os.path.join(DEST, "MH_01_easy.fetch_manifest.json"), "w", encoding="utf-8") as f:
        json.dump(info, f, indent=2, ensure_ascii=False)
    print(json.dumps(info, indent=2, ensure_ascii=False))

    # remove compressed intermediate only after full success
    if os.path.exists(comp_path):
        os.remove(comp_path)
        print("removed compressed intermediate", flush=True)


if __name__ == "__main__":
    main()
