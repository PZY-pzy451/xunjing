#!/usr/bin/env python3
"""Minimal HTTP-Range zip reader for EuRoC HF mirror (zip64 aware).

Usage:
  python remote_zip.py list [url] [pattern]
  python remote_zip.py extract <pattern> <dest_dir> [url]

Only stdlib (urllib). Range requests go through HF resolve -> CDN.
"""
import io
import os
import struct
import sys
import time
import urllib.request
import zlib

URL = "https://huggingface.co/datasets/GlowBond/EuRoC_MAV_Dataset/resolve/main/machine_hall.zip"
UA = {"User-Agent": "Mozilla/5.0 (EuRoC-eval remotezip)"}


def http_range(url, start, end, retries=5):
    """Inclusive byte range [start, end]. Returns bytes."""
    last = None
    for attempt in range(retries):
        try:
            req = urllib.request.Request(url, headers={**UA, "Range": f"bytes={start}-{end}"})
            with urllib.request.urlopen(req, timeout=90) as r:
                data = r.read()
            if len(data) != end - start + 1:
                raise IOError(f"short read {len(data)} != {end - start + 1}")
            return data
        except Exception as e:  # noqa: BLE001
            last = e
            time.sleep(1.5 * (attempt + 1))
    raise last


def get_total(url):
    req = urllib.request.Request(url, headers={**UA, "Range": "bytes=0-0"})
    with urllib.request.urlopen(req, timeout=90) as r:
        cr = r.headers.get("Content-Range", "")
        r.read()
    # e.g. bytes 0-0/12683729426
    return int(cr.rsplit("/", 1)[1])


class RemoteZip:
    def __init__(self, url=URL):
        self.url = url
        self.total = get_total(url)
        tail_len = min(self.total, 256 * 1024)
        tail = http_range(url, self.total - tail_len, self.total - 1)
        self.tail_base = self.total - tail_len
        eocd = tail.rfind(b"PK\x05\x06")
        if eocd < 0:
            raise RuntimeError("EOCD not found")
        (sig, disk, cd_disk, n_disk, n_total, cd_size, cd_off, comment_len) = struct.unpack_from("<4sHHHHIIH", tail, eocd)
        self.n_total, self.cd_size, self.cd_off = n_total, cd_size, cd_off
        # zip64?
        loc = tail.rfind(b"PK\x06\x07", 0, eocd)
        if loc >= 0 and (n_total == 0xFFFF or cd_size == 0xFFFFFFFF or cd_off == 0xFFFFFFFF):
            z64_off = struct.unpack_from("<Q", tail, loc + 8)[0]
            rec = http_range(url, z64_off, z64_off + 55)
            # sig(4) size(8) ver(2) verneed(2) disk(4) cddisk(4) ndisk(8) ntotal(8) cdsize(8) cdoff(8)
            (s, rec_size, v1, v2, d0, d1, nd, nt, cds, cdo) = struct.unpack_from("<4sQHHIIQQQQ", rec, 0)
            assert s == b"PK\x06\x06"
            self.n_total, self.cd_size, self.cd_off = nt, cds, cdo
        # central directory might be large; fetch in one range (12.7GB zip probably few hundred entries)
        if self.cd_off + self.cd_size > self.total:
            raise RuntimeError("bad CD bounds")
        self.cd = http_range(url, self.cd_off, self.cd_off + self.cd_size - 1)
        self.entries = self._parse_cd(self.cd)

    @staticmethod
    def _parse_cd(cd):
        entries = []
        p = 0
        while p + 46 <= len(cd) and cd[p:p + 4] == b"PK\x01\x02":
            (sig, vmade, vneed, flags, method, mtime, mdate, crc, csize, usize, fnlen, exlen, clen, disk, iattr, eattr, loff) = struct.unpack_from("<4sHHHHHHIIIHHHHHII", cd, p)
            p += 46
            name = cd[p:p + fnlen].decode("utf-8", "replace")
            p += fnlen
            extra = cd[p:p + exlen]
            p += exlen
            p += clen
            # zip64 extra
            q = 0
            while q + 4 <= len(extra):
                hid, hlen = struct.unpack_from("<HH", extra, q)
                q += 4
                body = extra[q:q + hlen]
                q += hlen
                if hid == 0x0001:
                    off = 0
                    if usize == 0xFFFFFFFF:
                        usize = struct.unpack_from("<Q", body, off)[0]; off += 8
                    if csize == 0xFFFFFFFF:
                        csize = struct.unpack_from("<Q", body, off)[0]; off += 8
                    if loff == 0xFFFFFFFF:
                        loff = struct.unpack_from("<Q", body, off)[0]; off += 8
            entries.append({"name": name, "method": method, "flags": flags, "crc": crc,
                            "csize": csize, "usize": usize, "loff": loff})
        return entries

    def extract(self, entry, out_path):
        # fetch local header (30 bytes + name + extra)
        hdr = http_range(self.url, entry["loff"], entry["loff"] + 29)
        (sig, vneed, flags, method, mtime, mdate, crc, cs, us, fnlen, exlen) = struct.unpack("<4sHHHHHIIIHH", hdr)
        assert sig == b"PK\x03\x04", "bad local header"
        data_start = entry["loff"] + 30 + fnlen + exlen
        data_end = data_start + entry["csize"] - 1
        os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
        t0 = time.time()
        with open(out_path, "wb") as f:
            pos = data_start
            crc_calc = 0
            while pos <= data_end:
                chunk_end = min(pos + 8 * 1024 * 1024 - 1, data_end)
                chunk = http_range(self.url, pos, chunk_end, retries=8)
                f.write(chunk)
                crc_calc = zlib.crc32(chunk, crc_calc)
                pos = chunk_end + 1
            dt = time.time() - t0
        if entry["method"] == 0:
            out_crc = crc_calc & 0xFFFFFFFF
            got = entry["csize"]
        elif entry["method"] == 8:
            # stream-decompress deflate to verify (fetch again is expensive); do in memory for small files only
            out_crc = None
            got = entry["usize"]
        else:
            out_crc = None
            got = entry["csize"]
        return {"path": out_path, "size": got, "seconds": round(dt, 2), "method": entry["method"],
                "crc_expected": entry["crc"], "crc_calc": out_crc}


def main():
    if len(sys.argv) < 2:
        print(__doc__); return
    cmd = sys.argv[1]
    z = RemoteZip()
    print(f"remote total={z.total} entries={len(z.entries)}", flush=True)
    if cmd == "list":
        pat = sys.argv[2] if len(sys.argv) > 2 else ""
        for e in z.entries:
            if pat in e["name"]:
                print(f"{e['usize']:>14}  {e['csize']:>14}  m={e['method']}  {e['name']}")
    elif cmd == "extract":
        pat, dest = sys.argv[2], sys.argv[3]
        sel = [e for e in z.entries if pat in e["name"]]
        print(f"selected {len(sel)} entries")
        for e in sel:
            # sanitize path
            rel = e["name"].replace("\\", "/").lstrip("/")
            if ".." in rel.split("/"):
                raise RuntimeError("unsafe path " + rel)
            out = os.path.join(dest, rel)
            if os.path.exists(out) and os.path.getsize(out) == e["usize"]:
                print("SKIP exists", out, e["usize"], flush=True)
                continue
            print(f"GET {e['name']} usize={e['usize']} method={e['method']}", flush=True)
            r = z.extract(e, out)
            print("DONE", r, flush=True)


if __name__ == "__main__":
    main()
