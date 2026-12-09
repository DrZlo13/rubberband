#!/usr/bin/env python3
"""Fetch the extended test boards listed in test_data/manifest.json.

Bundled boards are already in the repository. The rest (too large to bundle, or not
licensed for redistribution) are downloaded from their upstream repositories at the
pinned commit into test_data/extended/<id>/ and checked against the git blob hash
recorded in the manifest.

    python3 tools/fetch_test_data.py            # all extended boards
    python3 tools/fetch_test_data.py bm9 video  # only boards whose id contains one of these
    python3 tools/fetch_test_data.py --verify   # also re-check the bundled boards' hashes
"""
import hashlib
import json
import os
import sys
import urllib.parse
import urllib.request

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "test_data")


def blob_sha(data):
    return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()


def raw_url(up, path):
    q = urllib.parse.quote(path)
    kind = up["kind"]
    if kind == "github":
        return f"https://raw.githubusercontent.com/{up['repo']}/{up['ref']}/{q}"
    if kind == "gitlab":
        return f"https://gitlab.com/{up['repo']}/-/raw/{up['ref']}/{q}"
    if kind == "codeberg":
        return f"https://codeberg.org/{up['repo']}/raw/commit/{up['ref']}/{q}"
    raise ValueError(f"no fetcher for upstream kind {kind!r}")


def get(url):
    req = urllib.request.Request(url, headers={"User-Agent": "rubberband-fetch-test-data"})
    with urllib.request.urlopen(req, timeout=120) as r:
        return r.read()


def main():
    args = sys.argv[1:]
    verify = "--verify" in args
    pats = [a for a in args if not a.startswith("--")]
    boards = json.load(open(os.path.join(ROOT, "manifest.json")))["boards"]
    bad = 0
    for b in boards:
        if pats and not any(p in b["id"] for p in pats):
            continue
        up = b["upstream"]
        d = os.path.join(ROOT, b["path"])
        if b["bundled"]:
            if not verify:
                continue
            for f, want in up["blobs"].items():
                got = blob_sha(open(os.path.join(d, f), "rb").read())
                if got != want:
                    print(f"MISMATCH {b['id']}/{f}")
                    bad += 1
            continue
        os.makedirs(d, exist_ok=True)
        for f, path in up["files"].items():
            dst = os.path.join(d, f)
            want = up["blobs"][f]
            if os.path.exists(dst) and blob_sha(open(dst, "rb").read()) == want:
                continue
            try:
                data = get(raw_url(up, path))
            except Exception as e:
                print(f"FAILED   {b['id']}/{f}: {e}")
                bad += 1
                continue
            if blob_sha(data) != want:
                print(f"MISMATCH {b['id']}/{f}: upstream content differs from the manifest")
                bad += 1
                continue
            open(dst, "wb").write(data)
        print(f"ok       {b['id']}  ({b['licence']})")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
