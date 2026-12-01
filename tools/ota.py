#!/usr/bin/env python3
"""ota -- deploy a firmware image to the Nucleus P4 over POST /ota, and prove it.

Three steps, and the third is the one that makes this a deploy rather than an
upload: read the version the hub is REPORTING now, push the image (after the
PAIR double press it needs, below), then wait
until a hub answers with a DIFFERENT version. "Upload completed" is not
"deployed" (C-8); the only evidence that counts is the running hub's own
FIRMWARE_VERSION, read off the /diag header. WELCOME identity carries
MAJOR.MINOR only (RFC-102), which a patch flash never moves.

Constraints:
- RAW BODY, NEVER MULTIPART. The firmware streams the request straight into
  esp_ota_write. urllib sends exactly the bytes and a Content-Length, which is
  what the handler reads to size the erase.
- A RELEASE IMAGE NEEDS A PERSON AT THE MACHINE. POST /ota/arm opens a
  request, this tool prints "double-press PAIR", polls GET /ota/arm until the
  press approves it, then sends the image with the request's id
  (flagship_p4/src/system/ValenceOta.h). There is no key that skips it.
- A BENCH IMAGE (version ending -bench) is pushed with X-OTA-Token instead,
  no press: only bench firmware compiles that key in. The token is never a
  command-line argument by default: it is read out of the git-ignored
  flagship_p4/src/secrets.h, the same file the firmware compiles it from, so
  the two cannot drift. --token overrides for a foreign board.
- A firmware answering 404 to /ota/arm predates the press; it takes the token,
  and the tool falls back to it. Remove the fallback once no board runs a
  pre-0.1.58 image.
- 409 is the machine refusing: not idle (motion running or motor power on),
  or an image of another board or naming none (OtaArm.h imageFit()). The
  reason is printed; stop the machine and run again, or flash over USB.
- THE IMAGE IS CHECKED BEFORE IT LEAVES THE HOST. --image and --expect are
  both required, and the FIRMWARE_VERSION string compiled into the .bin must
  equal --expect or nothing is sent. There is no default image: two build
  envs share one tree and the wrong one was pushed once (bd val-bep).
- A NEW IMAGE IS ON TRIAL. It reverts unless it brings the hub and WiFi up, so
  a poll that times out means the board is BACK ON THE OLD SLOT, not bricked.

See: .claude/rules/build-test-deploy.md, bd val-091.16
"""

import argparse
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request

_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

SECRETS = os.path.join(_ROOT, "flagship_p4", "src", "secrets.h")


def read_token(path):
    try:
        text = open(path, encoding="utf-8", errors="replace").read()
    except OSError as e:
        return None, "cannot read %s: %s" % (path, e)
    m = re.search(r'#\s*define\s+SECRET_OTA_TOKEN\s+"([^"]+)"', text)
    if not m:
        return None, "no SECRET_OTA_TOKEN in %s (see secrets.example.h)" % path
    return m.group(1), None


def image_version(path):
    """The FIRMWARE_VERSION string compiled into the image, or None unless exactly one."""
    found = set(re.findall(rb"\d+\.\d+\.\d+-p4hub[\w.-]*", open(path, "rb").read()))
    return found.pop().decode() if len(found) == 1 else None


def diag_head(ip, timeout=10.0):
    """(version, img, slot) from the /diag header, or Nones if nothing answered.

    The header is '# <hub> <FIRMWARE_VERSION> git=.. slot=.. img=<valid|pending> ..';
    img= is 'valid' once the image bought itself. ?from= past the end returns
    the header and the footer and nothing between, so this costs two lines
    rather than the whole archive.
    """
    try:
        with urllib.request.urlopen("http://%s/diag?from=4294967295" % ip, timeout=timeout) as r:
            head = r.read().decode("utf-8", "replace").splitlines()[0]
    except Exception:
        return None, None, None
    m = re.match(r"#\s+\S+\s+(\S+)\s.*\bslot=(\S+)\s+img=(\w+)", head)
    return (m.group(1), m.group(3), m.group(2)) if m else (None, None, None)


def http(method, url, timeout=10.0, data=None, headers=None):
    """(status, body text); status None when nothing answered."""
    req = urllib.request.Request(url, data=data, method=method, headers=headers or {})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read().decode("utf-8", "replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode("utf-8", "replace")
    except Exception as e:
        return None, str(e)


def arm(ip):
    """The approved request id; 'legacy' when the firmware predates /ota/arm; None on failure."""
    status, body = http("POST", "http://%s/ota/arm" % ip, data=b"")
    if status == 404:
        return "legacy"
    if status != 202:
        print("POST /ota/arm -> %s: %s" % (status, body.strip()))
        return None
    req = json.loads(body)
    rid, window = req["id"], int(req["window_s"])
    print(">>> double-press PAIR on the machine within %d s <<<" % window)
    deadline = time.time() + window + 5
    while time.time() < deadline:
        time.sleep(1.0)
        status, body = http("GET", "http://%s/ota/arm?id=%s" % (ip, rid))
        state = json.loads(body).get("state") if status == 200 else None
        if state == "approved":
            print("approved: PAIR double press seen")
            return rid
        if state == "expired":
            break
    print("FAIL: no PAIR double press inside the window; nothing sent")
    return None


def post_image(ip, image, token, rid, timeout):
    body = open(image, "rb").read()
    url = "http://%s/ota" % ip + ("?id=%s" % rid if rid else "")
    req = urllib.request.Request(url, data=body, method="POST")
    if token:
        req.add_header("X-OTA-Token", token)
    req.add_header("Content-Type", "application/octet-stream")
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read().decode("utf-8", "replace"), time.time() - t0, len(body)
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode("utf-8", "replace"), time.time() - t0, len(body)
    except (TimeoutError, OSError) as e:
        # The reply can be lost when the board restarts into the new image
        # before it flushes; the slot check below is the evidence either way.
        return None, str(e), time.time() - t0, len(body)


def latest_artifact():
    """The highest artifacts/fw-X.Y.Z-p4hub-bench.bin; branch images (other suffixes) never match."""
    import re
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "artifacts")
    best = None
    for f in os.listdir(d):
        m = re.fullmatch(r"fw-(\d+)\.(\d+)\.(\d+)-p4hub-bench\.bin", f)
        if m:
            key = tuple(int(x) for x in m.groups())
            if best is None or key > best[0]:
                best = (key, f)
    if best is None:
        raise SystemExit("FAIL: no artifacts/fw-X.Y.Z-p4hub-bench.bin")
    ver = "%d.%d.%d-p4hub-bench" % best[0]
    return os.path.normpath(os.path.join(d, best[1])), ver

def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", default="192.168.1.118")
    ap.add_argument("--image", default=None,
                    help="flagship_p4/.pio/build/<env>/firmware.bin; no default (bd val-bep)")
    ap.add_argument("--latest", action="store_true",
                    help="flash the highest artifacts/fw-X.Y.Z-p4hub-bench.bin; --expect is its file name's version")
    ap.add_argument("--token", default=None, help="overrides the value read from secrets.h")
    ap.add_argument("--secrets", default=SECRETS)
    ap.add_argument("--timeout", type=float, default=300.0, help="seconds for the upload itself")
    ap.add_argument("--wait", type=float, default=150.0, help="seconds to wait for the new version")
    ap.add_argument("--expect", default=None,
                    help="the image must carry this FIRMWARE_VERSION, and the board must come back as it")
    ap.add_argument("--dry-run", action="store_true", help="check the image, send nothing")
    args = ap.parse_args()
    if args.latest:
        if args.image or args.expect:
            ap.error("--latest picks --image and --expect itself; pass neither")
        args.image, args.expect = latest_artifact()
    elif not (args.image and args.expect):
        ap.error("--image and --expect are both required (or --latest)")

    if not os.path.isfile(args.image):
        print("FAIL: no image at %s (build it first)" % args.image)
        return 1
    built = image_version(args.image)
    print("image   : %s (%u B) carries %s" % (args.image, os.path.getsize(args.image), built or "<no single version>"))
    if built != args.expect:
        print("REFUSED: image is %s, --expect is %s; nothing sent" % (built, args.expect))
        return 1
    if args.dry_run:
        print("dry run : image matches, nothing sent")
        return 0
    # The slot, not the version, marks the new image: a same-version redeploy
    # boots the other slot.
    before, _, before_slot = diag_head(args.ip)
    print("running : %s" % (before or "<no answer>"))

    token, rid = None, None
    if not built.endswith("-bench"):
        rid = arm(args.ip)
        if rid is None:
            return 1
        if rid == "legacy":
            print("firmware predates /ota/arm: falling back to X-OTA-Token")
            rid = None
    if rid is None:
        token = args.token
        if token is None:
            token, err = read_token(args.secrets)
            if token is None:
                print("FAIL: %s" % err)
                return 1

    status, body, secs, sent = post_image(args.ip, args.image, token, rid, args.timeout)
    print("POST /ota -> %s in %.1f s (%.0f kB/s)" % (status, secs, sent / 1024.0 / max(secs, 1e-3)))
    for line in body.strip().splitlines():
        print("  %s" % line)
    if status is None:
        print("no reply to the upload; checking whether the board booted a new slot")
    elif status != 200:
        return 1

    # The board reboots into a PENDING_VERIFY image, so a new version answering
    # is NOT the end of the test: the image also has to buy itself, and until
    # it does the next reset takes it away. Wait for both. Anything else inside
    # the window means the rollback worked, not that the tool failed.
    t0 = time.time()
    deadline = t0 + args.wait
    seen = None
    while time.time() < deadline:
        time.sleep(3.0)
        now, img, slot = diag_head(args.ip)
        if not now or slot == before_slot:
            continue
        if seen != now:
            seen = now
            print("booted  : %s (%.0f s), waiting for it to buy itself" % (now, time.time() - t0))
        if img == "valid":
            print("deployed: %s, image bought (%.0f s after the upload)" % (now, time.time() - t0))
            if now != args.expect:
                print("FAIL: expected %s" % args.expect)
                return 1
            return 0
    back, img, _ = diag_head(args.ip)
    print("FAIL: %s after %.0f s, img=%s -- the image never bought itself"
          % (back or "<no answer>", args.wait, img))
    return 1


if __name__ == "__main__":
    sys.exit(main())
