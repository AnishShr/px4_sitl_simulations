#!/usr/bin/env python3
"""Prepares the VIO container's workspace sources, as setup.yaml says: for each source, initialises its git submodule
(OpenVINS, SuperVINS, LET-NET2 at their pinned commits), applies vio_bringup's patches in order and copies the files.

  python3 setup_workspace.py --config setup.yaml [--dry-run]

Run it on the host as your user (not in the container, whose files would belong to root), once after cloning and
again after a pull that changes a patch. A submodule it has patched carries .vio_humble_patched (the patches and files
applied, with their sha256) and is then left as it is; a submodule with other local changes is refused, with the
command that resets it. Then build the workspace in the container (README.md, "VIO container").

--dry-run prints what it would do and changes nothing. Python 3, PyYAML.
"""
import argparse
import hashlib
import os
import subprocess
import sys

import yaml

STAMP = ".vio_humble_patched"  # in a patched submodule: what was applied


def sha256(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def log(msg):
    print("\033[1;36m[setup]\033[0m " + msg, flush=True)


def fail(msg):
    print("\033[1;31m[setup] " + msg + "\033[0m", file=sys.stderr, flush=True)
    sys.exit(1)


class Setup(object):
    def __init__(self, config, dry_run):
        self.config = os.path.abspath(config)
        self.root = os.path.dirname(self.config)
        with open(self.config) as f:
            self.cfg = yaml.safe_load(f)
        self.dry = dry_run

    def path(self, rel):
        return os.path.join(self.root, rel)

    def run(self, cmd):
        log(("would run: " if self.dry else "") + " ".join(cmd))
        if not self.dry:
            if subprocess.call(cmd) != 0:
                fail("failed: " + " ".join(cmd))

    def sources(self):
        if not isinstance(self.cfg, dict) or not isinstance(self.cfg.get("sources"), list):
            fail("%s: sources (a list) missing" % self.config)
        for s in self.cfg["sources"]:
            for key in ("path", "patches", "files"):
                if not isinstance(s, dict) or key not in s:
                    fail("%s: a source has no %s" % (self.config, key))
            for p in s["patches"] + list(s["files"]):
                if not os.path.isfile(self.path(p)):
                    fail("%s: %s not found" % (self.config, p))
            dest = self.path(s["path"])
            self.run(["git", "-C", self.root, "submodule", "update", "--init", s["path"]])
            if not s["patches"] and not s["files"]:
                continue
            stamp = os.path.join(dest, STAMP)
            applied = "".join("%s %s\n" % (p, sha256(self.path(p))) for p in s["patches"]) + "".join(
                "%s %s -> %s\n" % (sha256(self.path(h)), h, t) for h, t in sorted(s["files"].items()))
            reset = "git -C %s reset --hard && git -C %s clean -fdx" % (dest, dest)
            if os.path.isfile(stamp):
                with open(stamp) as f:
                    if f.read() == applied:
                        log("%s: patched already" % s["path"])
                        continue
                fail("%s was patched with other patches or other versions of them (%s): reset it (%s), then run "
                     "this again" % (s["path"], STAMP, reset))
            if not self.dry:
                dirty = subprocess.run(["git", "-C", dest, "status", "--porcelain"], stdout=subprocess.PIPE,
                                       universal_newlines=True).stdout.strip()
                if dirty:
                    fail("%s has local changes and no %s: reset it (%s), then run this again"
                         % (s["path"], STAMP, reset))
            for patch in s["patches"]:
                self.run(["git", "-C", dest, "apply", "--whitespace=nowarn", self.path(patch)])
            for here, there in sorted(s["files"].items()):
                target = os.path.join(dest, there)
                self.run(["mkdir", "-p", os.path.dirname(target)])
                self.run(["cp", self.path(here), target])
            if not self.dry:
                with open(stamp, "w") as f:
                    f.write(applied)
            log("%s: %d patches applied, %d files copied" % (s["path"], len(s["patches"]), len(s["files"])))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True, help="setup.yaml")
    ap.add_argument("--dry-run", action="store_true", help="print what would be done, change nothing")
    a = ap.parse_args()
    Setup(a.config, a.dry_run).sources()
    log("done" + (" (dry run)" if a.dry_run else ""))


if __name__ == "__main__":
    main()
