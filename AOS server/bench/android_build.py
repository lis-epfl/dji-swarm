"""
Compile both Android apps for the pre-flight bench (preflight_bench.py --android)
================================================================================
Runs ``:app:compileDebugJavaWithJavac`` in lis-swarm-app (the drone-side app)
and rc-joystick/android (LIS_CONTROLLER). Opt-in because it is slow and the
first build of a checkout downloads the DJI SDK.

Toolchain: a project's own gradlew.bat when it has one, otherwise the Gradle
version its gradle-wrapper.properties names from ~/.gradle/wrapper/dists (no
gradlew is committed for lis-swarm-app). JAVA_HOME must be a JDK (javac); the
JRE on PATH is not enough, so Android Studio's bundled JBR is used when
JAVA_HOME is not a JDK. A missing toolchain is a SKIP, not a FAIL.
"""

import glob
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from bench.common import CREATE_NO_WINDOW, REPO, SKIP, Report  # noqa: E402

PROJECTS = [("lis-swarm-app", os.path.join(REPO, "lis-swarm-app")),
            ("rc-joystick", os.path.join(REPO, "rc-joystick", "android"))]
TASK = ":app:compileDebugJavaWithJavac"


def find_jdk():
    cands = [os.environ.get("JAVA_HOME") or "",
             r"C:\Program Files\Android\Android Studio\jbr",
             r"C:\Program Files\Android\Android Studio\jre"]
    for c in cands:
        if c and os.path.isfile(os.path.join(c, "bin", "javac.exe")):
            return c
    return None


def find_gradle(project):
    own = os.path.join(project, "gradlew.bat")
    if os.path.isfile(own):
        return own
    props = os.path.join(project, "gradle", "wrapper",
                         "gradle-wrapper.properties")
    try:
        with open(props, encoding="utf-8") as f:
            m = re.search(r"gradle-([\d.]+)-(?:bin|all)\.zip", f.read())
    except OSError:
        m = None
    if not m:
        return None
    ver = m.group(1)
    hits = glob.glob(os.path.join(os.path.expanduser("~"), ".gradle", "wrapper",
                                  "dists", "gradle-%s-*" % ver, "*",
                                  "gradle-%s" % ver, "bin", "gradle.bat"))
    return hits[0] if hits else None


def main():
    rep = Report("android")
    jdk = find_jdk()
    if not jdk:
        print("RESULT: no JDK found (JAVA_HOME or Android Studio's jbr); the "
              "Android apps were not compiled")
        return SKIP
    env = dict(os.environ, JAVA_HOME=jdk)
    built = 0
    for name, path in PROJECTS:
        rep.phase(name)
        gradle = find_gradle(path)
        if not gradle:
            rep.warn("%s: no gradlew.bat and no matching Gradle in "
                     "~/.gradle/wrapper/dists" % name)
            continue
        print("$ %s %s (JAVA_HOME=%s)" % (gradle, TASK, jdk), flush=True)
        r = subprocess.run([gradle, "--no-daemon", "--console=plain", TASK],
                           cwd=path, env=env, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, timeout=1500,
                           creationflags=CREATE_NO_WINDOW)
        out = r.stdout.decode("utf-8", "replace")
        sys.stdout.write(out[-4000:])
        errs = [l for l in out.splitlines() if ": error:" in l]
        if rep.check(r.returncode == 0, "%s does not compile: %s"
                     % (name, (errs[0] if errs else out.strip()
                               .splitlines()[-1] if out.strip() else "?")[:200])):
            built += 1
    return rep.finish("%d Android app(s) compile" % built)


if __name__ == "__main__":
    sys.exit(main())
