"""仅收集便携窗口需要的 Jammy 用户态库，显示驱动、glibc 由目标桌面提供。"""
from __future__ import annotations

import shutil
import sys
from pathlib import Path

# 在固定的 Ubuntu 22.04 构建机按 SONAME 取库，避免打入现场 SDK、编译器或整套系统库。
PACKAGES = {
    "libasound2": "libasound.so.2",
    "libatomic1": "libatomic.so.1",
    "libnspr4": "libnspr4.so libplc4.so libplds4.so",
    "libnss3": "libnss3.so libnssutil3.so libsmime3.so libssl3.so libfreebl3.so libfreeblpriv3.so",
    "libxkbfile1": "libxkbfile.so.1",
    "libxkbcommon-x11-0": "libxkbcommon-x11.so.0",
    "libxcb-cursor0": "libxcb-cursor.so.0",
    "libxcb-icccm4": "libxcb-icccm.so.4",
    "libxcb-image0": "libxcb-image.so.0",
    "libxcb-keysyms1": "libxcb-keysyms.so.1",
    "libxcb-render-util0": "libxcb-render-util.so.0",
    "libxcb-shape0": "libxcb-shape.so.0",
    "libxcb-util1": "libxcb-util.so.1",
    "libxcb-xkb1": "libxcb-xkb.so.1",
}


def stage(prefix: Path, dest: Path) -> None:
    """prefix 为 /usr 或构建机离线解包的同构目录。"""
    source = prefix / "lib/x86_64-linux-gnu"
    out = dest / "lib"
    out.mkdir()
    for package, names in PACKAGES.items():
        for name in names.split():
            shutil.copy2(source / name, out / name)
        notice = prefix / "share/doc" / package / "copyright"
        if notice.is_symlink() or notice.parent.is_symlink():
            notice = notice.parent.resolve() / notice.name
            if not notice.exists() and prefix != Path("/usr"):
                notice = Path("/usr/share/doc") / notice.parent.name / notice.name
        folder = dest / "share/doc" / package
        folder.mkdir(parents=True)
        shutil.copy2(notice, folder / "copyright")
    # NSS 在运行期加载其数据库和密钥模块。
    for name in ("libsoftokn3.so", "libnssdbm3.so", "libnssckbi.so",
                 "libsoftokn3.chk", "libnssdbm3.chk", "libfreebl3.chk", "libfreeblpriv3.chk"):
        shutil.copy2(source / "nss" / name, out / name)


if __name__ == "__main__":
    stage(Path(sys.argv[1]), Path(sys.argv[2]))
