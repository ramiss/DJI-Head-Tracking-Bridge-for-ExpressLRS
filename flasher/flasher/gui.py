"""PySide6 GUI for the HT-Bridge flasher.

Thin window over flasher.engine. All network / serial work runs in a Worker
QThread so the UI stays responsive; the window only reads widget state, builds
a job closure, and renders log / progress signals.
"""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QSettings, Qt, QThread, Signal
from PySide6.QtGui import QIcon, QPixmap
from PySide6.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QComboBox, QFileDialog, QGroupBox, QHBoxLayout,
    QLabel, QLineEdit, QListWidget, QListWidgetItem, QPlainTextEdit, QProgressBar, QPushButton,
    QRadioButton, QStackedWidget, QVBoxLayout, QWidget,
)

from . import __version__, config, engine
from .engine import FlashError
from .resources import asset_path

CACHE_DIR = Path.home() / ".ht-bridge-flasher" / "cache"


class Worker(QThread):
    log = Signal(str)
    progress = Signal(float)        # 0..1, or -1 for "busy"
    done = Signal(bool, str)        # (ok, message)

    def __init__(self, job):
        super().__init__()
        self._job = job

    def run(self):
        try:
            self._job(self.log.emit, self.progress.emit)
            self.done.emit(True, "Flash complete: device(s) restarting into the new firmware.")
        except FlashError as e:
            self.done.emit(False, str(e))
        except Exception as e:  # last-resort guard so the thread never dies silently
            self.done.emit(False, f"Unexpected error: {e}")


class ReleaseLoader(QThread):
    loaded = Signal(list)
    failed = Signal(str)

    def __init__(self, include_prereleases: bool):
        super().__init__()
        self._include_prereleases = include_prereleases

    def run(self):
        try:
            self.loaded.emit(engine.list_releases(include_prereleases=self._include_prereleases))
        except FlashError as e:
            self.failed.emit(str(e))


class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(f"{config.PRODUCT} Flasher {__version__}")
        self.setMinimumWidth(760)
        icon = asset_path("icon.ico")
        if icon.exists():
            self.setWindowIcon(QIcon(str(icon)))
        self._settings = QSettings("HT-Bridge", "Flasher")
        self._releases: list[dict] = []
        self._worker: Worker | None = None
        self._rel_loader: ReleaseLoader | None = None
        self._build_ui()
        self.refresh_ports()
        self.refresh_releases()

    # ---- UI construction -------------------------------------------------------
    def _build_ui(self):
        outer = QHBoxLayout(self)

        left = QVBoxLayout()
        pix = QPixmap(str(asset_path("product.png")))
        if not pix.isNull():
            banner = QLabel()
            banner.setPixmap(pix.scaledToWidth(240, Qt.SmoothTransformation))
            banner.setAlignment(Qt.AlignHCenter)
            left.addWidget(banner)
        credit = QLabel(f"Developed by {config.DEVELOPER}")
        credit.setAlignment(Qt.AlignHCenter)
        left.addWidget(credit)
        link = QLabel(f'<a href="{config.PROJECT_URL}">{config.PROJECT_LINK_TEXT}</a>')
        link.setOpenExternalLinks(True)
        link.setAlignment(Qt.AlignHCenter)
        left.addWidget(link)
        left.addStretch()
        outer.addLayout(left, 0)

        root = QVBoxLayout()
        outer.addLayout(root, 1)
        root.addWidget(QLabel(f"<b>{config.PRODUCT} firmware flasher</b>"))

        # Board
        board_box = QGroupBox("Board")
        board_lay = QHBoxLayout(board_box)
        self.board_combo = QComboBox()
        for key, b in config.BOARDS.items():
            self.board_combo.addItem(b["name"], userData=key)
        saved = self._settings.value("board", config.DEFAULT_BOARD)
        i = self.board_combo.findData(saved)
        self.board_combo.setCurrentIndex(i if i >= 0 else 0)
        self.board_combo.currentIndexChanged.connect(
            lambda _i: self._settings.setValue("board", self.board_combo.currentData()))
        board_lay.addWidget(self.board_combo, 1)
        root.addWidget(board_box)

        # Source
        src_box = QGroupBox("Firmware source")
        src_lay = QHBoxLayout(src_box)
        self.rb_github = QRadioButton("Download from GitHub")
        self.rb_local = QRadioButton("Use local files")
        self.rb_github.setChecked(True)
        grp = QButtonGroup(self)
        grp.addButton(self.rb_github)
        grp.addButton(self.rb_local)
        src_lay.addWidget(self.rb_github)
        src_lay.addWidget(self.rb_local)
        src_lay.addStretch()
        root.addWidget(src_box)

        self.stack = QStackedWidget()
        self.stack.addWidget(self._build_github_panel())
        self.stack.addWidget(self._build_local_panel())
        root.addWidget(self.stack)
        self.rb_github.toggled.connect(lambda on: self.stack.setCurrentIndex(0 if on else 1))

        # Mode
        mode_box = QGroupBox("Flash mode")
        mode_lay = QVBoxLayout(mode_box)
        self.rb_update = QRadioButton("Update: firmware only (keeps bootloader, partition table and settings)")
        self.rb_recovery = QRadioButton("Recovery: full reflash (bootloader, partition table, firmware)")
        self.rb_update.setChecked(True)
        mgrp = QButtonGroup(self)
        mgrp.addButton(self.rb_update)
        mgrp.addButton(self.rb_recovery)
        mode_lay.addWidget(self.rb_update)
        mode_lay.addWidget(self.rb_recovery)
        self.cb_erase = QCheckBox("Also erase saved settings (back to defaults)")
        self.cb_erase.setContentsMargins(24, 0, 0, 0)
        mode_lay.addWidget(self.cb_erase)
        root.addWidget(mode_box)
        self.rb_update.toggled.connect(self._sync_mode)

        # Devices
        port_box = QGroupBox("Devices")
        port_lay = QVBoxLayout(port_box)
        head = QHBoxLayout()
        head.addWidget(QLabel("Check each device to flash (the board must be disarmed):"))
        head.addStretch()
        b = QPushButton("Refresh")
        b.clicked.connect(self.refresh_ports)
        head.addWidget(b)
        port_lay.addLayout(head)
        self.port_list = QListWidget()
        self.port_list.setMaximumHeight(110)
        port_lay.addWidget(self.port_list)
        self.cb_all_ports = QCheckBox("Show all serial ports")
        self.cb_all_ports.toggled.connect(self.refresh_ports)
        port_lay.addWidget(self.cb_all_ports)
        root.addWidget(port_box)

        self.btn_flash = QPushButton("Flash")
        self.btn_flash.setMinimumHeight(36)
        self.btn_flash.clicked.connect(self.start_flash)
        root.addWidget(self.btn_flash)

        self.progress = QProgressBar()
        self.progress.setRange(0, 100)
        root.addWidget(self.progress)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMinimumHeight(170)
        root.addWidget(self.log_view, 1)

        self._sync_mode()

    def _build_github_panel(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.addWidget(QLabel("Version:"))
        row = QHBoxLayout()
        self.release_combo = QComboBox()
        self.release_combo.setMinimumWidth(380)
        self.btn_refresh_rel = QPushButton("Refresh")
        self.btn_refresh_rel.clicked.connect(self.refresh_releases)
        row.addWidget(self.release_combo, 1)
        row.addWidget(self.btn_refresh_rel)
        lay.addLayout(row)
        self.cb_prerelease = QCheckBox("Include pre-releases (beta)")
        self.cb_prerelease.toggled.connect(self.refresh_releases)
        lay.addWidget(self.cb_prerelease)
        return w

    def _build_local_panel(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        row = QHBoxLayout()
        row.addWidget(QLabel("Fill from a PlatformIO build folder (.pio/build/<board>):"))
        row.addStretch()
        b = QPushButton("Browse folder…")
        b.clicked.connect(self._browse_build_dir)
        row.addWidget(b)
        lay.addLayout(row)
        off = config.OFFSETS
        self.row_fw = self._file_row(f"Firmware ({off['firmware']}):")
        self.row_bl = self._file_row(f"Bootloader ({off['bootloader']}):")
        self.row_pt = self._file_row(f"Partition table ({off['partitions']}):")
        for r in (self.row_fw, self.row_bl, self.row_pt):
            lay.addLayout(r["layout"])
        return w

    def _file_row(self, label: str) -> dict:
        lay = QHBoxLayout()
        lbl = QLabel(label)
        lbl.setMinimumWidth(170)
        edit = QLineEdit()
        btn = QPushButton("Browse…")

        def browse():
            path, _ = QFileDialog.getOpenFileName(self, "Select .bin", "", "Firmware images (*.bin);;All files (*)")
            if path:
                edit.setText(path)

        btn.clicked.connect(browse)
        lay.addWidget(lbl)
        lay.addWidget(edit, 1)
        lay.addWidget(btn)
        return {"layout": lay, "label": lbl, "edit": edit, "btn": btn}

    def _browse_build_dir(self):
        d = QFileDialog.getExistingDirectory(self, "Select the PlatformIO build folder (.pio/build/<board>)")
        if not d:
            return
        d = Path(d)
        for row, name in ((self.row_fw, "firmware.bin"), (self.row_bl, "bootloader.bin"),
                          (self.row_pt, "partitions.bin")):
            p = d / name
            row["edit"].setText(str(p) if p.is_file() else "")
        i = self.board_combo.findData(d.name)
        if i >= 0:  # folder named after the env: select that board
            self.board_combo.setCurrentIndex(i)
            self.log(f"Board set from the folder name: {self.board_combo.currentText()}")

    def _sync_mode(self):
        recovery = self.rb_recovery.isChecked()
        self.cb_erase.setEnabled(recovery)
        if not recovery:
            self.cb_erase.setChecked(False)
        for r in (self.row_bl, self.row_pt):
            for k in ("label", "edit", "btn"):
                r[k].setEnabled(recovery)

    # ---- Data refresh --------------------------------------------------------------
    def refresh_ports(self):
        self.port_list.clear()
        show_all = self.cb_all_ports.isChecked()
        ports = [p for p in engine.list_ports() if p[2] or show_all]
        if not ports:
            item = QListWidgetItem("(no devices found: plug the board in and click Refresh)")
            item.setFlags(Qt.NoItemFlags)
            self.port_list.addItem(item)
            return
        for device, desc, likely in ports:
            item = QListWidgetItem(f"{device}  {desc}")
            item.setData(Qt.UserRole, device)
            item.setFlags(Qt.ItemIsUserCheckable | Qt.ItemIsEnabled)
            item.setCheckState(Qt.Checked if likely and len(ports) == 1 else Qt.Unchecked)
            self.port_list.addItem(item)

    def selected_ports(self) -> list[str]:
        out = []
        for i in range(self.port_list.count()):
            item = self.port_list.item(i)
            if (item.flags() & Qt.ItemIsUserCheckable) and item.checkState() == Qt.Checked:
                out.append(item.data(Qt.UserRole))
        return out

    def refresh_releases(self):
        if self._rel_loader and self._rel_loader.isRunning():
            return
        self.btn_refresh_rel.setEnabled(False)
        self.release_combo.clear()
        self.release_combo.addItem("Loading versions…", userData=-1)
        self.log("Querying GitHub for releases…")
        self._rel_loader = ReleaseLoader(self.cb_prerelease.isChecked())
        self._rel_loader.loaded.connect(self._on_releases_loaded)
        self._rel_loader.failed.connect(self._on_releases_failed)
        self._rel_loader.start()

    def _on_releases_loaded(self, releases: list):
        self._releases = releases
        self.btn_refresh_rel.setEnabled(True)
        self.release_combo.clear()
        if not releases:
            self.release_combo.addItem("(no flashable releases yet: use local files)", userData=-1)
            self.log("No releases with a flash manifest found.")
            return
        for i, r in enumerate(releases):
            label = f"{config.PRODUCT} {r.get('tag_name', '?')}"
            if i == 0:
                label += " (latest)"
            if r.get("prerelease"):
                label += " (beta)"
            self.release_combo.addItem(label, userData=i)
        self.release_combo.setCurrentIndex(0)
        self.log(f"Found {len(releases)} release(s).")

    def _on_releases_failed(self, message: str):
        self._releases = []
        self.btn_refresh_rel.setEnabled(True)
        self.release_combo.clear()
        self.release_combo.addItem("(could not load releases)", userData=-1)
        self.log(f"[ERROR] {message}")

    # ---- Log / progress -------------------------------------------------------------
    def log(self, text: str):
        self.log_view.appendPlainText(text)
        sb = self.log_view.verticalScrollBar()
        sb.setValue(sb.maximum())

    def set_progress(self, frac: float):
        if frac < 0:
            self.progress.setRange(0, 0)
        else:
            self.progress.setRange(0, 100)
            self.progress.setValue(int(frac * 100))

    # ---- Flashing ---------------------------------------------------------------------
    def start_flash(self):
        if self._worker and self._worker.isRunning():
            return
        ports = self.selected_ports()
        if not ports:
            self.log("[ERROR] No device selected. Plug one in, click Refresh, and check it.")
            return
        mode = "recovery" if self.rb_recovery.isChecked() else "update"
        board = self.board_combo.currentData()
        try:
            images = self._github_images(board, mode) if self.rb_github.isChecked() \
                else self._local_images(mode)
        except FlashError as e:
            self.log(f"[ERROR] {e}")
            return
        erase = self.cb_erase.isChecked()

        def job(log, progress):
            pairs = images(log, progress)
            progress(-1)
            self._flash_each(board, ports, pairs, erase, log)

        self.log_view.clear()
        self.log(f"=== {config.BOARDS[board]['name']}: {mode}"
                 f"{' + erase settings' if erase else ''} on {', '.join(ports)} ===")
        self.btn_flash.setEnabled(False)
        self.set_progress(-1)
        self._worker = Worker(job)
        self._worker.log.connect(self.log)
        self._worker.progress.connect(self.set_progress)
        self._worker.done.connect(self._on_done)
        self._worker.start()

    def _on_done(self, ok: bool, message: str):
        self.set_progress(1.0 if ok else 0.0)
        self.log("")
        self.log(("SUCCESS: " if ok else "FAILED: ") + message)
        self.btn_flash.setEnabled(True)
        self.refresh_ports()

    @staticmethod
    def _flash_each(board, ports, pairs, erase, log):
        """Flash every selected port in turn; one failure doesn't stop the rest."""
        need_mb = config.BOARDS[board]["flash_mb"]
        pairs = list(pairs)
        if erase:
            nvs = engine.write_temp("nvs_blank.bin", b"\xff" * config.NVS_SIZE)
            pairs.append((hex(config.NVS_OFFSET), nvs))
        pairs.sort(key=lambda p: int(p[0], 16))
        failures = []
        for n, port in enumerate(ports, 1):
            log("")
            log(f"--- Device {n}/{len(ports)}: {port} ---")
            try:
                boot_port = engine.enter_bootloader(port, log)
                log("  Reading the flash size...")
                mb = engine.detect_flash_mb(boot_port, log)
                if mb is None:
                    log("  (could not read the flash size; continuing)")
                elif mb < need_mb:
                    raise FlashError(f"this chip has {mb} MB flash, the selected board needs {need_mb} MB. "
                                     "Check the Board selection.")
                else:
                    log(f"  {mb} MB flash: OK for this board.")
                engine.flash(boot_port, pairs, log)
                log(f"  {port}: done.")
            except FlashError as e:
                failures.append(port)
                log(f"  [ERROR] {port}: {e}")
        if failures:
            raise FlashError(f"{len(failures)} of {len(ports)} device(s) failed: {', '.join(failures)}")

    def _github_images(self, board: str, mode: str):
        idx = self.release_combo.currentData()
        if idx is None or idx < 0 or idx >= len(self._releases):
            raise FlashError("No release selected.")
        release = self._releases[idx]
        tag = release.get("tag_name", "release")
        assets = engine.assets_by_name(release)

        def images(log, progress):
            manifest = engine.get_manifest(release)
            bspec = manifest.get("boards", {}).get(board)
            if not bspec:
                raise FlashError(f"Release {tag} has no build for {config.BOARDS[board]['name']}.")
            keys = manifest.get("flash_modes", config.FLASH_MODES).get(mode)
            if not keys:
                raise FlashError(f"Release {tag} doesn't define a '{mode}' flash mode.")
            pairs = []
            for key in keys:
                if key == "otadata":
                    pairs.append((config.OFFSETS["otadata"], engine.write_temp("otadata.bin", engine.otadata_image())))
                    continue
                spec = bspec["assets"].get(key)
                if not spec or spec["name"] not in assets:
                    raise FlashError(f"Release {tag} is missing the {key} image for this board.")
                dest = CACHE_DIR / tag / spec["name"]
                if dest.exists() and dest.stat().st_size > 0:
                    log(f"Using cached {spec['name']}")
                else:
                    engine.download(assets[spec["name"]], dest, progress_cb=progress, log_cb=log)
                pairs.append((spec["offset"], dest))
            return pairs

        return images

    def _local_images(self, mode: str):
        rows = [("firmware", self.row_fw)]
        if mode == "recovery":
            rows += [("bootloader", self.row_bl), ("partitions", self.row_pt)]
        files = []
        for key, row in rows:
            path = row["edit"].text().strip().strip('"')
            if not path:
                raise FlashError("Please select all the files this mode needs.")
            p = Path(path)
            if not p.is_file():
                raise FlashError(f"File not found: {path}")
            files.append((config.OFFSETS[key], p))

        def images(log, progress):
            pairs = list(files) + [(config.OFFSETS["otadata"],
                                    engine.write_temp("otadata.bin", engine.otadata_image()))]
            log("Local files:")
            for off, p in sorted(pairs, key=lambda t: int(t[0], 16)):
                log(f"  {off}  {p.name}")
            return pairs

        return images


def main():
    app = QApplication([])
    win = MainWindow()
    win.show()
    return app.exec()
