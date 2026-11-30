"""
gui.py — PyQtGraph radar display and main loop.

RadarGUI class encapsulates the entire display: range-Doppler heatmap,
detection/track markers, info panel, parameter controls, and the
frame update loop.
"""

import json
import time
import numpy as np

import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore, QtGui
from pyqtgraph.parametertree import Parameter, ParameterTree

from lib.hardware import get_radar_data, apply_chirp_config, cleanup as hw_cleanup
from lib.pipeline import process_frame

MAX_TRAILS = 30


class RadarGUI:
    """Real-time radar display with PyQtGraph."""

    _MAP_FOV_DEFAULT_DEG = 30.0

    @staticmethod
    def _range_az_to_xy(range_m, az_deg):
        """Project polar radar coordinates to forward XY map coordinates."""
        az = np.deg2rad(float(az_deg))
        r = float(range_m)
        x = r * np.sin(az)
        y = r * np.cos(az)
        return x, y

    def _reset_current_view(self):
        """Reset zoom for the currently selected tab."""
        if self.view_tabs.currentIndex() == 0:
            self.plot_w.autoRange()
        else:
            self._update_radar_view_window()

    def _update_radar_view_window(self):
        """Set radar map view window using configurable azimuth FOV for lateral visibility."""
        max_r = float(self.cfg.max_range)
        fov_deg = self._MAP_FOV_DEFAULT_DEG
        try:
            fov_deg = float(self.params.child('map_fov_deg').value())
        except Exception:
            pass
        fov_deg = min(90.0, max(5.0, fov_deg))
        x_span = max(0.5, max_r * np.sin(np.deg2rad(fov_deg)))
        self.radar_plot.setXRange(-x_span, x_span, padding=0)
        self.radar_plot.setYRange(0, max_r, padding=0)

    def _draw_radar_screen_grid(self):
        """Draw static 180-degree radar screen guides (rings + spokes)."""
        for item in self._radar_grid_items:
            self.radar_plot.removeItem(item)
        self._radar_grid_items.clear()

        for label in self._radar_ring_labels:
            self.radar_plot.removeItem(label)
        self._radar_ring_labels.clear()

        max_r = float(self.cfg.max_range)
        if max_r <= 0:
            return

        ring_pen = pg.mkPen(120, 150, 170, 80, width=1)
        spoke_pen = pg.mkPen(120, 150, 170, 60, width=1)

        angles = np.linspace(-90.0, 90.0, 181)
        ang_rad = np.deg2rad(angles)
        ring_count = 4
        for i in range(1, ring_count + 1):
            rr = max_r * i / ring_count
            x = rr * np.sin(ang_rad)
            y = rr * np.cos(ang_rad)
            ring = pg.PlotDataItem(x=x, y=y, pen=ring_pen)
            self.radar_plot.addItem(ring)
            self._radar_grid_items.append(ring)

            lbl = pg.TextItem(text=f"{rr:.0f}m", color=(150, 180, 210), anchor=(1, 0.5))
            lbl.setFont(QtGui.QFont('Consolas', 8))
            lbl.setPos(0.0, rr)
            self.radar_plot.addItem(lbl)
            self._radar_ring_labels.append(lbl)

        for deg in (-60, -30, 0, 30, 60):
            ar = np.deg2rad(deg)
            sx = max_r * np.sin(ar)
            sy = max_r * np.cos(ar)
            spoke = pg.PlotDataItem(x=[0.0, sx], y=[0.0, sy], pen=spoke_pen)
            self.radar_plot.addItem(spoke)
            self._radar_grid_items.append(spoke)

            albl = pg.TextItem(text=f"{deg:+d}", color=(130, 160, 190), anchor=(0.5, 0.5))
            albl.setFont(QtGui.QFont('Consolas', 8))
            albl.setPos(sx * 1.03, sy * 1.03)
            self.radar_plot.addItem(albl)
            self._radar_ring_labels.append(albl)

    def _smooth_radar_detections(self, points_xy, alpha=0.45, match_dist_m=1.2, max_age=3):
        """Apply short-memory nearest-neighbor EMA smoothing to detection dots."""
        for mem in self._radar_det_memory:
            mem['age'] += 1

        smoothed = []
        used = set()
        md2 = float(match_dist_m) * float(match_dist_m)

        for x, y in points_xy:
            best_idx = None
            best_d2 = None
            for idx, mem in enumerate(self._radar_det_memory):
                if idx in used:
                    continue
                dx = x - mem['x']
                dy = y - mem['y']
                d2 = dx * dx + dy * dy
                if d2 <= md2 and (best_d2 is None or d2 < best_d2):
                    best_idx = idx
                    best_d2 = d2

            if best_idx is None:
                self._radar_det_memory.append({'x': x, 'y': y, 'age': 0})
                smoothed.append((x, y))
            else:
                mem = self._radar_det_memory[best_idx]
                sx = (1.0 - alpha) * mem['x'] + alpha * x
                sy = (1.0 - alpha) * mem['y'] + alpha * y
                mem['x'] = sx
                mem['y'] = sy
                mem['age'] = 0
                used.add(best_idx)
                smoothed.append((sx, sy))

        self._radar_det_memory = [m for m in self._radar_det_memory if m['age'] <= max_age]
        return smoothed

    def _is_plausible_detection(self, det, min_conf):
        """Reject detections that violate simple physical constraints."""
        try:
            range_m = float(det.get('range_m', np.nan))
            vel_mps = float(det.get('velocity_mps', np.nan))
            az_deg = float(det.get('angle_deg', np.nan))
            conf = float(det.get('angle_confidence', 1.0))
        except Exception:
            return False

        if not (np.isfinite(range_m) and np.isfinite(vel_mps) and np.isfinite(az_deg) and np.isfinite(conf)):
            return False

        if range_m < float(self.cfg.min_range) or range_m > float(self.cfg.max_range) * 1.05:
            return False

        vmax = float(self.cfg.axes.get('max_velocity', 0.0) or 0.0)
        if vmax > 0 and abs(vel_mps) > vmax * 1.2:
            return False

        if abs(az_deg) > 89.0:
            return False

        if conf < float(min_conf):
            return False

        return True

    def _is_plausible_track(self, trk, max_coast_frames):
        """Reject tracks that are stale or physically inconsistent for map display."""
        try:
            range_m = float(trk.state[0])
            vel_mps = float(trk.state[1])
            az_deg = float(trk.state[2])
            misses = int(getattr(trk, 'misses', 0))
        except Exception:
            return False

        if not (np.isfinite(range_m) and np.isfinite(vel_mps) and np.isfinite(az_deg)):
            return False

        if misses > int(max_coast_frames):
            return False

        if range_m < max(0.0, float(self.cfg.min_range) - 0.5) or range_m > float(self.cfg.max_range) * 1.15:
            return False

        vmax = float(self.cfg.axes.get('max_velocity', 0.0) or 0.0)
        if vmax > 0 and abs(vel_mps) > vmax * 1.25:
            return False

        if abs(az_deg) > 89.0:
            return False

        return True

    def __init__(self, cfg, hw):
        self.cfg = cfg
        self.hw = hw

        # ── Window ──
        self.app = pg.mkQApp("Range-Doppler Radar")

        self.win = QtWidgets.QMainWindow()
        self.win.setWindowTitle("Range-Doppler Radar")
        self.win.resize(1400, 800)
        self.win.setStyleSheet("""
            QMainWindow { background-color: #0d1117; }
            QLabel { color: #c9d1d9; }
            QTreeView { background-color: #161b22; color: #c9d1d9; border: 1px solid #30363d; }
            QHeaderView::section { background-color: #21262d; color: #c9d1d9; border: 1px solid #30363d; }
            QDoubleSpinBox, QSpinBox { background-color: #21262d; color: #f0f6fc; border: 1px solid #30363d; }
            QCheckBox { color: #c9d1d9; }
            QStatusBar { color: #8b949e; border-top: 1px solid #30363d; }
        """)

        central = QtWidgets.QWidget()
        self.win.setCentralWidget(central)
        main_layout = QtWidgets.QHBoxLayout(central)
        main_layout.setContentsMargins(4, 4, 4, 4)
        main_layout.setSpacing(6)

        # ── Main view tabs (Range-Doppler + Radar screen) ──
        self.view_tabs = QtWidgets.QTabWidget()
        self.view_tabs.setStyleSheet("""
            QTabWidget::pane { border: 1px solid #30363d; }
            QTabBar::tab { background: #21262d; color: #c9d1d9; padding: 6px 10px; }
            QTabBar::tab:selected { background: #30363d; color: #f0f6fc; }
        """)

        rd_tab = QtWidgets.QWidget()
        rd_layout = QtWidgets.QVBoxLayout(rd_tab)
        rd_layout.setContentsMargins(0, 0, 0, 0)
        rd_layout.setSpacing(0)

        self.plot_w = pg.PlotWidget()
        self.plot_w.setLabel('bottom', 'Velocity', units='m/s')
        self.plot_w.setLabel('left', 'Range', units='m')
        self.plot_w.showGrid(x=True, y=True, alpha=0.15)
        self.plot_w.setXRange(-10, 10, padding=0)
        self.plot_w.setYRange(0, cfg.max_range, padding=0)

        # Heatmap image
        self.rd_img = pg.ImageItem()
        try:
            _cmap = pg.colormap.get('inferno')
        except Exception:
            _cmap = pg.colormap.get('CET-L8')
        self.rd_img.setLookupTable(_cmap.getLookupTable(nPts=256))
        self.rd_img.setLevels([0, cfg.display_range_db])
        self._update_image_transform()
        self.plot_w.addItem(self.rd_img)

        # Persist: historical detections (same shape, dimmed)
        self.hist_det_plot = pg.ScatterPlotItem(
            symbol='star', size=18,
            pen=pg.mkPen(255, 255, 255, 60, width=1.5),
            brush=pg.mkBrush(255, 50, 30, 60),
        )
        self.plot_w.addItem(self.hist_det_plot)

        # Persist: stale/dead track markers (same size, dimmed)
        self.stale_trk_plot = pg.ScatterPlotItem(
            symbol='o', size=14,
            pen=pg.mkPen(0, 200, 255, 80, width=2),
            brush=pg.mkBrush(0, 0, 0, 0),
        )
        self.plot_w.addItem(self.stale_trk_plot)

        # Trail lines (pre-allocated pool)
        _trail_pen = pg.mkPen(color=(0, 200, 255, 100), width=1.5)
        self.trail_lines = []
        for _ in range(MAX_TRAILS):
            _line = pg.PlotDataItem(pen=_trail_pen)
            self.plot_w.addItem(_line)
            self.trail_lines.append(_line)

        # Tentative track markers (small yellow diamonds)
        self.tent_trk_plot = pg.ScatterPlotItem(
            symbol='d', size=10,
            pen=pg.mkPen(255, 200, 50, width=1.5),
            brush=pg.mkBrush(255, 200, 50, 60),
        )
        self.plot_w.addItem(self.tent_trk_plot)

        # CFAR detection markers (bright stars)
        self.det_plot = pg.ScatterPlotItem(
            symbol='star', size=18,
            pen=pg.mkPen('w', width=1.5),
            brush=pg.mkBrush(255, 50, 30),
            name='Detections',
        )
        self.plot_w.addItem(self.det_plot)

        # Track markers (cyan open circles)
        self.trk_plot = pg.ScatterPlotItem(
            symbol='o', size=14,
            pen=pg.mkPen(0, 200, 255, width=2),
            brush=pg.mkBrush(0, 0, 0, 0),
            name='Tracks',
        )
        self.plot_w.addItem(self.trk_plot)

        # Detection labels on map (pool of 15, matching det table limit)
        self.det_labels = []
        for _ in range(15):
            label = pg.TextItem(color=(255, 100, 80), anchor=(0, 1))
            label.setFont(QtGui.QFont('Consolas', 9))
            label.setVisible(False)
            self.plot_w.addItem(label)
            self.det_labels.append(label)

        # Track ID labels on map (pool of 20, matching max_tracks)
        self.trk_labels = []
        for _ in range(20):
            label = pg.TextItem(color=(0, 200, 255), anchor=(0, 1))
            label.setFont(QtGui.QFont('Consolas', 9))
            label.setVisible(False)
            self.plot_w.addItem(label)
            self.trk_labels.append(label)

        self.plot_w.addLegend(offset=(10, 10))
        rd_layout.addWidget(self.plot_w)

        radar_tab = QtWidgets.QWidget()
        radar_layout = QtWidgets.QVBoxLayout(radar_tab)
        radar_layout.setContentsMargins(0, 0, 0, 0)
        radar_layout.setSpacing(0)

        self.radar_plot = pg.PlotWidget()
        self.radar_plot.setLabel('bottom', 'Lateral Position', units='m')
        self.radar_plot.setLabel('left', 'Forward Position', units='m')
        self.radar_plot.showGrid(x=True, y=True, alpha=0.12)
        init_x_span = max(0.5, float(cfg.max_range) * np.sin(np.deg2rad(self._MAP_FOV_DEFAULT_DEG)))
        self.radar_plot.setXRange(-init_x_span, init_x_span, padding=0)
        self.radar_plot.setYRange(0, cfg.max_range, padding=0)
        self.radar_plot.getViewBox().setAspectLocked(True, ratio=1)
        radar_layout.addWidget(self.radar_plot)

        self._radar_grid_items = []
        self._radar_ring_labels = []
        self._draw_radar_screen_grid()

        self.radar_hist_det_plot = pg.ScatterPlotItem(
            symbol='star', size=14,
            pen=pg.mkPen(255, 255, 255, 60, width=1.2),
            brush=pg.mkBrush(255, 50, 30, 70),
        )
        self.radar_plot.addItem(self.radar_hist_det_plot)

        self.radar_stale_trk_plot = pg.ScatterPlotItem(
            symbol='o', size=12,
            pen=pg.mkPen(0, 200, 255, 80, width=2),
            brush=pg.mkBrush(0, 0, 0, 0),
        )
        self.radar_plot.addItem(self.radar_stale_trk_plot)

        self.radar_tent_trk_plot = pg.ScatterPlotItem(
            symbol='d', size=9,
            pen=pg.mkPen(255, 200, 50, width=1.5),
            brush=pg.mkBrush(255, 200, 50, 60),
        )
        self.radar_plot.addItem(self.radar_tent_trk_plot)

        self.radar_det_plot = pg.ScatterPlotItem(
            symbol='star', size=14,
            pen=pg.mkPen('w', width=1.2),
            brush=pg.mkBrush(255, 50, 30),
            name='Detections',
        )
        self.radar_plot.addItem(self.radar_det_plot)

        self.radar_trk_plot = pg.ScatterPlotItem(
            symbol='o', size=12,
            pen=pg.mkPen(0, 200, 255, width=2),
            brush=pg.mkBrush(0, 0, 0, 0),
            name='Tracks',
        )
        self.radar_plot.addItem(self.radar_trk_plot)

        self.radar_trail_lines = []
        _radar_trail_pen = pg.mkPen(color=(0, 200, 255, 100), width=1.2)
        for _ in range(MAX_TRAILS):
            _line = pg.PlotDataItem(pen=_radar_trail_pen)
            self.radar_plot.addItem(_line)
            self.radar_trail_lines.append(_line)

        self.radar_trk_labels = []
        for _ in range(20):
            label = pg.TextItem(color=(0, 200, 255), anchor=(0.5, 1.0))
            label.setFont(QtGui.QFont('Consolas', 9))
            label.setVisible(False)
            self.radar_plot.addItem(label)
            self.radar_trk_labels.append(label)

        self.radar_plot.addLegend(offset=(10, 10))

        self.view_tabs.addTab(rd_tab, "Range-Doppler")
        self.view_tabs.addTab(radar_tab, "Radar Screen")
        main_layout.addWidget(self.view_tabs, stretch=3)

        # ── Right panel: info + controls ──
        right_panel = QtWidgets.QWidget()
        right_layout = QtWidgets.QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(6)

        self.info_label = QtWidgets.QLabel("")
        self.info_label.setFont(QtGui.QFont('Consolas', 11))
        self.info_label.setWordWrap(False)
        self.info_label.setMinimumWidth(300)
        self.info_label.setStyleSheet(
            "padding: 10px; background: #161b22; border: 1px solid #30363d; border-radius: 4px;"
        )
        try:
            self.info_label.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
        except AttributeError:
            self.info_label.setAlignment(
                QtCore.Qt.AlignmentFlag.AlignTop | QtCore.Qt.AlignmentFlag.AlignLeft
            )
        right_layout.addWidget(self.info_label, stretch=1)

        # Parameter controls
        self.params = Parameter.create(name='Controls', type='group', children=[
            {'name': 'max_range', 'title': 'Range (m)', 'type': 'list',
             'limits': [20, 50, 100], 'value': int(cfg.max_range)},
            {'name': 'rx_gain', 'title': 'Rx Gain (dB)', 'type': 'int',
             'value': int(cfg.rx_gain), 'limits': (0, 70), 'step': 5},
            {'name': 'chirps', 'title': 'Chirps', 'type': 'list',
             'limits': [64, 128, 256, 512], 'value': cfg.num_chirps},
            {'name': 'mti_mode', 'title': 'MTI Mode', 'type': 'list',
             'limits': ['off', 'highpass', '2pulse', '3pulse'], 'value': cfg.mti_mode},
            {'name': 'zero_notch', 'title': 'Zero Dopp Notch', 'type': 'list',
             'limits': [0, 1, 3, 5], 'value': int(getattr(cfg, 'zero_doppler_notch_bins', 1))},
            {'name': 'cfar_bias', 'title': 'CFAR Bias (dB)', 'type': 'float',
             'value': cfg.cfar_bias_db, 'limits': (5, 30), 'step': 0.5},
            {'name': 'min_cluster', 'title': 'Min Cluster', 'type': 'int',
             'value': cfg.cfar_min_cluster, 'limits': (1, 50), 'step': 1},
            {'name': 'min_range', 'title': 'Min Range (m)', 'type': 'float',
             'value': cfg.min_range, 'limits': (0, 10), 'step': 0.5},
            {'name': 'persist', 'title': 'Persist', 'type': 'bool', 'value': True},
            {'name': 'heatmap', 'title': 'Heatmap', 'type': 'bool', 'value': True},
            {'name': 'display_db', 'title': 'Display Range (dB)', 'type': 'float',
             'value': cfg.display_range_db, 'limits': (5, 60), 'step': 1},
              {'name': 'map_raw', 'title': 'Map Raw Dets', 'type': 'bool', 'value': False},
              {'name': 'map_conf', 'title': 'Map Min Conf', 'type': 'float',
               'value': 0.35, 'limits': (0.0, 1.0), 'step': 0.05},
              {'name': 'map_smooth', 'title': 'Map Smooth', 'type': 'bool', 'value': True},
              {'name': 'map_coast', 'title': 'Map Coast Frames', 'type': 'int',
               'value': 1, 'limits': (0, 5), 'step': 1},
            {'name': 'map_fov_deg', 'title': 'Map FOV (deg)', 'type': 'list',
             'limits': [10, 15, 20, 30, 45, 60, 90], 'value': int(self._MAP_FOV_DEFAULT_DEG)},
        ])
        self.params.child('heatmap').sigValueChanged.connect(
            lambda _, v: self.params.child('display_db').show(v))
        ptree = ParameterTree(showHeader=False)
        ptree.setParameters(self.params)
        ptree.setMaximumHeight(290)
        right_layout.addWidget(ptree)

        main_layout.addWidget(right_panel, stretch=1)

        # Status bar
        self.status_bar = self.win.statusBar()
        self._status_perf_state = None
        self._status_styles = {
            'ok': "color: #8b949e;",
            'warn': "color: rgb(255, 200, 50);",
            'over': "color: rgb(255, 50, 30);",
        }
        self.status_bar.setStyleSheet(self._status_styles['ok'])

        # ── Persist state ──
        self._trail_cache = {}
        self._persist_dets = []
        self._persist_tracks = {}
        self._hist_style_cache = {}
        self._trail_style_cache = {}
        self._trail_active_pen = pg.mkPen(color=(0, 200, 255, 150), width=2.5)
        self._radar_det_memory = []

        # ── Keyboard shortcuts ──
        QtWidgets.QShortcut(QtGui.QKeySequence('P'), self.win,
            lambda: self.params.child('persist').setValue(
                not self.params.child('persist').value()))
        QtWidgets.QShortcut(QtGui.QKeySequence('R'), self.win,
            self._reset_current_view)
        QtWidgets.QShortcut(QtGui.QKeySequence('H'), self.win,
            lambda: self.params.child('heatmap').setValue(
                not self.params.child('heatmap').value()))

        # ── Frame state ──
        self.frame_count = 0
        self.t_start = time.time()
        self._last_frame_start = None
        self._fps_inst = 0.0
        self._fps_ema = 0.0
        self._ema_alpha = 0.2
        self._perf = {
            'capture_ms': 0.0,
            'process_ms': 0.0,
            'log_ms': 0.0,
            'ui_ms': 0.0,
            'total_ms': 0.0,
        }
        self.all_data = []
        self.det_log = open(cfg.det_log_path, 'w')
        self.trk_log = open(cfg.trk_log_path, 'w')
        print(f"Logging to {cfg.det_log_path}, {cfg.trk_log_path}")
        print("CTRL+C to stop | P = persist | H = heatmap | R = reset view")

    @staticmethod
    def _age_color(age_s):
        """Color by age: <10s red, <60s yellow, >=60s grey."""
        if age_s < 10:
            return (255, 50, 30)
        elif age_s < 60:
            return (255, 200, 50)
        else:
            return (140, 140, 140)

    def _update_image_transform(self):
        """Recompute the image transform from current config axes."""
        cfg = self.cfg
        n_doppler = max(1, len(cfg.axes.get('velocity_axis', [])))
        n_range = max(1, len(cfg.range_crop_idx))
        vel_min = -cfg.axes['max_velocity']
        vel_span = 2 * cfg.axes['max_velocity']
        rng_min = float(cfg.range_axis_cropped.min()) if len(cfg.range_axis_cropped) > 0 else 0
        rng_span = (float(cfg.range_axis_cropped.max() - cfg.range_axis_cropped.min())
                    if len(cfg.range_axis_cropped) > 1 else 1)
        tr = QtGui.QTransform()
        tr.translate(vel_min, rng_min)
        tr.scale(vel_span / n_doppler, rng_span / n_range)
        self.rd_img.setTransform(tr)

    def update(self):
        """Main loop body — called by QTimer each frame."""
        cfg = self.cfg
        hw = self.hw
        frame_t0 = time.perf_counter()

        if self._last_frame_start is not None:
            dt = frame_t0 - self._last_frame_start
            if dt > 0:
                self._fps_inst = 1.0 / dt
                if self._fps_ema <= 0:
                    self._fps_ema = self._fps_inst
                else:
                    a = self._ema_alpha
                    self._fps_ema = (1.0 - a) * self._fps_ema + a * self._fps_inst
        self._last_frame_start = frame_t0

        try:
            # Read runtime parameters from controls
            new_chirps = int(self.params.child('chirps').value())
            axes_changed = apply_chirp_config(cfg, hw, new_chirps)
            if axes_changed:
                self._update_image_transform()
                self._trail_cache.clear()
                self._persist_tracks.clear()
                self._radar_det_memory.clear()
                self.trk_plot.setData([], [])
                self.tent_trk_plot.setData([], [])
                self.radar_trk_plot.setData([], [])
                self.radar_tent_trk_plot.setData([], [])

            # Range preset
            new_range = int(self.params.child('max_range').value())
            if new_range != int(cfg.max_range):
                cfg.max_range = float(new_range)
                cfg.update_range_crop()
                self._update_image_transform()
                self.plot_w.setYRange(0, cfg.max_range, padding=0)
                self._update_radar_view_window()
                self._draw_radar_screen_grid()
                self._radar_det_memory.clear()

            # Rx gain (live hardware update)
            new_rx_gain = int(self.params.child('rx_gain').value())
            if new_rx_gain != int(cfg.rx_gain):
                cfg.rx_gain = new_rx_gain
                ccal0, ccal1 = getattr(hw, 'channel_cal', (0.0, 0.0))
                hw.sdr.rx_hardwaregain_chan0 = int(cfg.rx_gain + ccal0)
                hw.sdr.rx_hardwaregain_chan1 = int(cfg.rx_gain + ccal1)

            cfg.cfar_bias_db = self.params.child('cfar_bias').value()
            cfg.cfar_min_cluster = int(self.params.child('min_cluster').value())
            cfg.min_range = self.params.child('min_range').value()
            cfg.mti_mode = str(self.params.child('mti_mode').value())
            cfg.zero_doppler_notch_bins = int(self.params.child('zero_notch').value())
            new_db = self.params.child('display_db').value()
            persist = self.params.child('persist').value()
            map_show_raw = bool(self.params.child('map_raw').value())
            map_min_conf = float(self.params.child('map_conf').value())
            map_smooth = bool(self.params.child('map_smooth').value())
            map_coast = int(self.params.child('map_coast').value())
            self._update_radar_view_window()

            if new_db != cfg.display_range_db:
                cfg.display_range_db = new_db
                self.rd_img.setLevels([0, cfg.display_range_db])

            # Capture + process
            cap_t0 = time.perf_counter()
            chan0, chan1 = get_radar_data(hw)
            cap_t1 = time.perf_counter()
            self._perf['capture_ms'] = (cap_t1 - cap_t0) * 1000.0

            if cfg.save_data:
                self.all_data.append((chan0.copy(), chan1.copy()))

            proc_t0 = time.perf_counter()
            rd_display, targets, tracks, diag = process_frame(chan0, chan1, cfg, hw)
            proc_t1 = time.perf_counter()
            self._perf['process_ms'] = (proc_t1 - proc_t0) * 1000.0
            all_tracks = hw.tracker.get_all_tracks()
            tentative = [t for t in all_tracks if not t.confirmed]
            self.frame_count += 1

            # Log
            log_t0 = time.perf_counter()
            elapsed = time.time() - self.t_start
            dt_est = elapsed / self.frame_count if self.frame_count > 0 else 0.3
            # Detection log (only when detections exist)
            if targets:
                self.det_log.write(json.dumps({
                    'frame': self.frame_count,
                    'time_s': round(elapsed, 3),
                    'dt_s': round(dt_est, 4),
                    'noise_floor_db': round(diag['noise_floor_db'], 1),
                    'cfar_cells': diag['cfar_cells'],
                    'raw_clusters': diag['raw_clusters'],
                    'cfar_bias_db': cfg.cfar_bias_db,
                    'min_cluster': cfg.cfar_min_cluster,
                    'min_range_m': cfg.min_range,
                    'num_chirps': cfg.num_chirps,
                    'mti_mode': cfg.mti_mode,
                    'rx_gain': int(cfg.rx_gain),
                    'detections': [{
                        'id': i,
                        'range_m': round(t['range_m'], 3),
                        'velocity_mps': round(t['velocity_mps'], 4),
                        'power_db': round(t['power_db'], 1),
                        'angle_deg': round(t.get('angle_deg', 0), 2),
                        'pixel_count': t['pixel_count'],
                    } for i, t in enumerate(targets, 1)],
                }) + '\n')

            # Track log (only when tracks exist)
            if tracks or tentative:
                self.trk_log.write(json.dumps({
                    'frame': self.frame_count,
                    'time_s': round(elapsed, 3),
                    'dt_s': round(dt_est, 4),
                    'num_detections': len(targets),
                    'confirmed': [{
                        'id': int(t.track_id),
                        'range_m': round(float(t.state[0]), 3),
                        'vel_mps': round(float(t.state[1]), 4),
                        'az_deg': round(float(t.state[2]), 2),
                        'hits': int(t.hits),
                        'misses': int(t.misses),
                        'age': int(t.age),
                        'cov_rng': round(float(t.covariance[0, 0]), 4),
                        'cov_vel': round(float(t.covariance[1, 1]), 4),
                        'cov_az': round(float(t.covariance[2, 2]), 4),
                    } for t in tracks],
                    'tentative': [{
                        'id': int(t.track_id),
                        'range_m': round(float(t.state[0]), 3),
                        'vel_mps': round(float(t.state[1]), 4),
                        'az_deg': round(float(t.state[2]), 2),
                        'hits': int(t.hits),
                        'misses': int(t.misses),
                        'age': int(t.age),
                    } for t in tentative],
                }) + '\n')

            if self.frame_count % 10 == 0:
                self.det_log.flush()
                self.trk_log.flush()
            log_t1 = time.perf_counter()
            self._perf['log_ms'] = (log_t1 - log_t0) * 1000.0

            # ── Update display ──
            ui_t0 = time.perf_counter()

            # Heatmap (display-only — detections/tracks come from CFAR, not this image)
            show_heatmap = self.params.child('heatmap').value()
            self.rd_img.setVisible(show_heatmap)
            if show_heatmap:
                self.rd_img.setImage(rd_display.T, autoLevels=False)

            # CFAR detection markers
            if targets:
                self.det_plot.setData(
                    x=[t['velocity_mps'] for t in targets],
                    y=[t['range_m'] for t in targets],
                )
            else:
                self.det_plot.setData([], [])

            # Persist: historical detection stars (age-colored)
            if persist and self._persist_dets:
                hist_spots = []
                for fr, r, v, p, a in self._persist_dets:
                    if fr == self.frame_count:
                        continue
                    age = (self.frame_count - fr) * dt_est
                    c = self._age_color(age)
                    if c not in self._hist_style_cache:
                        self._hist_style_cache[c] = (
                            pg.mkPen(*c, 180, width=1.5),
                            pg.mkBrush(*c, 120),
                        )
                    pen, brush = self._hist_style_cache[c]
                    hist_spots.append({
                        'pos': (v, r), 'symbol': 'star', 'size': 18,
                        'pen': pen,
                        'brush': brush,
                    })
                if hist_spots:
                    self.hist_det_plot.setData(spots=hist_spots)
                else:
                    self.hist_det_plot.setData([], [])
            else:
                self.hist_det_plot.setData([], [])

            # Detection labels on map (color matches star age)
            dlbl_idx = 0
            for i, t in enumerate(targets[:8], 1):
                if dlbl_idx >= len(self.det_labels):
                    break
                self.det_labels[dlbl_idx].setText(f"D{i}")
                self.det_labels[dlbl_idx].setPos(t['velocity_mps'], t['range_m'])
                self.det_labels[dlbl_idx].setColor(self._age_color(0))
                self.det_labels[dlbl_idx].setVisible(True)
                dlbl_idx += 1
            if persist:
                for fr, r, v, p, a in self._persist_dets:
                    if fr == self.frame_count:
                        continue
                    if dlbl_idx >= len(self.det_labels):
                        break
                    age = (self.frame_count - fr) * dt_est
                    c = self._age_color(age)
                    self.det_labels[dlbl_idx].setText(f"D{dlbl_idx + 1}")
                    self.det_labels[dlbl_idx].setPos(v, r)
                    self.det_labels[dlbl_idx].setColor((*c, 180))
                    self.det_labels[dlbl_idx].setVisible(True)
                    dlbl_idx += 1
            for i in range(dlbl_idx, len(self.det_labels)):
                self.det_labels[i].setVisible(False)

            # Cache trail data for all active tracks
            active_ids = {trk.track_id for trk in tracks}
            for trk in tracks:
                if len(trk.history) > 1:
                    self._trail_cache[trk.track_id] = np.array(trk.history)

            # In non-persist mode, prune dead tracks from cache
            if not persist:
                self._trail_cache = {
                    k: v for k, v in self._trail_cache.items() if k in active_ids
                }

            # Track markers: active tracks
            if tracks:
                self.trk_plot.setData(
                    x=[float(t.state[1]) for t in tracks],
                    y=[float(t.state[0]) for t in tracks],
                )
            else:
                self.trk_plot.setData([], [])

            # Track ID labels on map (active = bright, stale = dim)
            label_idx = 0
            for trk in tracks:
                if label_idx >= len(self.trk_labels):
                    break
                self.trk_labels[label_idx].setText(f"T{trk.track_id}")
                self.trk_labels[label_idx].setPos(float(trk.state[1]), float(trk.state[0]))
                self.trk_labels[label_idx].setColor((0, 200, 255))
                self.trk_labels[label_idx].setVisible(True)
                label_idx += 1
            if persist:
                for tid, t in self._persist_tracks.items():
                    if not t['active'] and label_idx < len(self.trk_labels):
                        self.trk_labels[label_idx].setText(f"T{tid}")
                        self.trk_labels[label_idx].setPos(t['v'], t['r'])
                        self.trk_labels[label_idx].setColor((0, 200, 255, 80))
                        self.trk_labels[label_idx].setVisible(True)
                        label_idx += 1
            for i in range(label_idx, len(self.trk_labels)):
                self.trk_labels[i].setVisible(False)

            # Persist: stale/dead track markers
            if persist and self._persist_tracks:
                stale = [(t['v'], t['r']) for t in self._persist_tracks.values()
                         if not t['active']]
                if stale:
                    self.stale_trk_plot.setData(
                        x=[s[0] for s in stale], y=[s[1] for s in stale])
                else:
                    self.stale_trk_plot.setData([], [])
            else:
                self.stale_trk_plot.setData([], [])

            # Trail lines (active = bold cyan, inactive = age-colored)
            now_trail = time.time()
            trail_idx = 0
            for tid, hist in self._trail_cache.items():
                if trail_idx >= MAX_TRAILS:
                    break
                if tid in active_ids:
                    pen = self._trail_active_pen
                else:
                    pinfo = self._persist_tracks.get(tid)
                    age_s = (now_trail - pinfo['last_seen']) if pinfo else 0
                    c = self._age_color(age_s)
                    if c not in self._trail_style_cache:
                        self._trail_style_cache[c] = pg.mkPen(*c, 100, width=1.5)
                    pen = self._trail_style_cache[c]
                self.trail_lines[trail_idx].setPen(pen)
                self.trail_lines[trail_idx].setData(x=hist[:, 1], y=hist[:, 0])
                trail_idx += 1
            for i in range(trail_idx, MAX_TRAILS):
                self.trail_lines[i].setData([], [])

            # Tentative track markers (unconfirmed — yellow diamonds)
            if tentative:
                self.tent_trk_plot.setData(
                    x=[float(t.state[1]) for t in tentative],
                    y=[float(t.state[0]) for t in tentative],
                )
            else:
                self.tent_trk_plot.setData([], [])

            # ── Radar Screen tab (180° forward map) ──
            radar_det_x = []
            radar_det_y = []
            raw_points = []
            for t in targets:
                if not self._is_plausible_detection(t, map_min_conf):
                    continue
                x, y = self._range_az_to_xy(t['range_m'], t.get('angle_deg', 0.0))
                if y >= 0:
                    raw_points.append((x, y))
            if map_smooth and raw_points:
                det_points = self._smooth_radar_detections(raw_points)
            else:
                det_points = raw_points
                if not raw_points:
                    self._radar_det_memory.clear()
            if map_show_raw and det_points:
                radar_det_x = [p[0] for p in det_points]
                radar_det_y = [p[1] for p in det_points]
                self.radar_det_plot.setData(x=radar_det_x, y=radar_det_y)
            else:
                self.radar_det_plot.setData([], [])

            radar_trk_x = []
            radar_trk_y = []
            for trk in tracks:
                if not self._is_plausible_track(trk, map_coast):
                    continue
                x, y = self._range_az_to_xy(float(trk.state[0]), float(trk.state[2]))
                if y >= 0:
                    radar_trk_x.append(x)
                    radar_trk_y.append(y)
            self.radar_trk_plot.setData(x=radar_trk_x, y=radar_trk_y)

            radar_tent_x = []
            radar_tent_y = []
            for trk in tentative:
                if not self._is_plausible_track(trk, map_coast):
                    continue
                x, y = self._range_az_to_xy(float(trk.state[0]), float(trk.state[2]))
                if y >= 0:
                    radar_tent_x.append(x)
                    radar_tent_y.append(y)
            self.radar_tent_trk_plot.setData(x=radar_tent_x, y=radar_tent_y)

            if persist and self._persist_dets:
                hist_spots = []
                for fr, r, _v, _p, az in self._persist_dets:
                    if fr == self.frame_count:
                        continue
                    x, y = self._range_az_to_xy(r, az)
                    if y < 0:
                        continue
                    age = (self.frame_count - fr) * dt_est
                    c = self._age_color(age)
                    if c not in self._hist_style_cache:
                        self._hist_style_cache[c] = (
                            pg.mkPen(*c, 180, width=1.5),
                            pg.mkBrush(*c, 120),
                        )
                    pen, brush = self._hist_style_cache[c]
                    hist_spots.append({
                        'pos': (x, y), 'symbol': 'star', 'size': 14,
                        'pen': pen, 'brush': brush,
                    })
                if hist_spots:
                    self.radar_hist_det_plot.setData(spots=hist_spots)
                else:
                    self.radar_hist_det_plot.setData([], [])
            else:
                self.radar_hist_det_plot.setData([], [])

            if persist and self._persist_tracks:
                stale_pts = []
                for t in self._persist_tracks.values():
                    if t['active']:
                        continue
                    x, y = self._range_az_to_xy(t['r'], t.get('az', 0.0))
                    if y >= 0:
                        stale_pts.append((x, y))
                if stale_pts:
                    self.radar_stale_trk_plot.setData(
                        x=[p[0] for p in stale_pts],
                        y=[p[1] for p in stale_pts],
                    )
                else:
                    self.radar_stale_trk_plot.setData([], [])
            else:
                self.radar_stale_trk_plot.setData([], [])

            radar_trail_idx = 0
            for tid, hist in self._trail_cache.items():
                if radar_trail_idx >= MAX_TRAILS:
                    break
                if hist.shape[0] < 2:
                    continue
                x_hist = []
                y_hist = []
                for st in hist:
                    xh, yh = self._range_az_to_xy(st[0], st[2])
                    if yh >= 0:
                        x_hist.append(xh)
                        y_hist.append(yh)
                if len(x_hist) < 2:
                    continue
                if tid in active_ids:
                    pen = self._trail_active_pen
                else:
                    pinfo = self._persist_tracks.get(tid)
                    age_s = (now_trail - pinfo['last_seen']) if pinfo else 0
                    c = self._age_color(age_s)
                    if c not in self._trail_style_cache:
                        self._trail_style_cache[c] = pg.mkPen(*c, 100, width=1.5)
                    pen = self._trail_style_cache[c]
                self.radar_trail_lines[radar_trail_idx].setPen(pen)
                self.radar_trail_lines[radar_trail_idx].setData(x=x_hist, y=y_hist)
                radar_trail_idx += 1
            for i in range(radar_trail_idx, MAX_TRAILS):
                self.radar_trail_lines[i].setData([], [])

            radar_lbl_idx = 0
            for trk in tracks:
                if radar_lbl_idx >= len(self.radar_trk_labels):
                    break
                if not self._is_plausible_track(trk, map_coast):
                    continue
                x, y = self._range_az_to_xy(float(trk.state[0]), float(trk.state[2]))
                if y < 0:
                    continue
                self.radar_trk_labels[radar_lbl_idx].setText(f"T{trk.track_id}")
                self.radar_trk_labels[radar_lbl_idx].setPos(x, y)
                self.radar_trk_labels[radar_lbl_idx].setColor((0, 200, 255))
                self.radar_trk_labels[radar_lbl_idx].setVisible(True)
                radar_lbl_idx += 1
            if persist:
                for tid, t in self._persist_tracks.items():
                    if t['active'] or radar_lbl_idx >= len(self.radar_trk_labels):
                        continue
                    x, y = self._range_az_to_xy(t['r'], t.get('az', 0.0))
                    if y < 0:
                        continue
                    self.radar_trk_labels[radar_lbl_idx].setText(f"T{tid}")
                    self.radar_trk_labels[radar_lbl_idx].setPos(x, y)
                    self.radar_trk_labels[radar_lbl_idx].setColor((0, 200, 255, 80))
                    self.radar_trk_labels[radar_lbl_idx].setVisible(True)
                    radar_lbl_idx += 1
            for i in range(radar_lbl_idx, len(self.radar_trk_labels)):
                self.radar_trk_labels[i].setVisible(False)

            # ── Info panel ──
            fps_avg = self.frame_count / elapsed if elapsed > 0 else 0
            _W = 36
            _sec = lambda s: f"\u2500\u2500 {s} " + "\u2500" * max(0, _W - len(s) - 4)

            # Update persist history
            if persist:
                for t in targets:
                    self._persist_dets.append((
                        self.frame_count, t['range_m'], t['velocity_mps'],
                        t['power_db'], t.get('angle_deg', 0.0),
                    ))
                if len(self._persist_dets) > 10:
                    self._persist_dets[:] = self._persist_dets[-10:]
                active_ids = {trk.track_id for trk in tracks}
                now = time.time()
                for trk in tracks:
                    first = self._persist_tracks.get(
                        trk.track_id, {}).get('first_seen', now)
                    self._persist_tracks[trk.track_id] = {
                        'r': float(trk.state[0]), 'v': float(trk.state[1]),
                        'az': float(trk.state[2]), 'first_seen': first,
                        'last_seen': now, 'active': True,
                    }
                for tid in self._persist_tracks:
                    if tid not in active_ids:
                        self._persist_tracks[tid]['active'] = False
                # Limit persist tracks to last 10
                if len(self._persist_tracks) > 10:
                    for k in list(self._persist_tracks.keys())[:-10]:
                        del self._persist_tracks[k]
            else:
                self._persist_dets.clear()
                self._persist_tracks.clear()

            peak_power = max((t['power_db'] for t in targets), default=None)

            # ── STATUS ──
            lines = [
                _sec('STATUS'),
                f" Frame {self.frame_count:<8} FPS {self._fps_ema:.1f} (avg {fps_avg:.1f})",
                f" Noise {diag['noise_floor_db']:.1f} dB",
                f" MTI {cfg.mti_mode:<10} Chirps {cfg.num_chirps}",
                f" Rng res {cfg.axes['range_res']:.2f} m"
                f"   Vel res {cfg.axes['velocity_res']:.2f} m/s",
                "",
                _sec('PIPELINE'),
                f" CFAR  {diag['cfar_cells']} cells  {diag['raw_clusters']} clusters",
                f" Det {len(targets):<5} Tracks {len(tracks)}"
                f"   Tent {len(tentative)}",
                f" Peak {f'{peak_power:.0f} dB' if peak_power is not None else chr(0x2014)}",
            ]

            # ── DETECTIONS ──
            det_rows = []
            for t in targets[:8]:
                det_rows.append((t['range_m'], t['velocity_mps'], t['power_db'],
                                 t.get('angle_deg', 0.0), 0.0, True))
            if persist:
                hist = [(r, v, p, a, (self.frame_count - fr) * dt_est, False)
                        for fr, r, v, p, a in self._persist_dets
                        if fr != self.frame_count]
                det_rows.extend(hist[-(10 - len(det_rows)):])

            _dfmt = " {:1s}{:>4s} {:>6s} {:>9s} {:>6s} {:>6s} {:>5s}"
            if det_rows:
                lines.append("")
                lines.append(_sec('DETECTIONS'))
                lines.append(_dfmt.format(" ", "#", "Rng", "Vel", "Pwr", "Az", "Age"))
                for idx, (r, v, p, az, age, live) in enumerate(det_rows, 1):
                    mark = "\u25b8" if live else " "
                    lines.append(_dfmt.format(mark, f"D{idx}", f"{r:.1f}m",
                        f"{v:+.2f}m/s", f"{p:.0f}dB", f"{az:+.1f}\u00b0",
                        f"{age:.1f}"))

            # ── TRACKS ──
            trk_rows = []
            now_t = time.time()
            if persist and self._persist_tracks:
                for tid in sorted(self._persist_tracks):
                    t = self._persist_tracks[tid]
                    age_s = now_t - t['first_seen']
                    dur_s = t.get('last_seen', now_t) - t['first_seen']
                    trk_rows.append((tid, t['r'], t['v'], t['az'], dur_s, age_s, t['active']))
            else:
                for trk in tracks[:8]:
                    dur_est = trk.age * dt_est
                    trk_rows.append((trk.track_id, float(trk.state[0]),
                                     float(trk.state[1]), float(trk.state[2]),
                                     dur_est, dur_est, True))

            _tfmt = " {:1s}{:>4s} {:>6s} {:>9s} {:>5s} {:>5s} {:>5s}"
            if trk_rows:
                lines.append("")
                lines.append(_sec('TRACKS'))
                lines.append(_tfmt.format(" ", "ID", "Rng", "Vel", "Az", "Dur", "Age"))
                for tid, r, v, az, dur_s, age_s, active in trk_rows[:10]:
                    mark = "\u25cf" if active else "\u25cb"
                    lines.append(_tfmt.format(mark, str(tid), f"{r:.1f}m",
                        f"{v:+.2f}m/s", f"{az:+.0f}\u00b0", f"{dur_s:.1f}", f"{age_s:.0f}s"))

            self.info_label.setText('\n'.join(lines))
            ui_t1 = time.perf_counter()
            self._perf['ui_ms'] = (ui_t1 - ui_t0) * 1000.0
            self._perf['total_ms'] = (ui_t1 - frame_t0) * 1000.0

            # Status bar
            flags = []
            if persist: flags.append("PERSIST")
            if not show_heatmap: flags.append("NO-HEATMAP")
            cpi_ms = max(cfg.frame_time * 1000.0, 1e-6)
            cpi_util = self._perf['total_ms'] / cpi_ms

            if cpi_util > 1.0:
                perf_state = 'over'
            elif cpi_util > 0.8:
                perf_state = 'warn'
            else:
                perf_state = 'ok'
            if perf_state != self._status_perf_state:
                self.status_bar.setStyleSheet(self._status_styles[perf_state])
                self._status_perf_state = perf_state

            self.status_bar.showMessage(
                f"FPS i/e/a {self._fps_inst:.1f}/{self._fps_ema:.1f}/{fps_avg:.1f}  "
                f"| ms C{self._perf['capture_ms']:.0f} P{self._perf['process_ms']:.0f} "
                f"U{self._perf['ui_ms']:.0f} L{self._perf['log_ms']:.0f} T{self._perf['total_ms']:.0f}  "
                f"| CPIx {cpi_util:.1f}  | R{int(cfg.max_range)}m Rx{int(cfg.rx_gain)}dB"
                f" {' '.join(flags)}")

        except Exception as e:
            import traceback
            print(f"Frame error: {e}")
            traceback.print_exc()

    def run(self):
        """Start the timer and enter the Qt event loop."""
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update)
        self.timer.start(0)

        self.win.show()

        try:
            self.app.exec_()
        except (KeyboardInterrupt, SystemExit):
            pass

    def cleanup(self):
        """Stop timer, close log, release hardware, optionally save data."""
        self.timer.stop()
        self.det_log.close()
        self.trk_log.close()
        print(f"\nProcessed {self.frame_count} frames")
        print(f"  {self.cfg.det_log_path}  {self.cfg.trk_log_path}")

        hw_cleanup(self.hw)

        if self.cfg.save_data and self.all_data:
            np.save(self.cfg.save_file, self.all_data, allow_pickle=True)
            config = {
                'sample_rate': self.cfg.sample_rate,
                'signal_freq': self.cfg.signal_freq,
                'output_freq': self.cfg.output_freq,
                'num_chirps': self.cfg.num_chirps,
                'chirp_BW': self.cfg.chirp_BW,
                'ramp_time_s': self.cfg.ramp_time_s,
                'frame_length_ms': self.cfg.PRI_ms,
                'mti_mode': self.cfg.mti_mode,
                'range_window': self.cfg.range_window,
                'doppler_window': self.cfg.doppler_window,
            }
            np.save(self.cfg.save_file.replace('.npy', '_config.npy'),
                    config, allow_pickle=True)
            print(f"Saved {len(self.all_data)} frames to {self.cfg.save_file}")
