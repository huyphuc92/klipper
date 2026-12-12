# KlipperScreen panel: EtherCAT servo tuning (ETHERCAT_TUNE) per axis
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Copy to KlipperScreen/panels/ethercat_tune.py and add a menu entry
# (scripts/ethercat/klipperscreen/install.py does both).  The panel only
# sends G-code commands of klippy/extras/ethercat_tune.py:
#   G28, ETHERCAT_TUNE, ETHERCAT_STATUS, M84 + ETHERCAT_SDO_SAVE
# and shows their console output.
import time

import gi

gi.require_version("Gtk", "3.0")
from gi.repository import GLib, Gtk, Pango

from ks_includes.screen_panel import ScreenPanel

AXES = ["X", "Y", "Z"]
# name, G-code parameter, min, max, step, default, digits
PARAMS = [
    ("Quãng (mm)", "DISTANCE", 2, 100, 1, 20, 0),
    ("Tốc độ (mm/s)", "SPEED", 5, 300, 5, 50, 0),
    ("Gia tốc (mm/s²)", "ACCEL", 200, 10000, 100, 3000, 0),
    ("Kv tối đa (Hz)", "MAX_KV", 10, 180, 1, 150, 0),
]
CONFIRM_TIMEOUT = 5
# Console lines that end a running ETHERCAT_TUNE
TUNE_END = ("Recommended", "No stable level", "ETHERCAT_TUNE aborted",
            "Unknown EtherCAT servo", "Home axis", "DISTANCE does not fit",
            "Unknown command")


class Panel(ScreenPanel):
    def __init__(self, screen, title):
        title = title or "EtherCAT Tuning"
        super().__init__(screen, title)
        self.axis = "X"
        self.running = None         # what is running ("tune", "save")
        self.confirm = None         # button waiting for a second press
        self.confirm_timer = None
        self.adj = {}
        self.result = None

        # Axis selection
        axis_box = Gtk.Box(spacing=5, hexpand=True)
        self.axis_buttons = {}
        for axis in AXES:
            b = self._gtk.Button(None, axis, None, lines=1)
            b.connect("clicked", self.select_axis, axis)
            axis_box.pack_start(b, True, True, 0)
            self.axis_buttons[axis] = b
        self._mark_axis()

        # Parameters
        grid = Gtk.Grid(column_spacing=5, row_spacing=2, hexpand=True)
        for row, (name, key, lo, hi, step, default, digits) in enumerate(
                PARAMS):
            lbl = Gtk.Label(label=name, halign=Gtk.Align.START)
            self.adj[key] = Gtk.Adjustment(value=default, lower=lo, upper=hi,
                                           step_increment=step,
                                           page_increment=step * 5)
            scale = Gtk.Scale(adjustment=self.adj[key], digits=digits,
                              hexpand=True, has_origin=True)
            scale.get_style_context().add_class("option_slider")
            grid.attach(lbl, 0, row, 1, 1)
            grid.attach(scale, 1, row, 1, 1)
        row = len(PARAMS)
        self.inertia = Gtk.Switch(active=True, halign=Gtk.Align.START)
        self.apply = Gtk.Switch(active=True, halign=Gtk.Align.START)
        opt = Gtk.Box(spacing=10)
        opt.pack_start(Gtk.Label(label="Ước lượng quán tính"), False, False, 0)
        opt.pack_start(self.inertia, False, False, 0)
        opt.pack_start(Gtk.Label(label="Áp dụng kết quả"), False, False, 0)
        opt.pack_start(self.apply, False, False, 0)
        grid.attach(opt, 0, row, 2, 1)

        # Actions
        self.btn_home = self._gtk.Button("home", "Home", "color1", lines=1)
        self.btn_home.connect("clicked", self.home)
        self.btn_tune = self._gtk.Button("resume", "Tune X", "color3",
                                         lines=1)
        self.btn_tune.connect("clicked", self.start_tune)
        self.btn_status = self._gtk.Button("info", "Trạng thái", "color2",
                                           lines=1)
        self.btn_status.connect("clicked", self.status)
        self.btn_save = self._gtk.Button("sd", "Lưu vào drive", "color4",
                                         lines=1)
        self.btn_save.connect("clicked", self.save)
        actions = Gtk.Box(spacing=5, hexpand=True)
        for b in (self.btn_home, self.btn_tune, self.btn_status,
                  self.btn_save):
            actions.pack_start(b, True, True, 0)

        # Result / console
        self.summary = Gtk.Label(halign=Gtk.Align.START, wrap=True,
                                 ellipsize=Pango.EllipsizeMode.END)
        self.summary.set_markup("<b>Chọn trục, Home, rồi bấm Tune</b>")
        self.tb = Gtk.TextBuffer()
        tv = Gtk.TextView(buffer=self.tb, editable=False,
                          cursor_visible=False, wrap_mode=Gtk.WrapMode.WORD)
        self.sw = Gtk.ScrolledWindow(hexpand=True, vexpand=True)
        self.sw.add(tv)
        tv.connect("size-allocate", self._scroll_end)

        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        box.pack_start(axis_box, False, False, 0)
        box.pack_start(grid, False, False, 0)
        box.pack_start(actions, False, False, 0)
        box.pack_start(self.summary, False, False, 0)
        box.pack_start(self.sw, True, True, 0)
        self.content.add(box)

    # Helpers
    def _gcode(self, script):
        ws = self._screen._ws
        api = getattr(ws, "api", None) or getattr(ws, "klippy", None)
        self._log(">> " + script)
        api.gcode_script(script)

    def _log(self, text):
        stamp = time.strftime("%H:%M:%S")
        self.tb.insert(self.tb.get_end_iter(), "%s %s\n" % (stamp, text))
        if self.tb.get_line_count() > 400:
            self.tb.delete(self.tb.get_start_iter(),
                           self.tb.get_iter_at_line(100))

    def _scroll_end(self, *args):
        adj = self.sw.get_vadjustment()
        adj.set_value(adj.get_upper() - adj.get_page_size())

    def _mark_axis(self):
        for axis, b in self.axis_buttons.items():
            ctx = b.get_style_context()
            if axis == self.axis:
                ctx.add_class("button_active")
            else:
                ctx.remove_class("button_active")

    def _stepper(self):
        return "stepper_" + self.axis.lower()

    def _set_busy(self, what):
        self.running = what
        busy = what is not None
        for b in (self.btn_home, self.btn_tune, self.btn_save):
            b.set_sensitive(not busy)
        for b in self.axis_buttons.values():
            b.set_sensitive(not busy)

    def _need_confirm(self, widget, label, normal_label):
        # Two presses within CONFIRM_TIMEOUT seconds start an action that
        # moves the axis or writes to the drive
        if self.confirm is widget:
            self._cancel_confirm()
            return False
        self._cancel_confirm()
        self.confirm = widget
        self.confirm_label = normal_label
        widget.set_label(label)
        self.confirm_timer = GLib.timeout_add_seconds(
            CONFIRM_TIMEOUT, self._cancel_confirm)
        return True

    def _cancel_confirm(self, *args):
        if self.confirm is not None:
            self.confirm.set_label(self.confirm_label)
        self.confirm = None
        if self.confirm_timer is not None and not args:
            GLib.source_remove(self.confirm_timer)
        self.confirm_timer = None
        return False

    # Buttons
    def select_axis(self, widget, axis):
        self.axis = axis
        self._mark_axis()
        self._cancel_confirm()
        self.btn_tune.set_label("Tune " + axis)

    def home(self, widget):
        self._gcode("G28")

    def status(self, widget):
        self._gcode("ETHERCAT_STATUS")

    def start_tune(self, widget):
        if self._need_confirm(widget, "Bấm lần nữa: chạy " + self.axis,
                              "Tune " + self.axis):
            self.summary.set_markup(
                "<b>Trục %s sẽ chạy qua lại. Bấm lần nữa để bắt đầu.</b>"
                % (self.axis,))
            return
        homed = self._printer.get_stat("toolhead", "homed_axes") or ""
        if self.axis.lower() not in homed:
            self.summary.set_markup("<b>Trục %s chưa home: bấm Home trước"
                                    "</b>" % (self.axis,))
            return
        args = " ".join("%s=%g" % (p[1], self.adj[p[1]].get_value())
                        for p in PARAMS)
        script = "ETHERCAT_TUNE AXIS=%s STEPPER=%s %s INERTIA=%d APPLY=%d" % (
            self.axis, self._stepper(), args, self.inertia.get_active(),
            self.apply.get_active())
        self.result = None
        self.summary.set_markup("<b>Đang tune trục %s...</b>" % (self.axis,))
        self._set_busy("tune")
        self._gcode(script)

    def save(self, widget):
        if self._need_confirm(widget, "Bấm lần nữa: lưu " + self.axis,
                              "Lưu vào drive"):
            self.summary.set_markup(
                "<b>Tắt servo %s (M84) và lưu tham số vào drive. Bấm lần nữa"
                " để lưu.</b>" % (self.axis,))
            return
        self._set_busy("save")
        self.summary.set_markup("<b>Đang lưu tham số drive %s...</b>"
                                % (self.axis,))
        self._gcode("M84")
        self._gcode("ETHERCAT_SDO_SAVE STEPPER=%s" % (self._stepper(),))

    # Console output from klippy
    def process_update(self, action, data):
        if action != "notify_gcode_response":
            return
        if self.running is None and "ETHERCAT" not in data \
                and "EtherCAT" not in data and "Kv=" not in data:
            return
        text = data.replace("// ", "").replace("!! ", "LỖI: ")
        for line in text.split("\n"):
            if line.strip():
                self._log(line)
        if self.running == "tune":
            if "Recommended" in text:
                self.result = text.split("\n")[0]
                self.summary.set_markup(
                    "<b>%s</b>" % (GLib.markup_escape_text(self.result),))
            if any(k in text for k in TUNE_END) or text.startswith("!!"):
                if self.result is None:
                    self.summary.set_markup(
                        "<b>%s</b>" % (GLib.markup_escape_text(
                            text.split("\n")[0][:120]),))
                self._set_busy(None)
        elif self.running == "save":
            if "parameters stored" in text:
                self.summary.set_markup("<b>Đã lưu vào drive. Home lại trước"
                                        " khi chạy.</b>")
                self._set_busy(None)
            elif text.startswith("!!") or "aborted" in text \
                    or "Disable the servo" in text:
                self.summary.set_markup("<b>Lưu thất bại, xem log bên dưới"
                                        "</b>")
                self._set_busy(None)
