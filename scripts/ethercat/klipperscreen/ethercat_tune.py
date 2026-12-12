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
# Tool bar background (dark steel blue, stands out from the black panel)
TOOLBAR_CSS = b"""
.ecat_toolbar {
    background-color: #22344a;
    border-radius: 10px;
    padding: 4px;
}
"""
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

        # Top row: axis selection + actions.  Buttons without icons and
        # with the "buttons_slim" style so that everything fits on a 7"
        # 1024x600 (or 800x480) screen next to KlipperScreen's side bar.
        top = Gtk.Box(spacing=4, hexpand=True)
        css = Gtk.CssProvider()
        css.load_from_data(TOOLBAR_CSS)
        top.get_style_context().add_provider(
            css, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        top.get_style_context().add_class("ecat_toolbar")
        self.axis_buttons = {}
        for axis in AXES:
            b = self._button(axis)
            b.connect("clicked", self.select_axis, axis)
            top.pack_start(b, True, True, 0)
            self.axis_buttons[axis] = b
        self._mark_axis()
        top.pack_start(Gtk.Separator(orientation=Gtk.Orientation.VERTICAL),
                       False, False, 4)
        self.btn_home = self._button("Home", "color1")
        self.btn_home.connect("clicked", self.home)
        self.btn_tune = self._button("Tune X", "color3")
        self.btn_tune.connect("clicked", self.start_tune)
        self.btn_status = self._button("Trạng thái", "color2")
        self.btn_status.connect("clicked", self.status)
        self.btn_save = self._button("Lưu drive", "color4")
        self.btn_save.connect("clicked", self.save)
        for b in (self.btn_home, self.btn_tune, self.btn_status,
                  self.btn_save):
            top.pack_start(b, True, True, 0)

        # Left: parameters as numeric fields (tap to type with the on
        # screen keypad, or use the -/+ buttons)
        grid = Gtk.Grid(column_spacing=6, row_spacing=4)
        self.spins = {}
        for row, (name, key, lo, hi, step, default, digits) in enumerate(
                PARAMS):
            lbl = Gtk.Label(label=name, halign=Gtk.Align.START)
            self.adj[key] = Gtk.Adjustment(value=default, lower=lo, upper=hi,
                                           step_increment=step,
                                           page_increment=step * 5)
            spin = Gtk.SpinButton(adjustment=self.adj[key], digits=digits,
                                  numeric=True, width_chars=6,
                                  halign=Gtk.Align.START)
            spin.set_input_purpose(Gtk.InputPurpose.DIGITS)
            spin.connect("button-press-event", self._show_keypad)
            spin.connect("touch-event", self._show_keypad)
            spin.connect("activate", self._hide_keypad)
            self.spins[key] = spin
            grid.attach(lbl, 0, row, 1, 1)
            grid.attach(spin, 1, row, 1, 1)
        row = len(PARAMS)
        self.inertia = Gtk.Switch(active=True, halign=Gtk.Align.START,
                                  valign=Gtk.Align.CENTER)
        self.apply = Gtk.Switch(active=True, halign=Gtk.Align.START,
                                valign=Gtk.Align.CENTER)
        grid.attach(Gtk.Label(label="Ước lượng quán tính",
                              halign=Gtk.Align.START), 0, row, 1, 1)
        grid.attach(self.inertia, 1, row, 1, 1)
        grid.attach(Gtk.Label(label="Áp dụng kết quả",
                              halign=Gtk.Align.START), 0, row + 1, 1, 1)
        grid.attach(self.apply, 1, row + 1, 1, 1)
        params = Gtk.ScrolledWindow(hexpand=False, vexpand=True)
        params.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        params.set_propagate_natural_width(True)
        params.add(grid)

        # Right: result + console
        self.summary = Gtk.Label(halign=Gtk.Align.START, wrap=True,
                                 xalign=0)
        self.summary.set_line_wrap_mode(Pango.WrapMode.WORD_CHAR)
        self.summary.set_markup("<b>Chọn trục, Home, rồi bấm Tune</b>")
        self.tb = Gtk.TextBuffer()
        tv = Gtk.TextView(buffer=self.tb, editable=False,
                          cursor_visible=False,
                          wrap_mode=Gtk.WrapMode.WORD_CHAR)
        self.sw = Gtk.ScrolledWindow(hexpand=True, vexpand=True)
        self.sw.add(tv)
        tv.connect("size-allocate", self._scroll_end)
        right = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        right.pack_start(self.summary, False, False, 0)
        right.pack_start(self.sw, True, True, 0)

        # The log gets all the width the parameters do not need
        body = Gtk.Box(spacing=10, vexpand=True)
        body.pack_start(params, False, False, 0)
        body.pack_start(right, True, True, 0)

        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        box.pack_start(top, False, False, 0)
        box.pack_start(body, True, True, 0)
        self.content.add(box)

    def _button(self, label, style=None):
        b = self._gtk.Button(None, label, style, lines=1)
        b.set_vexpand(False)
        b.get_style_context().add_class("buttons_slim")
        return b

    def _show_keypad(self, widget, event=None):
        self._screen.show_keyboard(widget, event)

    def _hide_keypad(self, widget=None):
        widget.update()
        self._screen.remove_keyboard()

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
        for spin in self.spins.values():
            spin.update()   # take a value typed but not confirmed
        self._screen.remove_keyboard()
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
                              "Lưu drive"):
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
