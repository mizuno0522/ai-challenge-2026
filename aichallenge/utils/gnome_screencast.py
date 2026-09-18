#!/usr/bin/env python3
# GNOME Shell の Screencast を D-Bus 接続を保ったまま回す。stop ファイルが出来たら止める。
import sys, time, os
from gi.repository import Gio, GLib
out, stopf, maxsec = sys.argv[1], sys.argv[2], float(sys.argv[3])
bus = Gio.bus_get_sync(Gio.BusType.SESSION, None)
p = Gio.DBusProxy.new_sync(bus, 0, None, 'org.gnome.Shell.Screencast', '/org/gnome/Shell/Screencast', 'org.gnome.Shell.Screencast', None)
r = p.call_sync('Screencast', GLib.Variant('(sa{sv})', (out, {'framerate': GLib.Variant('i', 30), 'draw-cursor': GLib.Variant('b', False)})), 0, -1, None)
print('start', r.unpack(), flush=True)
t0 = time.time()
while time.time() - t0 < maxsec and not os.path.exists(stopf):
    time.sleep(1)
print('stop', p.call_sync('StopScreencast', None, 0, -1, None).unpack(), flush=True)
